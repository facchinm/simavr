/*
	avr_port.c

	I/O ports of the AVR-0/1 series (megaAVR 0, tinyAVR 0/1): PORTx and VPORTx

	This file is part of simavr.

	simavr is free software: you can redistribute it and/or modify
	it under the terms of the GNU General Public License as published by
	the Free Software Foundation, either version 3 of the License, or
	(at your option) any later version.

	simavr is distributed in the hope that it will be useful,
	but WITHOUT ANY WARRANTY; without even the implied warranty of
	MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
	GNU General Public License for more details.

	You should have received a copy of the GNU General Public License
	along with simavr.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "avr_port.h"

// register offsets from PORTx.DIR
enum {
	P_DIR = 0, P_DIRSET, P_DIRCLR, P_DIRTGL, P_OUT, P_OUTSET, P_OUTCLR,
	P_OUTTGL, P_IN, P_INTFLAGS, P_PORTCTRL, P_PIN0CTRL = 0x10,
};
#define PULLUPEN	0x08
#define ISC(v)		((v) & 7)
enum { ISC_OFF = 0, ISC_BOTH, ISC_RISING, ISC_FALLING, ISC_NOINPUT, ISC_LEVEL };

// write a register as the core would, through its registered callback
static void
port_io_write(avr_t * avr, avr_io_addr_t addr, uint8_t v)
{
	avr_io_addr_t a = AVR_DATA_TO_IO(addr);
	if (avr->io[a].w.c)
		avr->io[a].w.c(avr, addr, v, avr->io[a].w.param);
	else
		avr_core_watch_write(avr, addr, v);
}

static uint8_t
port_io_read(avr_t * avr, avr_io_addr_t addr)
{
	avr_io_addr_t a = AVR_DATA_TO_IO(addr);
	if (avr->io[a].r.c)
		return avr->io[a].r.c(avr, addr, avr->io[a].r.param);
	return avr->data[addr];
}

static void
port_flags_set(avr_port_t * p, uint8_t f)
{
	avr_t * avr = p->vport.io.avr;
	avr->data[p->r_base + P_INTFLAGS] = f;
	avr->data[p->r_vflags] = f;
	if (f)
		avr_raise_interrupt(avr, &p->pint);
	else
		avr_clear_sticky_interrupt(avr, &p->pint);
}

static uint8_t
port_read(avr_t * avr, avr_io_addr_t addr, void * param)
{
	avr_port_t * p = (avr_port_t *)param;
	int o = addr - p->r_base;
	uint8_t v;

	if (o <= P_DIRTGL)
		v = avr->data[p->vport.r_ddr];
	else if (o <= P_OUTTGL)
		v = avr->data[p->vport.r_port];
	else if (o == P_IN)
		v = port_io_read(avr, p->vport.r_pin);
	else
		v = avr->data[addr];
	avr->data[addr] = v;
	return v;
}

// pull-ups come from PINnCTRL, not from OUT as on the classic ports
static void
port_update_pullups(avr_port_t * p)
{
	avr_t * avr = p->vport.io.avr;
	avr_ioport_external_t e = { .name = p->vport.name };
	for (int i = 0; i < 8; i++)
		if (avr->data[p->r_base + P_PIN0CTRL + i] & PULLUPEN)
			e.mask |= 1 << i;
	e.value = e.mask;
	avr_ioctl(avr, AVR_IOCTL_IOPORT_SET_EXTERNAL(p->vport.name), &e);
	// let the port recompute its pins
	port_io_write(avr, p->vport.r_ddr, avr->data[p->vport.r_ddr]);
}

static void
port_write(avr_t * avr, avr_io_addr_t addr, uint8_t v, void * param)
{
	avr_port_t * p = (avr_port_t *)param;
	int o = addr - p->r_base;
	uint8_t dir = avr->data[p->vport.r_ddr];
	uint8_t out = avr->data[p->vport.r_port];

	switch (o) {
		case P_DIR:		port_io_write(avr, p->vport.r_ddr, v); break;
		case P_DIRSET:	port_io_write(avr, p->vport.r_ddr, dir | v); break;
		case P_DIRCLR:	port_io_write(avr, p->vport.r_ddr, dir & ~v); break;
		case P_DIRTGL:	port_io_write(avr, p->vport.r_ddr, dir ^ v); break;
		case P_OUT:		port_io_write(avr, p->vport.r_port, v); break;
		case P_OUTSET:	port_io_write(avr, p->vport.r_port, out | v); break;
		case P_OUTCLR:	port_io_write(avr, p->vport.r_port, out & ~v); break;
		case P_IN:
		case P_OUTTGL:	port_io_write(avr, p->vport.r_port, out ^ v); break;
		case P_INTFLAGS:
			port_flags_set(p, avr->data[addr] & ~v);
			break;
		default:
			avr_core_watch_write(avr, addr, v);
			if (o >= P_PIN0CTRL && o < P_PIN0CTRL + 8)
				port_update_pullups(p);
			break;
	}
}

static void
port_vflags_write(avr_t * avr, avr_io_addr_t addr, uint8_t v, void * param)
{
	avr_port_t * p = (avr_port_t *)param;
	port_flags_set(p, avr->data[addr] & ~v);
}

static void
port_pin_notify(avr_irq_t * irq, uint32_t value, void * param)
{
	avr_port_t * p = (avr_port_t *)param;
	avr_t * avr = p->vport.io.avr;
	int pin = irq->irq;
	int old = irq->value & 1, now = value & 1;
	int fire = 0;

	switch (ISC(avr->data[p->r_base + P_PIN0CTRL + pin])) {
		case ISC_BOTH:		fire = old != now; break;
		case ISC_RISING:	fire = !old && now; break;
		case ISC_FALLING:	fire = old && !now; break;
		case ISC_LEVEL:		fire = !now; break;	// approximation: on changes only
	}
	if (fire)
		port_flags_set(p, avr->data[p->r_base + P_INTFLAGS] | (1 << pin));
}

void
avr_port_init(avr_t * avr, avr_port_t * p)
{
	avr_ioport_init(avr, &p->vport);
	avr_register_vector(avr, &p->pint);
	for (int o = P_DIR; o < P_PIN0CTRL + 8; o++) {
		if (o > P_PORTCTRL && o < P_PIN0CTRL)
			continue;
		avr_register_io_write(avr, p->r_base + o, port_write, p);
		if (o <= P_IN)
			avr_register_io_read(avr, p->r_base + o, port_read, p);
	}
	avr_register_io_write(avr, p->r_vflags, port_vflags_write, p);
	for (int i = 0; i < 8; i++)
		avr_irq_register_notify(p->vport.io.irq + i, port_pin_notify, p);
}

void
avr_port_drive_pin(avr_t * avr, char port, uint8_t pin, uint8_t level)
{
	avr_irq_t * irq = avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ(port), pin);
	if (irq)
		avr_raise_irq(irq, AVR_IOPORT_OUTPUT | (level ? 1 : 0));
}
