/*
	avr_twi_xt.c

	TWI of the AVR-0/1 series (megaAVR 0, tinyAVR 0/1)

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

#include <stdio.h>
#include "avr_twi_xt.h"
#include "sim_cycle_timers.h"

// register offsets from CTRLA
enum {
	TWI_CTRLA = 0, TWI_DUALCTRL = 1, TWI_DBGCTRL = 2,
	TWI_MCTRLA = 3, TWI_MCTRLB = 4, TWI_MSTATUS = 5, TWI_MBAUD = 6,
	TWI_MADDR = 7, TWI_MDATA = 8,
	TWI_SCTRLA = 9, TWI_SCTRLB = 10, TWI_SSTATUS = 11, TWI_SADDR = 12,
	TWI_SDATA = 13, TWI_SADDRMASK = 14,
};
// MCTRLA
#define TWI_RIEN		0x80
#define TWI_WIEN		0x40
#define TWI_SMEN		0x02
#define TWI_ENABLE		0x01
// MCTRLB
#define TWI_FLUSH		0x08
#define TWI_ACKACT		0x04	// 1: NACK
#define TWI_MCMD(v)		((v) & 3)
enum { MCMD_NOACT = 0, MCMD_REPSTART, MCMD_RECVTRANS, MCMD_STOP };
// MSTATUS
#define TWI_RIF			0x80
#define TWI_WIF			0x40
#define TWI_CLKHOLD		0x20
#define TWI_RXACK		0x10	// 1: NACK received
#define TWI_ARBLOST		0x08
#define TWI_BUSERR		0x04
#define TWI_BUSSTATE	0x03
enum { BUS_UNKNOWN = 0, BUS_IDLE, BUS_OWNER, BUS_BUSY };

#define R(_o) (p->r_base + (_o))

static void
twi_update_irq(avr_twi_xt_t * p)
{
	avr_t * avr = p->io.avr;
	uint8_t s = avr->data[R(TWI_MSTATUS)];
	uint8_t a = avr->data[R(TWI_MCTRLA)];

	if (((s & TWI_RIF) && (a & TWI_RIEN)) || ((s & TWI_WIF) && (a & TWI_WIEN)))
		avr_raise_interrupt(avr, &p->twim);
	else
		avr_clear_sticky_interrupt(avr, &p->twim);
}

static void
twi_set_busstate(avr_twi_xt_t * p, uint8_t state)
{
	avr_t * avr = p->io.avr;
	avr->data[R(TWI_MSTATUS)] = (avr->data[R(TWI_MSTATUS)] & ~TWI_BUSSTATE) | state;
}

// clearing RIF/WIF releases the clock
static void
twi_clear_flags(avr_twi_xt_t * p)
{
	avr_t * avr = p->io.avr;
	avr->data[R(TWI_MSTATUS)] &= ~(TWI_RIF | TWI_WIF | TWI_CLKHOLD);
	twi_update_irq(p);
}

static avr_cycle_count_t
twi_done(avr_t * avr, avr_cycle_count_t when, void * param)
{
	avr_twi_xt_t * p = (avr_twi_xt_t *)param;
	uint8_t s = avr->data[R(TWI_MSTATUS)] & ~TWI_RXACK;

	if (!p->ack)
		s |= TWI_RXACK;
	if (p->next & TWI_RIF)
		avr->data[R(TWI_MDATA)] = p->rx;
	avr->data[R(TWI_MSTATUS)] = s | p->next | TWI_CLKHOLD;
	p->next = 0;
	twi_update_irq(p);
	return 0;
}

// SCL cycles of a transfer to CPU cycles (bus rise time ignored)
static void
twi_schedule(avr_twi_xt_t * p, int bits, uint8_t flag)
{
	avr_t * avr = p->io.avr;
	uint32_t bit = 10 + 2 * avr->data[R(TWI_MBAUD)];
	p->next = flag;
	avr_cycle_timer_register(avr, bits * bit, twi_done, p);
}

static void
twi_msg(avr_twi_xt_t * p, uint8_t msg, uint8_t data)
{
	avr_raise_irq(p->io.irq + TWI_IRQ_OUTPUT, avr_twi_irq_msg(msg, p->addr, data));
}

// clock in a byte from the slave
static void
twi_receive(avr_twi_xt_t * p, int bits)
{
	p->rx = 0xff;	// nobody drives SDA
	twi_msg(p, TWI_COND_READ | TWI_COND_ACK, 0);
	twi_schedule(p, bits, TWI_RIF);
}

static void
twi_start(avr_twi_xt_t * p, uint8_t addr)
{
	avr_t * avr = p->io.avr;

	twi_clear_flags(p);
	p->addr = addr;
	p->owner = 1;
	twi_set_busstate(p, BUS_OWNER);
	p->ack = 0;
	AVR_LOG(avr, LOG_TRACE, "TWI%c: start %02x\n", p->name, addr);
	twi_msg(p, TWI_COND_START | TWI_COND_ADDR, 0);
	if ((addr & 1) && p->ack)
		twi_receive(p, 19);	// address, then the first byte
	else
		twi_schedule(p, 10, TWI_WIF);
}

static void
twi_stop(avr_twi_xt_t * p)
{
	if (p->owner)
		twi_msg(p, TWI_COND_STOP, 1);
	p->owner = 0;
	twi_set_busstate(p, BUS_IDLE);
}

static void
twi_cancel(avr_twi_xt_t * p)
{
	avr_cycle_timer_cancel(p->io.avr, twi_done, p);
	p->next = 0;
}

static uint8_t
twi_read_mdata(avr_t * avr, avr_io_addr_t addr, void * param)
{
	avr_twi_xt_t * p = (avr_twi_xt_t *)param;
	uint8_t v = avr->data[addr];

	if (p->next)
		return v;
	twi_clear_flags(p);
	// smart mode: reading the data sends ACKACT, and ACK goes on
	if ((avr->data[R(TWI_MCTRLA)] & TWI_SMEN) && p->owner && (p->addr & 1) &&
			!(avr->data[R(TWI_MCTRLB)] & TWI_ACKACT))
		twi_receive(p, 9);
	return v;
}

static void
twi_write(avr_t * avr, avr_io_addr_t addr, uint8_t v, void * param)
{
	avr_twi_xt_t * p = (avr_twi_xt_t *)param;
	uint8_t enabled = avr->data[R(TWI_MCTRLA)] & TWI_ENABLE;

	switch (addr - p->r_base) {
		case TWI_MCTRLA:
			avr->data[addr] = v;
			if (!(v & TWI_ENABLE)) {
				twi_cancel(p);
				p->owner = 0;
				avr->data[R(TWI_MSTATUS)] = 0;
			}
			twi_update_irq(p);
			break;
		case TWI_MCTRLB:
			avr->data[addr] = v & TWI_ACKACT;	// MCMD and FLUSH read as 0
			if (v & TWI_FLUSH) {
				twi_cancel(p);
				p->owner = 0;
				avr->data[R(TWI_MSTATUS)] &= ~(TWI_RIF | TWI_WIF | TWI_CLKHOLD | TWI_RXACK);
				if (enabled)
					twi_set_busstate(p, BUS_IDLE);
				twi_update_irq(p);
				break;
			}
			if (!enabled || p->next || TWI_MCMD(v) == MCMD_NOACT)
				break;
			twi_clear_flags(p);
			switch (TWI_MCMD(v)) {
				case MCMD_REPSTART:
					// the repeated start goes out with the next MADDR write
					break;
				case MCMD_RECVTRANS:
					if (p->owner && (p->addr & 1) && !(v & TWI_ACKACT))
						twi_receive(p, 9);
					break;
				case MCMD_STOP:
					twi_stop(p);
					break;
			}
			break;
		case TWI_MSTATUS: {
			uint8_t s = avr->data[addr];
			s &= ~(v & (TWI_RIF | TWI_WIF | TWI_ARBLOST | TWI_BUSERR));
			if (v & (TWI_RIF | TWI_WIF))
				s &= ~TWI_CLKHOLD;
			if ((v & TWI_BUSSTATE) == BUS_IDLE) {	// force the bus idle
				s = (s & ~TWI_BUSSTATE) | BUS_IDLE;
				p->owner = 0;
			}
			avr->data[addr] = s;
			twi_update_irq(p);
		}	break;
		case TWI_MADDR:
			avr->data[addr] = v;
			if (!enabled)
				break;
			if (p->next) {
				AVR_LOG(avr, LOG_WARNING, "TWI%c: MADDR written during a transfer\n", p->name);
				break;
			}
			twi_start(p, v);
			break;
		case TWI_MDATA:
			avr->data[addr] = v;
			if (!enabled || p->next || !p->owner || (p->addr & 1))
				break;
			twi_clear_flags(p);
			p->ack = 0;
			twi_msg(p, TWI_COND_WRITE, v);
			twi_schedule(p, 9, TWI_WIF);
			break;
		case TWI_SCTRLA:
			avr->data[addr] = v;
			if ((v & TWI_ENABLE) && !p->warned) {
				AVR_LOG(avr, LOG_WARNING, "TWI%c: slave mode is not simulated\n", p->name);
				p->warned = 1;
			}
			break;
	}
}

static void
twi_irq_input(struct avr_irq_t * irq, uint32_t value, void * param)
{
	avr_twi_xt_t * p = (avr_twi_xt_t *)param;
	avr_twi_msg_irq_t msg = { .u.v = value };

	if (!(p->io.avr->data[R(TWI_MCTRLA)] & TWI_ENABLE))
		return;
	if (msg.u.twi.msg & TWI_COND_ACK)
		p->ack = msg.u.twi.data & 1;
	if (msg.u.twi.msg & TWI_COND_READ)
		p->rx = msg.u.twi.data;
}

static void
twi_reset(avr_io_t * io)
{
	avr_twi_xt_t * p = (avr_twi_xt_t *)io;
	twi_cancel(p);
	p->owner = p->ack = 0;
	p->warned = 0;
	avr_irq_register_notify(p->io.irq + TWI_IRQ_INPUT, twi_irq_input, p);
}

static const char * irq_names[TWI_IRQ_COUNT] = {
	[TWI_IRQ_INPUT] = "32<input",
	[TWI_IRQ_OUTPUT] = "32>output",
	[TWI_IRQ_STATUS] = "8>status",
};

static avr_io_t _io = {
	.kind = "twi",
	.reset = twi_reset,
	.irq_names = irq_names,
};

void
avr_twi_xt_init(avr_t * avr, avr_twi_xt_t * p)
{
	p->io = _io;
	avr_register_io(avr, &p->io);
	avr_register_vector(avr, &p->twim);
	avr_io_setirqs(&p->io, AVR_IOCTL_TWI_GETIRQ(p->name), TWI_IRQ_COUNT, NULL);

	static const uint8_t regs[] = { TWI_MCTRLA, TWI_MCTRLB, TWI_MSTATUS,
		TWI_MADDR, TWI_MDATA, TWI_SCTRLA };
	for (int i = 0; i < sizeof(regs); i++)
		avr_register_io_write(avr, R(regs[i]), twi_write, p);
	avr_register_io_read(avr, R(TWI_MDATA), twi_read_mdata, p);
}
