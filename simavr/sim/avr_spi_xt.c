/*
	avr_spi_xt.c

	SPI of the AVR-0/1 series (megaAVR 0, tinyAVR 0/1)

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
#include "avr_spi_xt.h"
#include "sim_cycle_timers.h"

// register offsets from CTRLA
enum {
	SPI_CTRLA = 0, SPI_CTRLB = 1, SPI_INTCTRL = 2, SPI_INTFLAGS = 3, SPI_DATA = 4,
};
#define SPI_ENABLE		0x01
#define SPI_CLK2X		0x10
#define SPI_MASTER		0x20
#define SPI_BUFEN		0x80	// CTRLB
#define SPI_IF			0x80	// INTFLAGS
#define SPI_WRCOL		0x40

#define R(_o) (p->r_base + (_o))

static avr_cycle_count_t
spi_done(avr_t * avr, avr_cycle_count_t when, void * param)
{
	avr_spi_xt_t * p = (avr_spi_xt_t *)param;

	p->busy = 0;
	if (!(avr->data[R(SPI_CTRLA)] & SPI_ENABLE))
		return 0;
	// a device on the bus answers through SPI_IRQ_INPUT while the byte
	// goes out; with nothing connected DATA keeps the byte sent
	p->rx = p->tx;
	avr_raise_irq(p->io.irq + SPI_IRQ_OUTPUT, p->tx);
	avr->data[R(SPI_DATA)] = p->rx;
	avr_raise_interrupt(avr, &p->spi);
	return 0;
}

static uint8_t
spi_read_data(avr_t * avr, avr_io_addr_t addr, void * param)
{
	avr_spi_xt_t * p = (avr_spi_xt_t *)param;
	// accessing DATA after reading INTFLAGS clears IF and WRCOL
	avr->data[R(SPI_INTFLAGS)] &= ~(SPI_IF | SPI_WRCOL);
	avr_clear_sticky_interrupt(avr, &p->spi);
	return avr->data[addr];
}

static void
spi_write(avr_t * avr, avr_io_addr_t addr, uint8_t v, void * param)
{
	static const uint8_t presc[4] = { 4, 16, 64, 128 };
	avr_spi_xt_t * p = (avr_spi_xt_t *)param;
	uint8_t a = avr->data[R(SPI_CTRLA)];

	switch (addr - p->r_base) {
		case SPI_DATA:
			if (p->busy) {
				avr->data[R(SPI_INTFLAGS)] |= SPI_WRCOL;
				return;
			}
			avr->data[R(SPI_INTFLAGS)] &= ~(SPI_IF | SPI_WRCOL);
			avr_clear_sticky_interrupt(avr, &p->spi);
			p->tx = v;
			if ((a & (SPI_ENABLE | SPI_MASTER)) == (SPI_ENABLE | SPI_MASTER)) {
				uint32_t div = presc[(a >> 1) & 3];
				if (a & SPI_CLK2X)
					div >>= 1;
				p->busy = 1;
				avr_cycle_timer_register(avr, div * 8, spi_done, p);
			}
			break;
		case SPI_INTFLAGS:
			avr->data[addr] &= ~v;
			if (v & SPI_IF)
				avr_clear_sticky_interrupt(avr, &p->spi);
			break;
		case SPI_CTRLB:
			avr_core_watch_write(avr, addr, v);
			if ((v & SPI_BUFEN) && !p->warned) {
				AVR_LOG(avr, LOG_WARNING, "SPI%c: buffer mode is not "
						"simulated, running in normal mode\n", p->name);
				p->warned = 1;
			}
			break;
		case SPI_CTRLA:
			avr_core_watch_write(avr, addr, v);
			if (!(v & SPI_ENABLE)) {
				avr_cycle_timer_cancel(avr, spi_done, p);
				p->busy = 0;
			}
			break;
	}
}

static void
spi_irq_input(struct avr_irq_t * irq, uint32_t value, void * param)
{
	avr_spi_xt_t * p = (avr_spi_xt_t *)param;
	avr_t * avr = p->io.avr;
	uint8_t a = avr->data[R(SPI_CTRLA)];

	if (!(a & SPI_ENABLE))
		return;
	p->rx = value;
	if (a & SPI_MASTER)
		return;	// the master transfer completes in spi_done()
	// slave: the byte came in, ours went out
	avr->data[R(SPI_DATA)] = value;
	avr_raise_interrupt(avr, &p->spi);
	avr_raise_irq(p->io.irq + SPI_IRQ_OUTPUT, p->tx);
}

static void
spi_reset(avr_io_t * io)
{
	avr_spi_xt_t * p = (avr_spi_xt_t *)io;
	avr_cycle_timer_cancel(p->io.avr, spi_done, p);
	p->busy = 0;
	p->warned = 0;
	avr_irq_register_notify(p->io.irq + SPI_IRQ_INPUT, spi_irq_input, p);
}

static const char * irq_names[SPI_IRQ_COUNT] = {
	[SPI_IRQ_INPUT] = "8<in",
	[SPI_IRQ_OUTPUT] = "8>out",
};

static avr_io_t _io = {
	.kind = "spi",
	.reset = spi_reset,
	.irq_names = irq_names,
};

void
avr_spi_xt_init(avr_t * avr, avr_spi_xt_t * p)
{
	p->io = _io;
	avr_register_io(avr, &p->io);
	avr_register_vector(avr, &p->spi);
	avr_io_setirqs(&p->io, AVR_IOCTL_SPI_GETIRQ(p->name), SPI_IRQ_COUNT, NULL);

	avr_register_io_write(avr, R(SPI_CTRLA), spi_write, p);
	avr_register_io_write(avr, R(SPI_CTRLB), spi_write, p);
	avr_register_io_write(avr, R(SPI_INTFLAGS), spi_write, p);
	avr_register_io_write(avr, R(SPI_DATA), spi_write, p);
	avr_register_io_read(avr, R(SPI_DATA), spi_read_data, p);
}
