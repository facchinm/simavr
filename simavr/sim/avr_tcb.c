/*
	avr_tcb.c

	16 bit Timer/Counter type B of the AVR-0/1 series (megaAVR 0, tinyAVR 0/1)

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
#include "avr_tcb.h"
#include "sim_cycle_timers.h"
#include "avr_tca.h"
#include "avr_port.h"

// register offsets from CTRLA
enum {
	TCB_CTRLA = 0, TCB_CTRLB = 1, TCB_EVCTRL = 4, TCB_INTCTRL = 5,
	TCB_INTFLAGS = 6, TCB_STATUS = 7, TCB_DBGCTRL = 8, TCB_TEMP = 9,
	TCB_CNTL = 10, TCB_CNTH = 11, TCB_CCMPL = 12, TCB_CCMPH = 13,
};
#define TCB_ENABLE		0x01
#define TCB_CLKSEL(v)	(((v) >> 1) & 3)
#define TCB_CNTMODE(v)	((v) & 7)
#define TCB_CAPT		0x01
#define TCB_CCMPEN		0x10
#define TCB_CCMPINIT	0x20

#define R(_o) (p->r_base + (_o))

#define TCB_CNTMODE_INT		0
#define TCB_CNTMODE_PWM8	7

// TOP of the count: CCMP, or CCMPL (period) in 8 bit PWM mode
static uint16_t
tcb_ccmp(avr_tcb_t * p)
{
	avr_t * avr = p->io.avr;
	if (TCB_CNTMODE(avr->data[R(TCB_CTRLB)]) == TCB_CNTMODE_PWM8)
		return avr->data[R(TCB_CCMPL)];
	return avr->data[R(TCB_CCMPL)] | (avr->data[R(TCB_CCMPH)] << 8);
}

static uint32_t
tcb_div(avr_tcb_t * p)
{
	static const uint16_t tca_div[8] = { 1, 2, 4, 8, 16, 64, 256, 1024 };
	avr_t * avr = p->io.avr;
	uint8_t a = avr->data[R(TCB_CTRLA)];

	uint8_t mode = TCB_CNTMODE(avr->data[R(TCB_CTRLB)]);
	if (!(a & TCB_ENABLE) ||
			(mode != TCB_CNTMODE_INT && mode != TCB_CNTMODE_PWM8))
		return 0;
	switch (TCB_CLKSEL(a)) {
		case 0: return 1;
		case 1: return 2;
		case 2: {
			uint8_t t = p->r_tca_ctrla ? avr->data[p->r_tca_ctrla] : 0;
			if (!(t & 1))
				return 0;	// TCA0 stopped
			return tca_div[(t >> 1) & 7];
		}
		default: return 0;	// event clock, not simulated
	}
}

// counter value now
static uint16_t
tcb_cnt(avr_tcb_t * p)
{
	avr_t * avr = p->io.avr;
	if (!p->div)
		return p->cnt;
	uint32_t period = (uint32_t)tcb_ccmp(p) + 1;
	uint64_t c = p->cnt + (avr->cycle - p->start) / p->div;
	return c % period;
}

static void
tcb_wo(avr_tcb_t * p, uint8_t level, int force)
{
	avr_t * avr = p->io.avr;
	uint8_t old = p->wo;
	p->wo = level = !!level;
	if (old != level)
		avr_raise_irq(p->io.irq + TCB_IRQ_WO, level);
	if ((old == level && !force) || !(avr->data[R(TCB_CTRLB)] & TCB_CCMPEN))
		return;
	int alt = p->r_portmux && (avr->data[p->r_portmux] & p->portmux_bit);
	char port = alt ? p->wo_alt_port : p->wo_port;
	if (port)
		avr_port_drive_pin(avr, port, alt ? p->wo_alt_pin : p->wo_pin, level);
}

static int
tcb_pwm8(avr_tcb_t * p)
{
	return TCB_CNTMODE(p->io.avr->data[R(TCB_CTRLB)]) == TCB_CNTMODE_PWM8;
}

// 8 bit PWM: the output goes low when the count reaches CCMPH
static avr_cycle_count_t
tcb_cmp(avr_t * avr, avr_cycle_count_t when, void * param)
{
	tcb_wo((avr_tcb_t *)param, 0, 0);
	return 0;
}

// 8 bit PWM: output level at count 'cnt', schedule the compare match
static void
tcb_pwm_sync(avr_tcb_t * p, uint16_t cnt, int force)
{
	avr_t * avr = p->io.avr;
	avr_cycle_timer_cancel(avr, tcb_cmp, p);
	if (!tcb_pwm8(p))
		return;
	uint8_t duty = avr->data[R(TCB_CCMPH)];
	uint8_t level = cnt < duty;
	if (!p->div && !force)
		return;
	tcb_wo(p, level, force);
	if (p->div && level && duty <= avr->data[R(TCB_CCMPL)])
		avr_cycle_timer_register(avr,
				(avr_cycle_count_t)(duty - cnt) * p->div, tcb_cmp, p);
}

static avr_cycle_count_t
tcb_wrap(avr_t * avr, avr_cycle_count_t when, void * param)
{
	avr_tcb_t * p = (avr_tcb_t *)param;

	p->cnt = 0;
	p->start = when;
	avr_raise_interrupt(avr, &p->capt);
	tcb_pwm_sync(p, 0, 0);
	if (!p->div)
		return 0;
	return when + ((avr_cycle_count_t)tcb_ccmp(p) + 1) * p->div;
}

// call after anything that changes the count rate, the count or the top
static void
tcb_resync(avr_tcb_t * p, uint16_t cnt)
{
	avr_t * avr = p->io.avr;

	avr_cycle_timer_cancel(avr, tcb_wrap, p);
	p->cnt = cnt;
	p->start = avr->cycle;
	p->div = tcb_div(p);
	if (p->div) {
		uint32_t top = tcb_ccmp(p);
		uint32_t left = cnt <= top ? top + 1 - cnt : 0x10000 - cnt + top + 1;
		avr_cycle_timer_register(avr, (avr_cycle_count_t)left * p->div, tcb_wrap, p);
	}
	tcb_pwm_sync(p, cnt, 0);
}

static uint8_t
tcb_read(avr_t * avr, avr_io_addr_t addr, void * param)
{
	avr_tcb_t * p = (avr_tcb_t *)param;

	switch (addr - p->r_base) {
		case TCB_CNTL: {
			uint16_t c = tcb_cnt(p);
			p->temp = c >> 8;
			avr->data[addr] = c;
		}	break;
		case TCB_CNTH:
			avr->data[addr] = p->temp;
			break;
		case TCB_STATUS:
			avr->data[addr] = p->div ? 1 : 0;
			break;
	}
	return avr->data[addr];
}

static void
tcb_write(avr_t * avr, avr_io_addr_t addr, uint8_t v, void * param)
{
	avr_tcb_t * p = (avr_tcb_t *)param;
	uint16_t cnt = tcb_cnt(p);
	uint8_t ctrlb = avr->data[R(TCB_CTRLB)];

	switch (addr - p->r_base) {
		case TCB_INTFLAGS:
			avr->data[addr] &= ~v;	// write one to clear
			if (v & TCB_CAPT)
				avr_clear_sticky_interrupt(avr, &p->capt);
			return;
		case TCB_CNTL:
		case TCB_CCMPL:
			p->temp = v;
			return;
		case TCB_CNTH:
			cnt = (v << 8) | p->temp;
			avr->data[R(TCB_CNTL)] = p->temp;
			break;
		case TCB_CCMPH:
			avr->data[R(TCB_CCMPL)] = p->temp;
			break;
		case TCB_STATUS:
			return;	// read only
	}
	avr_core_watch_write(avr, addr, v);
	tcb_resync(p, cnt);
	// the output got enabled: put the current level on the pin
	if (addr == R(TCB_CTRLB) && (v & ~ctrlb & TCB_CCMPEN))
		tcb_pwm_sync(p, cnt, 1);
	// a flag that was raised while the interrupt was disabled
	if ((avr->data[R(TCB_INTCTRL)] & TCB_CAPT) &&
			(avr->data[R(TCB_INTFLAGS)] & TCB_CAPT))
		avr_raise_interrupt(avr, &p->capt);
}

// TCA0 clock changed: the CLKTCA prescaler may have. TCA0.CTRLA is already
// written when this is called.
static void
tcb_tca_clk(struct avr_irq_t * irq, uint32_t value, void * param)
{
	avr_tcb_t * p = (avr_tcb_t *)param;
	if (TCB_CLKSEL(p->io.avr->data[R(TCB_CTRLA)]) != 2)
		return;
	// the count up to now was at the old rate
	uint16_t cnt = tcb_cnt(p);
	tcb_resync(p, cnt);
}

static void
tcb_reset(avr_io_t * io)
{
	avr_tcb_t * p = (avr_tcb_t *)io;
	avr_cycle_timer_cancel(p->io.avr, tcb_wrap, p);
	avr_cycle_timer_cancel(p->io.avr, tcb_cmp, p);
	p->wo = 0;
	p->cnt = 0;
	p->div = 0;
	p->temp = 0;
}

static const char * irq_names[TCB_IRQ_COUNT] = {
	[TCB_IRQ_WO] = ">wo",
};

static avr_io_t _io = {
	.kind = "tcb",
	.reset = tcb_reset,
	.irq_names = irq_names,
};

void
avr_tcb_init(avr_t * avr, avr_tcb_t * p)
{
	p->io = _io;
	avr_register_io(avr, &p->io);
	avr_register_vector(avr, &p->capt);
	avr_io_setirqs(&p->io, AVR_IOCTL_TCB_GETIRQ(p->name), TCB_IRQ_COUNT, NULL);

	static const uint8_t regs[] = { TCB_CTRLA, TCB_CTRLB, TCB_INTCTRL, TCB_INTFLAGS,
		TCB_STATUS, TCB_CNTL, TCB_CNTH, TCB_CCMPL, TCB_CCMPH };
	for (int i = 0; i < sizeof(regs); i++)
		avr_register_io_write(avr, R(regs[i]), tcb_write, p);
	avr_register_io_read(avr, R(TCB_CNTL), tcb_read, p);
	avr_register_io_read(avr, R(TCB_CNTH), tcb_read, p);
	avr_register_io_read(avr, R(TCB_STATUS), tcb_read, p);
	if (p->r_tca_ctrla) {
		// TCA0 must be initialized first
		avr_irq_t * clk = avr_io_getirq(avr, AVR_IOCTL_TCA_GETIRQ('0'), TCA_IRQ_CLK);
		if (clk)
			avr_irq_register_notify(clk, tcb_tca_clk, p);
	}
}
