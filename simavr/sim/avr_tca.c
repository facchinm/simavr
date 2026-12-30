/*
	avr_tca.c

	16 bit Timer/Counter type A of the AVR-0/1 series (megaAVR 0, tinyAVR 0/1)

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
#include "avr_tca.h"
#include "avr_port.h"
#include "sim_cycle_timers.h"

// register offsets from CTRLA (single mode)
enum {
	TCA_CTRLA = 0x00, TCA_CTRLB = 0x01, TCA_CTRLC = 0x02, TCA_CTRLD = 0x03,
	TCA_CTRLECLR = 0x04, TCA_CTRLESET = 0x05,
	TCA_CTRLFCLR = 0x06, TCA_CTRLFSET = 0x07,
	TCA_EVCTRL = 0x09, TCA_INTCTRL = 0x0a, TCA_INTFLAGS = 0x0b,
	TCA_DBGCTRL = 0x0e, TCA_TEMP = 0x0f,
	TCA_CNT = 0x20, TCA_PER = 0x26, TCA_CMP0 = 0x28,
	TCA_PERBUF = 0x36, TCA_CMP0BUF = 0x38,
};
#define TCA_ENABLE			0x01
#define TCA_WGMODE(v)		((v) & 7)
#define TCA_CMPEN(n)		(0x10 << (n))
#define TCA_SPLITM			0x01
#define TCA_DIR				0x01	// CTRLE
#define TCA_LUPD			0x02
#define TCA_CMD(v)			(((v) >> 2) & 3)
#define TCA_PERBV			0x01	// CTRLF
#define TCA_CMPBV(n)		(0x02 << (n))
#define TCA_OVF				0x01	// INTCTRL/INTFLAGS
#define TCA_CMPF(n)			(0x10 << (n))

enum { WG_NORMAL = 0, WG_FRQ = 1, WG_SINGLESLOPE = 3 };

#define R(_o) (p->r_base + (_o))
#define R16(_o) (avr->data[R(_o)] | (avr->data[R(_o) + 1] << 8))

static const uint16_t tca_prescaler[8] = { 1, 2, 4, 8, 16, 64, 256, 1024 };

static uint16_t
tca_cmp(avr_tca_t * p, int n)
{
	avr_t * avr = p->io.avr;
	return R16(TCA_CMP0 + 2 * n);
}

static uint16_t
tca_top(avr_tca_t * p)
{
	avr_t * avr = p->io.avr;
	if (TCA_WGMODE(avr->data[R(TCA_CTRLB)]) == WG_FRQ)
		return tca_cmp(p, 0);
	return R16(TCA_PER);
}

static uint32_t
tca_div(avr_tca_t * p)
{
	avr_t * avr = p->io.avr;
	uint8_t a = avr->data[R(TCA_CTRLA)];
	if (!(a & TCA_ENABLE))
		return 0;
	uint8_t mode = TCA_WGMODE(avr->data[R(TCA_CTRLB)]);
	if ((avr->data[R(TCA_CTRLD)] & TCA_SPLITM) ||
			(avr->data[R(TCA_CTRLESET)] & TCA_DIR) ||
			(mode != WG_NORMAL && mode != WG_FRQ && mode != WG_SINGLESLOPE)) {
		if (!p->warned)
			AVR_LOG(avr, LOG_WARNING, "TCA%c: split mode, dual slope and "
					"down counting are not simulated\n", p->name);
		p->warned = 1;
		return 0;
	}
	return tca_prescaler[(a >> 1) & 7];
}

// count steps from 'cnt' to the overflow
static uint32_t
tca_steps_to_wrap(avr_tca_t * p, uint16_t cnt)
{
	uint16_t top = tca_top(p);
	return cnt <= top ? top + 1 - cnt : 0x10000 - cnt;
}

// counter value now
static uint16_t
tca_cnt(avr_tca_t * p)
{
	avr_t * avr = p->io.avr;
	if (!p->div)
		return p->cnt;
	uint64_t elapsed = (avr->cycle - p->start) / p->div;
	uint32_t wrap = tca_steps_to_wrap(p, p->cnt);
	if (elapsed < wrap)
		return p->cnt + elapsed;
	return (elapsed - wrap) % ((uint32_t)tca_top(p) + 1);
}

// drive the waveform output n, on the pin if the compare channel is enabled
static void
tca_wo(avr_tca_t * p, int n, uint8_t level, int force)
{
	avr_t * avr = p->io.avr;
	uint8_t old = (p->wo >> n) & 1;
	level = !!level;
	p->wo = (p->wo & ~(1 << n)) | (level << n);
	if (old != level)
		avr_raise_irq(p->io.irq + TCA_IRQ_WO0 + n, level);
	if ((old != level || force) && (avr->data[R(TCA_CTRLB)] & TCA_CMPEN(n))) {
		uint8_t port = p->r_portmux ? avr->data[p->r_portmux] & 7 : 0;
		avr_port_drive_pin(avr, 'A' + port, n, level);
	}
}

static void
tca_update_irqs(avr_tca_t * p)
{
	avr_t * avr = p->io.avr;
	uint8_t act = avr->data[R(TCA_INTFLAGS)] & avr->data[R(TCA_INTCTRL)];

	if (act & TCA_OVF)
		avr_raise_interrupt(avr, &p->ovf);
	else
		avr_clear_sticky_interrupt(avr, &p->ovf);
	for (int i = 0; i < 3; i++) {
		if (act & TCA_CMPF(i))
			avr_raise_interrupt(avr, &p->cmp[i]);
		else
			avr_clear_sticky_interrupt(avr, &p->cmp[i]);
	}
}

// UPDATE condition: buffered registers to the real ones
static void
tca_update(avr_tca_t * p)
{
	avr_t * avr = p->io.avr;
	uint8_t bv = avr->data[R(TCA_CTRLFSET)];

	if (avr->data[R(TCA_CTRLESET)] & TCA_LUPD)
		return;
	if (bv & TCA_PERBV) {
		avr->data[R(TCA_PER)] = avr->data[R(TCA_PERBUF)];
		avr->data[R(TCA_PER) + 1] = avr->data[R(TCA_PERBUF) + 1];
	}
	for (int i = 0; i < 3; i++)
		if (bv & TCA_CMPBV(i)) {
			avr->data[R(TCA_CMP0 + 2 * i)] = avr->data[R(TCA_CMP0BUF + 2 * i)];
			avr->data[R(TCA_CMP0 + 2 * i) + 1] = avr->data[R(TCA_CMP0BUF + 2 * i) + 1];
		}
	avr->data[R(TCA_CTRLFSET)] = avr->data[R(TCA_CTRLFCLR)] = 0;
}

// the events at count 'cnt': overflow (if 'wrap') then compare matches
static void
tca_events(avr_tca_t * p, uint16_t cnt, int wrap)
{
	avr_t * avr = p->io.avr;
	uint8_t mode = TCA_WGMODE(avr->data[R(TCA_CTRLB)]);

	if (wrap) {
		avr->data[R(TCA_INTFLAGS)] |= TCA_OVF;
		tca_update(p);
		if (mode == WG_SINGLESLOPE)
			for (int i = 0; i < 3; i++)
				if (tca_cmp(p, i))	// CMP = BOTTOM: the output stays low
					tca_wo(p, i, 1, 0);
	}
	for (int i = 0; i < 3; i++) {
		if (tca_cmp(p, i) != cnt)
			continue;
		avr->data[R(TCA_INTFLAGS)] |= TCA_CMPF(i);
		if (mode == WG_SINGLESLOPE)
			tca_wo(p, i, 0, 0);
		else if (mode == WG_FRQ)
			tca_wo(p, i, !((p->wo >> i) & 1), 0);
	}
	tca_update_irqs(p);
}

// steps from 'cnt' to the next event, sets ev_cnt/ev_wrap
static uint32_t
tca_next_event(avr_tca_t * p, uint16_t cnt)
{
	uint32_t steps = tca_steps_to_wrap(p, cnt);
	p->ev_cnt = 0;
	p->ev_wrap = 1;
	for (int i = 0; i < 3; i++) {
		uint16_t c = tca_cmp(p, i);
		if (c > cnt && (uint32_t)(c - cnt) < steps) {
			steps = c - cnt;
			p->ev_cnt = c;
			p->ev_wrap = 0;
		}
	}
	return steps;
}

static avr_cycle_count_t
tca_event_timer(avr_t * avr, avr_cycle_count_t when, void * param)
{
	avr_tca_t * p = (avr_tca_t *)param;

	p->cnt = p->ev_cnt;
	p->start = when;
	tca_events(p, p->cnt, p->ev_wrap);
	if (!p->div)
		return 0;
	return when + (avr_cycle_count_t)tca_next_event(p, p->cnt) * p->div;
}

static void
tca_resync(avr_tca_t * p, uint16_t cnt)
{
	avr_t * avr = p->io.avr;
	avr_cycle_timer_cancel(avr, tca_event_timer, p);
	p->cnt = cnt;
	p->start = avr->cycle;
	p->div = tca_div(p);
	if (p->div)
		avr_cycle_timer_register(avr,
				(avr_cycle_count_t)tca_next_event(p, cnt) * p->div,
				tca_event_timer, p);
}

// waveform levels for the current count, when the outputs get enabled
static void
tca_wo_refresh(avr_tca_t * p, uint8_t enabled_now)
{
	avr_t * avr = p->io.avr;
	uint8_t mode = TCA_WGMODE(avr->data[R(TCA_CTRLB)]);
	uint16_t cnt = tca_cnt(p);

	for (int i = 0; i < 3; i++) {
		if (!(enabled_now & TCA_CMPEN(i)))
			continue;
		uint8_t level = (p->wo >> i) & 1;
		if (mode == WG_SINGLESLOPE)
			level = cnt < tca_cmp(p, i);
		tca_wo(p, i, level, 1);
	}
}

static uint8_t
tca_read(avr_t * avr, avr_io_addr_t addr, void * param)
{
	avr_tca_t * p = (avr_tca_t *)param;
	uint8_t o = addr - p->r_base;

	switch (o) {
		case TCA_CNT: {
			uint16_t c = tca_cnt(p);
			avr->data[R(TCA_TEMP)] = c >> 8;
			return c;
		}
		case TCA_CTRLECLR:
			return avr->data[R(TCA_CTRLESET)];
		case TCA_CTRLFCLR:
			return avr->data[R(TCA_CTRLFSET)];
		default:
			// low byte of a 16 bit register: the high byte goes to TEMP
			if ((o >= TCA_CNT && !(o & 1))) {
				avr->data[R(TCA_TEMP)] = avr->data[addr + 1];
				return avr->data[addr];
			}
			if (o > TCA_CNT && (o & 1))
				return avr->data[R(TCA_TEMP)];
			return avr->data[addr];
	}
}

static void
tca_write(avr_t * avr, avr_io_addr_t addr, uint8_t v, void * param)
{
	avr_tca_t * p = (avr_tca_t *)param;
	uint8_t o = addr - p->r_base;
	uint16_t cnt = tca_cnt(p);
	uint8_t ctrlb = avr->data[R(TCA_CTRLB)];

	if (o >= TCA_CNT) {
		// 16 bit registers, through TEMP
		if (!(o & 1)) {
			avr->data[R(TCA_TEMP)] = v;
			return;
		}
		avr->data[addr - 1] = avr->data[R(TCA_TEMP)];
		avr->data[addr] = v;
		o--;
		if (o == TCA_CNT)
			cnt = R16(TCA_CNT);
		else if (o == TCA_PERBUF)
			avr->data[R(TCA_CTRLFSET)] |= TCA_PERBV;
		else if (o >= TCA_CMP0BUF)
			avr->data[R(TCA_CTRLFSET)] |= TCA_CMPBV((o - TCA_CMP0BUF) / 2);
		avr->data[R(TCA_CTRLFCLR)] = avr->data[R(TCA_CTRLFSET)];
		tca_resync(p, cnt);
		return;
	}
	switch (o) {
		case TCA_INTFLAGS:
			avr->data[addr] &= ~v;	// write one to clear
			tca_update_irqs(p);
			return;
		case TCA_INTCTRL:
			avr->data[addr] = v;
			tca_update_irqs(p);
			return;
		case TCA_CTRLECLR:
		case TCA_CTRLESET: {
			uint8_t e = avr->data[R(TCA_CTRLESET)] & 3;
			e = o == TCA_CTRLESET ? e | (v & 3) : e & ~(v & 3);
			avr->data[R(TCA_CTRLESET)] = avr->data[R(TCA_CTRLECLR)] = e;
			switch (TCA_CMD(v)) {
				case 1:	// UPDATE
					tca_update(p);
					break;
				case 2:	// RESTART
					cnt = 0;
					p->wo = 0;
					break;
				case 3:	// RESET, when stopped
					if (!(avr->data[R(TCA_CTRLA)] & TCA_ENABLE)) {
						for (int i = TCA_CTRLA; i <= TCA_CMP0BUF + 5; i++)
							avr->data[R(i)] = 0;
						cnt = 0;
						p->wo = 0;
					}
					break;
			}
		}	break;
		case TCA_CTRLFCLR:
		case TCA_CTRLFSET: {
			uint8_t f = avr->data[R(TCA_CTRLFSET)];
			f = o == TCA_CTRLFSET ? f | v : f & ~v;
			avr->data[R(TCA_CTRLFSET)] = avr->data[R(TCA_CTRLFCLR)] = f & 0x0f;
		}	return;
		default:
			avr_core_watch_write(avr, addr, v);
	}
	tca_resync(p, cnt);
	if (o == TCA_CTRLA)	// the CLKTCA clock of the TCBs
		avr_raise_irq(p->io.irq + TCA_IRQ_CLK,
				v & TCA_ENABLE ? tca_prescaler[(v >> 1) & 7] : 0);
	if (o == TCA_CTRLB)
		tca_wo_refresh(p, v & ~ctrlb & 0x70);
}

static void
tca_reset(avr_io_t * io)
{
	avr_tca_t * p = (avr_tca_t *)io;
	avr_t * avr = p->io.avr;
	avr_cycle_timer_cancel(avr, tca_event_timer, p);
	p->cnt = 0;
	p->div = 0;
	p->wo = 0;
	p->warned = 0;
	// PER and PERBUF reset to 0xffff
	avr->data[R(TCA_PER)] = avr->data[R(TCA_PER) + 1] = 0xff;
	avr->data[R(TCA_PERBUF)] = avr->data[R(TCA_PERBUF) + 1] = 0xff;
}

static const char * irq_names[TCA_IRQ_COUNT] = {
	[TCA_IRQ_WO0] = ">wo0",
	[TCA_IRQ_WO1] = ">wo1",
	[TCA_IRQ_WO2] = ">wo2",
	[TCA_IRQ_CLK] = "16>clk",
};

static avr_io_t _io = {
	.kind = "tca",
	.reset = tca_reset,
	.irq_names = irq_names,
};

void
avr_tca_init(avr_t * avr, avr_tca_t * p)
{
	p->io = _io;
	avr_register_io(avr, &p->io);
	avr_register_vector(avr, &p->ovf);
	for (int i = 0; i < 3; i++)
		avr_register_vector(avr, &p->cmp[i]);
	avr_io_setirqs(&p->io, AVR_IOCTL_TCA_GETIRQ(p->name), TCA_IRQ_COUNT, NULL);

	static const uint8_t regs[] = {
		TCA_CTRLA, TCA_CTRLB, TCA_CTRLC, TCA_CTRLD,
		TCA_CTRLECLR, TCA_CTRLESET, TCA_CTRLFCLR, TCA_CTRLFSET,
		TCA_INTCTRL, TCA_INTFLAGS,
	};
	for (int i = 0; i < sizeof(regs); i++)
		avr_register_io_write(avr, R(regs[i]), tca_write, p);
	avr_register_io_read(avr, R(TCA_CTRLECLR), tca_read, p);
	avr_register_io_read(avr, R(TCA_CTRLFCLR), tca_read, p);
	for (int i = TCA_CNT; i < TCA_CMP0BUF + 6; i++) {
		if (i >= TCA_CNT + 2 && i < TCA_PER)
			continue;	// reserved
		if (i >= TCA_CMP0 + 6 && i < TCA_PERBUF)
			continue;
		avr_register_io_write(avr, R(i), tca_write, p);
		avr_register_io_read(avr, R(i), tca_read, p);
	}
}
