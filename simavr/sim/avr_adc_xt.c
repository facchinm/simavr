/*
	avr_adc_xt.c

	ADC of the AVR-0/1 series (megaAVR 0, tinyAVR 0/1), with the VREF
	reference selection.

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
#include "avr_adc_xt.h"
#include "sim_cycle_timers.h"

// register offsets from CTRLA
enum {
	ADC_CTRLA = 0, ADC_CTRLB = 1, ADC_CTRLC = 2, ADC_CTRLD = 3,
	ADC_CTRLE = 4, ADC_SAMPCTRL = 5, ADC_MUXPOS = 6, ADC_COMMAND = 8,
	ADC_EVCTRL = 9, ADC_INTCTRL = 10, ADC_INTFLAGS = 11, ADC_DBGCTRL = 12,
	ADC_TEMP = 13, ADC_RESL = 16, ADC_RESH = 17,
};
#define ADC_ENABLE		0x01
#define ADC_FREERUN		0x02
#define ADC_RESSEL		0x04	// 8 bit result
#define ADC_STCONV		0x01
#define ADC_RESRDY		0x01

#define MUX_TEMPSENSE	0x1e

#define R(_o) (p->r_base + (_o))

static void
adc_update_irq(avr_adc_xt_t * p)
{
	avr_t * avr = p->io.avr;
	if (avr->data[R(ADC_INTFLAGS)] & avr->data[R(ADC_INTCTRL)] & ADC_RESRDY)
		avr_raise_interrupt(avr, &p->resrdy);
	else
		avr_clear_sticky_interrupt(avr, &p->resrdy);
}

// reference voltage in mV
static uint32_t
adc_vref(avr_adc_xt_t * p)
{
	static const uint16_t intref[8] = { 550, 1100, 2500, 4340, 1500, 1100, 1100, 1100 };
	avr_t * avr = p->io.avr;

	switch ((avr->data[R(ADC_CTRLC)] >> 4) & 3) {
		case 0:
			return intref[p->r_vref ? (avr->data[p->r_vref] >> 4) & 7 : 0];
		case 1:
			return avr->vcc;
		default:
			return avr->aref;
	}
}

// cycles for one conversion: 13 ADC clocks plus the sampling time
static uint32_t
adc_conversion_cycles(avr_adc_xt_t * p)
{
	avr_t * avr = p->io.avr;
	uint32_t div = 2 << (avr->data[R(ADC_CTRLC)] & 7);
	uint32_t samples = 1 << (avr->data[R(ADC_CTRLB)] & 7);
	uint32_t sample_len = 2 + (avr->data[R(ADC_SAMPCTRL)] & 0x1f);
	if (samples > 64)
		samples = 64;
	return (13 + sample_len) * div * samples;
}

static avr_cycle_count_t
adc_done(avr_t * avr, avr_cycle_count_t when, void * param)
{
	avr_adc_xt_t * p = (avr_adc_xt_t *)param;
	uint8_t mux = avr->data[R(ADC_MUXPOS)] & 0x1f;
	uint32_t vin = 0;

	if (mux < 16)
		vin = p->value[ADC_IRQ_ADC0 + mux];
	else if (mux == MUX_TEMPSENSE)
		vin = p->value[ADC_IRQ_TEMP];
	// DACREF and GND read 0

	uint32_t vref = adc_vref(p);
	uint32_t top = avr->data[R(ADC_CTRLA)] & ADC_RESSEL ? 0xff : 0x3ff;
	uint32_t res = vref ? (vin * (top + 1)) / vref : top;
	if (res > top)
		res = top;
	res *= 1 << (avr->data[R(ADC_CTRLB)] & 7);	// accumulated samples
	if (res > 0xffff)
		res = 0xffff;

	AVR_LOG(avr, LOG_TRACE, "ADC: mux %02x vin %u mV vref %u mV -> %u\n",
			mux, vin, vref, res);
	avr->data[R(ADC_RESL)] = res;
	avr->data[R(ADC_RESH)] = res >> 8;
	avr->data[R(ADC_INTFLAGS)] |= ADC_RESRDY;
	adc_update_irq(p);

	if ((avr->data[R(ADC_CTRLA)] & (ADC_ENABLE | ADC_FREERUN)) ==
			(ADC_ENABLE | ADC_FREERUN))
		return when + adc_conversion_cycles(p);
	p->busy = 0;
	avr->data[R(ADC_COMMAND)] &= ~ADC_STCONV;
	return 0;
}

static void
adc_start(avr_adc_xt_t * p)
{
	avr_t * avr = p->io.avr;
	if (p->busy)
		return;
	p->busy = 1;
	avr->data[R(ADC_COMMAND)] |= ADC_STCONV;

	// let the parts update the input just in time
	uint8_t mux = avr->data[R(ADC_MUXPOS)] & 0x1f;
	union { avr_adc_mux_t mux; uint32_t v; } e = { .mux = {
		.kind = mux < 16 ? ADC_MUX_SINGLE :
				mux == MUX_TEMPSENSE ? ADC_MUX_TEMP : ADC_MUX_NONE,
		.src = mux < 16 ? mux : 0,
	} };
	avr_raise_irq(p->io.irq + ADC_IRQ_OUT_TRIGGER, e.v);

	avr_cycle_timer_register(avr, adc_conversion_cycles(p), adc_done, p);
}

static void
adc_write(avr_t * avr, avr_io_addr_t addr, uint8_t v, void * param)
{
	avr_adc_xt_t * p = (avr_adc_xt_t *)param;

	switch (addr - p->r_base) {
		case ADC_CTRLA:
			avr_core_watch_write(avr, addr, v);
			if (!(v & ADC_ENABLE)) {
				avr_cycle_timer_cancel(avr, adc_done, p);
				p->busy = 0;
				avr->data[R(ADC_COMMAND)] &= ~ADC_STCONV;
			} else if (v & ADC_FREERUN)
				adc_start(p);	// free running starts by itself
			break;
		case ADC_COMMAND:
			if ((v & ADC_STCONV) && (avr->data[R(ADC_CTRLA)] & ADC_ENABLE))
				adc_start(p);
			break;
		case ADC_INTFLAGS:
			avr->data[addr] &= ~v;	// write one to clear
			adc_update_irq(p);
			break;
		case ADC_INTCTRL:
			avr_core_watch_write(avr, addr, v);
			adc_update_irq(p);
			break;
		default:
			avr_core_watch_write(avr, addr, v);
	}
}

static uint8_t
adc_read_res(avr_t * avr, avr_io_addr_t addr, void * param)
{
	avr_adc_xt_t * p = (avr_adc_xt_t *)param;
	// reading the result clears RESRDY
	avr->data[R(ADC_INTFLAGS)] &= ~ADC_RESRDY;
	adc_update_irq(p);
	return avr->data[addr];
}

static void
adc_irq_input(struct avr_irq_t * irq, uint32_t value, void * param)
{
	avr_adc_xt_t * p = (avr_adc_xt_t *)param;
	if (irq->irq < ADC_IRQ_IN_TRIGGER)
		p->value[irq->irq] = value;
	else if (irq->irq == ADC_IRQ_IN_TRIGGER && value &&
			(p->io.avr->data[R(ADC_CTRLA)] & ADC_ENABLE))
		adc_start(p);
}

static void
adc_reset(avr_io_t * io)
{
	avr_adc_xt_t * p = (avr_adc_xt_t *)io;
	avr_cycle_timer_cancel(p->io.avr, adc_done, p);
	p->busy = 0;
	for (int i = 0; i <= ADC_IRQ_IN_TRIGGER; i++)
		avr_irq_register_notify(p->io.irq + i, adc_irq_input, p);
}

static const char * irq_names[ADC_IRQ_COUNT] = {
	[ADC_IRQ_ADC0] = "16<adc0",
	[ADC_IRQ_ADC1] = "16<adc1",
	[ADC_IRQ_ADC2] = "16<adc2",
	[ADC_IRQ_ADC3] = "16<adc3",
	[ADC_IRQ_ADC4] = "16<adc4",
	[ADC_IRQ_ADC5] = "16<adc5",
	[ADC_IRQ_ADC6] = "16<adc6",
	[ADC_IRQ_ADC7] = "16<adc7",
	[ADC_IRQ_ADC8] = "16<adc8",
	[ADC_IRQ_ADC9] = "16<adc9",
	[ADC_IRQ_ADC10] = "16<adc10",
	[ADC_IRQ_ADC11] = "16<adc11",
	[ADC_IRQ_ADC12] = "16<adc12",
	[ADC_IRQ_ADC13] = "16<adc13",
	[ADC_IRQ_ADC14] = "16<adc14",
	[ADC_IRQ_ADC15] = "16<adc15",
	[ADC_IRQ_TEMP] = "16<temp",
	[ADC_IRQ_IN_TRIGGER] = "<trigger_in",
	[ADC_IRQ_OUT_TRIGGER] = ">trigger_out",
};

static avr_io_t _io = {
	.kind = "adc",
	.reset = adc_reset,
	.irq_names = irq_names,
};

void
avr_adc_xt_init(avr_t * avr, avr_adc_xt_t * p)
{
	p->io = _io;
	avr_register_io(avr, &p->io);
	avr_register_vector(avr, &p->resrdy);
	avr_io_setirqs(&p->io, AVR_IOCTL_ADC_GETIRQ, ADC_IRQ_COUNT, NULL);

	static const uint8_t regs[] = { ADC_CTRLA, ADC_COMMAND, ADC_INTCTRL, ADC_INTFLAGS };
	for (int i = 0; i < sizeof(regs); i++)
		avr_register_io_write(avr, R(regs[i]), adc_write, p);
	avr_register_io_read(avr, R(ADC_RESL), adc_read_res, p);
	avr_register_io_read(avr, R(ADC_RESH), adc_read_res, p);
}
