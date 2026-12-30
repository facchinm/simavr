/*
	avr_adc_xt.h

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

#ifndef __AVR_ADC_XT_H__
#define __AVR_ADC_XT_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "sim_avr.h"
#include "avr_adc.h"	// IRQ numbers and AVR_IOCTL_ADC_GETIRQ are shared

/*
 * The input IRQs are the same as the classic ADC: ADC_IRQ_ADC0 + n is the
 * voltage on AINn in millivolts, ADC_IRQ_TEMP the temperature sensor.
 * ADC_IRQ_OUT_TRIGGER sends an avr_adc_mux_t when a conversion starts.
 *
 * Single ended conversions, 8/10 bit, accumulation (SAMPNUM), free running.
 * Not simulated: window comparator, event start, DACREF.
 */
typedef struct avr_adc_xt_t {
	avr_io_t		io;
	avr_io_addr_t	r_base;		// ADCn.CTRLA
	avr_io_addr_t	r_vref;		// VREF.CTRLA (ADC0REFSEL in bits 6:4)
	avr_int_vector_t resrdy;

	uint32_t		value[ADC_IRQ_COUNT];	// input voltages, mV
	uint8_t			busy;
	uint8_t			temp;	// RESL/RESH
} avr_adc_xt_t;

void avr_adc_xt_init(avr_t * avr, avr_adc_xt_t * p);

#ifdef __cplusplus
};
#endif

#endif /* __AVR_ADC_XT_H__ */
