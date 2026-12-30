/*
	avr_tca.h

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

#ifndef __AVR_TCA_H__
#define __AVR_TCA_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "sim_avr.h"

enum {
	TCA_IRQ_WO0 = 0,	// waveform outputs, also driven on the port pins
	TCA_IRQ_WO1,
	TCA_IRQ_WO2,
	TCA_IRQ_CLK,		// raised with the prescaler (1..1024, 0 = stopped)
						// when CTRLA changes, for the TCB CLKTCA clock
	TCA_IRQ_COUNT
};

#define AVR_IOCTL_TCA_GETIRQ(_name) AVR_IOCTL_DEF('t','c','a',(_name))

/*
 * Single (16 bit) mode, counting up: NORMAL, FRQ and SINGLESLOPE waveform
 * generation with the buffered PER/CMPn registers, the overflow and
 * compare interrupts, and the WO0..2 outputs on the pins selected by
 * PORTMUX.TCAROUTEA (pin n of the port, when CMPnEN is set).
 * Not simulated: split mode, dual slope, counting down, events.
 */
typedef struct avr_tca_t {
	avr_io_t		io;
	char			name;
	avr_io_addr_t	r_base;		// CTRLA
	avr_io_addr_t	r_portmux;	// PORTMUX.TCAROUTEA, 0: outputs on port A
	avr_int_vector_t ovf;
	avr_int_vector_t cmp[3];

	// runtime
	uint16_t		cnt;		// counter value at 'start'
	avr_cycle_count_t start;	// cycle 'cnt' was valid at
	uint32_t		div;		// cycles per count, 0 when stopped
	uint16_t		ev_cnt;		// count at the next scheduled event
	uint8_t			ev_wrap;	// .. which is the overflow
	uint8_t			wo;			// waveform output levels, bit n = WOn
	uint8_t			warned;
} avr_tca_t;

void avr_tca_init(avr_t * avr, avr_tca_t * p);

#ifdef __cplusplus
};
#endif

#endif /* __AVR_TCA_H__ */
