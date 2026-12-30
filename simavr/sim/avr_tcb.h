/*
	avr_tcb.h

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

#ifndef __AVR_TCB_H__
#define __AVR_TCB_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "sim_avr.h"

/*
 * Only the periodic interrupt and 8 bit PWM modes count; the other modes
 * keep their registers but do not run. CLKSEL CLKTCA follows the prescaler
 * of TCA0 (r_tca_ctrla). In 8 bit PWM mode with CCMPEN set the waveform
 * goes to the WO pin, or to the alternate pin when 'portmux_bit' is set
 * in r_portmux (PORTMUX.TCBROUTEA).
 */
typedef struct avr_tcb_t {
	avr_io_t		io;
	char			name;
	avr_io_addr_t	r_base;		// CTRLA
	avr_io_addr_t	r_tca_ctrla;	// TCA0.CTRLA, for CLKSEL CLKTCA
	avr_int_vector_t capt;
	char			wo_port, wo_alt_port;	// 'A'..., 0 for none
	uint8_t			wo_pin, wo_alt_pin;
	avr_io_addr_t	r_portmux;
	uint8_t			portmux_bit;

	// runtime
	uint16_t		cnt;		// counter value at 'start'
	avr_cycle_count_t start;	// cycle 'cnt' was valid at
	uint32_t		div;		// cycles per count, 0 when stopped
	uint8_t			temp;
	uint8_t			wo;			// waveform output level
} avr_tcb_t;

enum {
	TCB_IRQ_WO = 0,		// waveform output
	TCB_IRQ_COUNT
};
#define AVR_IOCTL_TCB_GETIRQ(_name) AVR_IOCTL_DEF('t','c','b',(_name))

void avr_tcb_init(avr_t * avr, avr_tcb_t * p);

#ifdef __cplusplus
};
#endif

#endif /* __AVR_TCB_H__ */
