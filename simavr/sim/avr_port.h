/*
	avr_port.h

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

#ifndef __AVR_PORT_H__
#define __AVR_PORT_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "avr_ioport.h"

/*
 * The VPORT registers (DIR, OUT, IN) behave like the classic DDR, PORT and
 * PIN, so they are run by a regular avr_ioport_t: its IRQs, ioctls and name
 * are the ones of the classic ports. This adds the PORTx aliases, the
 * PINnCTRL pull-ups and the pin interrupts.
 */
typedef struct avr_port_t {
	avr_ioport_t	vport;		// .name, .r_ddr, .r_port, .r_pin = VPORTx DIR, OUT, IN
	avr_io_addr_t	r_vflags;	// VPORTx.INTFLAGS
	avr_io_addr_t	r_base;		// PORTx.DIR
	avr_int_vector_t pint;		// PORTx_PORT_vect
} avr_port_t;

void avr_port_init(avr_t * avr, avr_port_t * p);

/*
 * For the peripherals that take over a pin (timer waveform outputs):
 * set the output level of pin 'pin' of port 'port' ('A'...). Like the
 * timers of the classic AVRs, the level goes to the OUT register.
 */
void avr_port_drive_pin(avr_t * avr, char port, uint8_t pin, uint8_t level);

#ifdef __cplusplus
};
#endif

#endif /* __AVR_PORT_H__ */
