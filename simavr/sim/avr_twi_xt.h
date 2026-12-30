/*
	avr_twi_xt.h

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

#ifndef __AVR_TWI_XT_H__
#define __AVR_TWI_XT_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "sim_avr.h"
#include "avr_twi.h"	// IRQs, messages and AVR_IOCTL_TWI_GETIRQ are shared

/*
 * Master mode, with the message protocol of the classic TWI, so the same
 * parts (i2c_eeprom...) can be attached to TWI_IRQ_OUTPUT/TWI_IRQ_INPUT:
 *   START  addr       -> the slave answers ACK (data bit 0 = 1)
 *   WRITE  addr data  -> the slave answers ACK
 *   READ   addr       -> the slave answers READ with the data
 *   STOP
 * An address or byte that nobody acknowledges gives RXACK (NACK).
 * The acknowledge the master sends for a received byte is chosen later in
 * the hardware (MCTRLB ACKACT); here READ always carries ACK.
 * Not simulated: slave mode, arbitration, bus errors, timeouts.
 */
typedef struct avr_twi_xt_t {
	avr_io_t		io;
	char			name;
	avr_io_addr_t	r_base;		// TWIn.CTRLA
	avr_int_vector_t twim;		// master: RIF/WIF

	uint8_t			addr;		// address + R/W of the transaction
	uint8_t			owner;		// we own the bus
	uint8_t			ack;		// ACK received from the slave
	uint8_t			rx;			// byte received from the slave
	uint8_t			next;		// flag(s) to set at the end of the transfer
	uint8_t			warned;
} avr_twi_xt_t;

void avr_twi_xt_init(avr_t * avr, avr_twi_xt_t * p);

#ifdef __cplusplus
};
#endif

#endif /* __AVR_TWI_XT_H__ */
