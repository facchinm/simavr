/*
	avr_spi_xt.h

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

#ifndef __AVR_SPI_XT_H__
#define __AVR_SPI_XT_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "sim_avr.h"
#include "avr_spi.h"	// IRQ numbers and AVR_IOCTL_SPI_GETIRQ are shared

/*
 * Same IRQs as the classic SPI: SPI_IRQ_OUTPUT sends the byte written to
 * DATA when its transfer completes (master) or when a byte comes in
 * (slave), SPI_IRQ_INPUT receives the byte clocked in.
 * Normal (unbuffered) mode only: IF and WRCOL, the IE interrupt.
 */
typedef struct avr_spi_xt_t {
	avr_io_t		io;
	char			name;
	avr_io_addr_t	r_base;		// SPIn.CTRLA
	avr_int_vector_t spi;

	uint8_t			busy;
	uint8_t			tx;			// byte being sent
	uint8_t			rx;			// last byte received
	uint8_t			warned;
} avr_spi_xt_t;

void avr_spi_xt_init(avr_t * avr, avr_spi_xt_t * p);

#ifdef __cplusplus
};
#endif

#endif /* __AVR_SPI_XT_H__ */
