/*
	avr_nvmctrl.h

	NVMCTRL of the AVR-0/1 series (megaAVR 0, tinyAVR 0/1): the EEPROM part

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

#ifndef __AVR_NVMCTRL_H__
#define __AVR_NVMCTRL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "sim_avr.h"
#include "avr_eeprom.h"	// AVR_IOCTL_EEPROM_GET/SET

/*
 * The EEPROM is mapped in the data space. Stores to it fill the page
 * buffer, a command in CTRLA (after the CCP key, not checked here) commits
 * the loaded bytes; reads return the EEPROM content. Commands complete
 * immediately, STATUS.EEBUSY is never set.
 * Flash self-programming is not simulated.
 */
#define NVMCTRL_EE_MAX	1024

typedef struct avr_nvmctrl_t {
	avr_io_t		io;
	avr_io_addr_t	r_base;		// NVMCTRL.CTRLA
	uint16_t		eeprom_start;	// data space address of the mapped EEPROM
	uint16_t		eeprom_size;
	uint16_t		page_size;
	avr_int_vector_t eeready;

	uint8_t			ee[NVMCTRL_EE_MAX];		// EEPROM content, kept over resets
	uint8_t			buf[64];	// page buffer...
	uint8_t			loaded[64];	// .. and its loaded bytes
	uint16_t		page;		// EEPROM offset of the page last loaded
	uint8_t			warned;
} avr_nvmctrl_t;

void avr_nvmctrl_init(avr_t * avr, avr_nvmctrl_t * p);

#ifdef __cplusplus
};
#endif

#endif /* __AVR_NVMCTRL_H__ */
