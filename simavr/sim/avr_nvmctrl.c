/*
	avr_nvmctrl.c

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

#include <stdio.h>
#include <string.h>
#include "avr_nvmctrl.h"

enum {
	NVM_CTRLA = 0, NVM_CTRLB = 1, NVM_STATUS = 2, NVM_INTCTRL = 3,
	NVM_INTFLAGS = 4, NVM_DATAL = 6, NVM_DATAH = 7, NVM_ADDRL = 8, NVM_ADDRH = 9,
};
enum {
	CMD_NONE = 0, CMD_WP, CMD_ER, CMD_ERWP, CMD_PBC, CMD_CHER, CMD_EEER, CMD_WFU,
};
#define NVM_EEREADY		0x01

#define R(_o) (p->r_base + (_o))

// data[] index of EEPROM byte 'o'
static inline uint8_t *
ee_mem(avr_nvmctrl_t * p, uint16_t o)
{
	return p->io.avr->data + p->io.avr->data_offset + p->eeprom_start + o;
}

static void
nvm_sync(avr_nvmctrl_t * p)
{
	memcpy(ee_mem(p, 0), p->ee, p->eeprom_size);
}

static void
nvm_update_irq(avr_nvmctrl_t * p)
{
	avr_t * avr = p->io.avr;
	if (avr->data[R(NVM_INTFLAGS)] & avr->data[R(NVM_INTCTRL)] & NVM_EEREADY)
		avr_raise_interrupt(avr, &p->eeready);
	else
		avr_clear_sticky_interrupt(avr, &p->eeready);
}

static void
nvm_buffer_clear(avr_nvmctrl_t * p)
{
	memset(p->buf, 0xff, sizeof(p->buf));
	memset(p->loaded, 0, sizeof(p->loaded));
}

static void
nvm_command(avr_nvmctrl_t * p, uint8_t cmd)
{
	avr_t * avr = p->io.avr;

	switch (cmd) {
		case CMD_NONE:
			return;
		case CMD_WP:
		case CMD_ER:
		case CMD_ERWP:
			// the EEPROM only erases/writes the bytes that were loaded
			for (int i = 0; i < p->page_size; i++) {
				if (!p->loaded[i])
					continue;
				uint8_t * e = p->ee + p->page + i;
				if (cmd == CMD_ER)
					*e = 0xff;
				else if (cmd == CMD_ERWP)
					*e = p->buf[i];
				else
					*e &= p->buf[i];
			}
			AVR_LOG(avr, LOG_TRACE, "NVMCTRL: command %d on EEPROM page 0x%03x\n",
					cmd, p->page);
			break;
		case CMD_PBC:
			break;
		case CMD_EEER:
			memset(p->ee, 0xff, p->eeprom_size);
			break;
		case CMD_CHER:
		default:
			if (!p->warned) {
				AVR_LOG(avr, LOG_WARNING, "NVMCTRL: command %d (or a flash page "
						"buffer write) is not simulated\n", cmd);
				p->warned = 1;
			}
			if (cmd == CMD_CHER)
				memset(p->ee, 0xff, p->eeprom_size);
			break;
	}
	nvm_buffer_clear(p);
	nvm_sync(p);
	avr->data[R(NVM_INTFLAGS)] |= NVM_EEREADY;
	nvm_update_irq(p);
}

static void
nvm_write(avr_t * avr, avr_io_addr_t addr, uint8_t v, void * param)
{
	avr_nvmctrl_t * p = (avr_nvmctrl_t *)param;

	switch (addr - p->r_base) {
		case NVM_CTRLA:
			avr->data[addr] = v & 0x7;	// reads back the last command
			nvm_command(p, v & 0x7);
			break;
		case NVM_INTCTRL:
			avr->data[addr] = v & NVM_EEREADY;
			nvm_update_irq(p);
			break;
		case NVM_INTFLAGS:
			avr->data[addr] &= ~v;
			nvm_update_irq(p);
			break;
		case NVM_STATUS:
			avr->data[addr] &= ~(v & 0x04);	// WRERROR
			break;
		default:
			avr_core_watch_write(avr, addr, v);
			break;
	}
}

// a store to the mapped EEPROM loads the page buffer
static void
nvm_ee_write(avr_t * avr, avr_io_addr_t addr, uint8_t v, void * param)
{
	avr_nvmctrl_t * p = (avr_nvmctrl_t *)param;
	uint16_t o = addr - (avr->data_offset + p->eeprom_start);
	uint16_t a = p->eeprom_start + o;

	p->page = o & ~(p->page_size - 1);
	p->buf[o & (p->page_size - 1)] &= v;	// loading a byte twice ANDs them
	p->loaded[o & (p->page_size - 1)] = 1;
	avr->data[R(NVM_ADDRL)] = a;
	avr->data[R(NVM_ADDRH)] = a >> 8;
}

static int
nvm_ioctl(struct avr_io_t * io, uint32_t ctl, void * io_param)
{
	avr_nvmctrl_t * p = (avr_nvmctrl_t *)io;
	avr_eeprom_desc_t * desc = (avr_eeprom_desc_t *)io_param;

	switch (ctl) {
		case AVR_IOCTL_EEPROM_SET:
			if (!desc || !desc->size || !desc->ee ||
					desc->offset + desc->size > p->eeprom_size)
				return -2;
			memcpy(p->ee + desc->offset, desc->ee, desc->size);
			nvm_sync(p);
			return 0;
		case AVR_IOCTL_EEPROM_GET:
			if (!desc || desc->offset + desc->size > p->eeprom_size)
				return -2;
			if (desc->ee)
				memcpy(desc->ee, p->ee + desc->offset, desc->size);
			else
				desc->ee = p->ee;
			return 0;
	}
	return -1;
}

static void
nvm_reset(avr_io_t * io)
{
	avr_nvmctrl_t * p = (avr_nvmctrl_t *)io;
	nvm_buffer_clear(p);
	nvm_sync(p);	// the core cleared the I/O space
	// EEREADY is set as long as the EEPROM is not busy
	p->io.avr->data[R(NVM_INTFLAGS)] = NVM_EEREADY;
	p->warned = 0;
}

static avr_io_t _io = {
	.kind = "nvmctrl",
	.reset = nvm_reset,
	.ioctl = nvm_ioctl,
};

void
avr_nvmctrl_init(avr_t * avr, avr_nvmctrl_t * p)
{
	p->io = _io;
	if (p->eeprom_size > NVMCTRL_EE_MAX)
		p->eeprom_size = NVMCTRL_EE_MAX;
	if (!p->page_size || p->page_size > sizeof(p->buf))
		p->page_size = sizeof(p->buf);
	memset(p->ee, 0xff, sizeof(p->ee));
	avr_register_io(avr, &p->io);
	avr_register_vector(avr, &p->eeready);

	static const uint8_t regs[] = { NVM_CTRLA, NVM_CTRLB, NVM_STATUS,
		NVM_INTCTRL, NVM_INTFLAGS, NVM_DATAL, NVM_DATAH, NVM_ADDRL, NVM_ADDRH };
	for (int i = 0; i < sizeof(regs); i++)
		avr_register_io_write(avr, R(regs[i]), nvm_write, p);
	for (int i = 0; i < p->eeprom_size; i++)
		avr_register_io_write(avr, avr->data_offset + p->eeprom_start + i,
				nvm_ee_write, p);
}
