/*
	sim_mega4809.c

	ATmega4809 (megaAVR 0-series, AVRxt core), as used on the Arduino Nano Every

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
#include "sim_avr.h"
#include "sim_interrupts.h"
#include "sim_core_declare.h"
#include "avr_uart.h"
#include "avr_tcb.h"
#include "avr_port.h"
#include "avr_tca.h"
#include "avr_adc_xt.h"
#include "avr_spi_xt.h"
#include "avr_twi_xt.h"
#include "avr_nvmctrl.h"

/*
 * On the AVRxt the register file is not in the data space: data address 0
 * is VPORTA.DIR. simavr keeps the registers in data[0..31], so data
 * addresses are moved up by 32 (avr_t.data_offset), and the addresses of
 * the header are made internal the same way.
 */
#undef _SFR_MEM8
#define _SFR_MEM8(v)	((v) + 32)
#define _SFR_MEM16(v)	((v) + 32)
#define _SFR_MEM32(v)	((v) + 32)

#define _AVR_IO_H_
#define __ASSEMBLER__
#include "avr/iom4809.h"

#define SIM_MMCU		"atmega4809"

struct mcu_t {
	avr_t core;
	avr_port_t		porta, portb, portc, portd, porte, portf;
	avr_uart_t		uart0, uart1, uart2, uart3;
	avr_tca_t		tca0;
	avr_tcb_t		tcb0, tcb1, tcb2, tcb3;
	avr_adc_xt_t	adc0;
	avr_spi_xt_t	spi0;
	avr_twi_xt_t	twi0;
	avr_nvmctrl_t	nvmctrl;
};

#define PORT_DECLARE(_l, _n) \
	.port ## _l = { \
		.vport = { \
			.name = (#_n)[0], \
			.r_ddr = VPORT ## _n ## _DIR, \
			.r_port = VPORT ## _n ## _OUT, \
			.r_pin = VPORT ## _n ## _IN, \
		}, \
		.r_vflags = VPORT ## _n ## _INTFLAGS, \
		.r_base = PORT ## _n ## _DIR, \
		.pint = { \
			.enable = AVR_IO_REGBITS(PORT ## _n ## _INTFLAGS, 0, 0xff), \
			.vector = PORT ## _n ## _PORT_vect, \
			.raise_sticky = 1, \
		}, \
	}

#define UART_DECLARE(_n) \
	.uart ## _n = { \
		.name = '0' + _n, \
		.r_udr = USART ## _n ## _RXDATAL, \
		.r_udr_tx = USART ## _n ## _TXDATAL, \
		.r_ucsra = USART ## _n ## _STATUS, \
		.r_ucsrb = USART ## _n ## _CTRLB, \
		.r_ucsrc = USART ## _n ## _CTRLC, \
		.rxen = AVR_IO_REGBIT(USART ## _n ## _CTRLB, USART_RXEN_bp), \
		.txen = AVR_IO_REGBIT(USART ## _n ## _CTRLB, USART_TXEN_bp), \
		.u2x = AVR_IO_REGBIT(USART ## _n ## _CTRLB, USART_RXMODE_gp), \
		.usbs = AVR_IO_REGBIT(USART ## _n ## _CTRLC, USART_SBMODE_bp), \
		.ucsz = AVR_IO_REGBITS(USART ## _n ## _CTRLC, USART_CHSIZE_gp, 0x3), \
		.ucsz2 = AVR_IO_REGBIT(USART ## _n ## _CTRLC, USART_CHSIZE_gp + 2), \
		.ubrrl = AVR_IO_REGBITS(USART ## _n ## _BAUDL, 0, 0xff), \
		.ubrrh = AVR_IO_REGBITS(USART ## _n ## _BAUDH, 0, 0xff), \
		.baud_frac = 1, \
		.rxc = { \
			.enable = AVR_IO_REGBIT(USART ## _n ## _CTRLA, USART_RXCIE_bp), \
			.raised = AVR_IO_REGBIT(USART ## _n ## _STATUS, USART_RXCIF_bp), \
			.vector = USART ## _n ## _RXC_vect, \
			.raise_sticky = 1, \
		}, \
		.txc = { \
			.enable = AVR_IO_REGBIT(USART ## _n ## _CTRLA, USART_TXCIE_bp), \
			.raised = AVR_IO_REGBIT(USART ## _n ## _STATUS, USART_TXCIF_bp), \
			.vector = USART ## _n ## _TXC_vect, \
			.raise_sticky = 1, \
		}, \
		.udrc = { \
			.enable = AVR_IO_REGBIT(USART ## _n ## _CTRLA, USART_DREIE_bp), \
			.raised = AVR_IO_REGBIT(USART ## _n ## _STATUS, USART_DREIF_bp), \
			.vector = USART ## _n ## _DRE_vect, \
			.raise_sticky = 1, \
		}, \
	}

#define TCB_DECLARE(_n, _port, _pin, _altport, _altpin) \
	.tcb ## _n = { \
		.name = '0' + _n, \
		.r_base = TCB ## _n ## _CTRLA, \
		.r_tca_ctrla = TCA0_SINGLE_CTRLA, \
		.wo_port = _port, .wo_pin = _pin, \
		.wo_alt_port = _altport, .wo_alt_pin = _altpin, \
		.r_portmux = PORTMUX_TCBROUTEA, \
		.portmux_bit = _n, \
		.capt = { \
			.enable = AVR_IO_REGBIT(TCB ## _n ## _INTCTRL, TCB_CAPT_bp), \
			.raised = AVR_IO_REGBIT(TCB ## _n ## _INTFLAGS, TCB_CAPT_bp), \
			.vector = TCB ## _n ## _INT_vect, \
			.raise_sticky = 1, \
		}, \
	}

#define TCA_CMP_DECLARE(_n) \
		{ \
			.enable = AVR_IO_REGBIT(TCA0_SINGLE_INTCTRL, TCA_SINGLE_CMP ## _n ## _bp), \
			.vector = TCA0_CMP ## _n ## _vect, \
			.raise_sticky = 1, \
		}

static void m4809_init(struct avr_t * avr);
static void m4809_reset(struct avr_t * avr);

static const struct mcu_t mcu_mega4809 = {
	.core = {
		.mmcu = SIM_MMCU,
		.ioend = 0x14ff,			// last peripheral address (EEPROM)
		.ramend = RAMEND,
		.flashend = FLASHEND,
		.e2end = EEPROM_SIZE - 1,
		.vector_size = 4,
		.signature = { SIGNATURE_0, SIGNATURE_1, SIGNATURE_2 },
		.lockbits = 0xc5,
		.data_offset = 32,
		.mapped_flash = MAPPED_PROGMEM_START,
		.isa_xt = 1,
		.init = m4809_init,
		.reset = m4809_reset,
		.frequency = 16000000 / 6,	// 16/20MHz oscillator, prescaler 6 at reset
	},
	PORT_DECLARE(a, A),
	PORT_DECLARE(b, B),
	PORT_DECLARE(c, C),
	PORT_DECLARE(d, D),
	PORT_DECLARE(e, E),
	PORT_DECLARE(f, F),
	.tca0 = {
		.name = '0',
		.r_base = TCA0_SINGLE_CTRLA,
		.r_portmux = PORTMUX_TCAROUTEA,
		.ovf = {
			.enable = AVR_IO_REGBIT(TCA0_SINGLE_INTCTRL, TCA_SINGLE_OVF_bp),
			.vector = TCA0_OVF_vect,
			.raise_sticky = 1,
		},
		.cmp = { TCA_CMP_DECLARE(0), TCA_CMP_DECLARE(1), TCA_CMP_DECLARE(2) },
	},
	.adc0 = {
		.r_base = ADC0_CTRLA,
		.r_vref = VREF_CTRLA,
		.resrdy = {
			.enable = AVR_IO_REGBIT(ADC0_INTCTRL, ADC_RESRDY_bp),
			.vector = ADC0_RESRDY_vect,
			.raise_sticky = 1,
		},
	},
	.spi0 = {
		.name = 0,		// AVR_IOCTL_SPI_GETIRQ(0), like the classic parts
		.r_base = SPI0_CTRLA,
		.spi = {
			.enable = AVR_IO_REGBIT(SPI0_INTCTRL, SPI_IE_bp),
			.raised = AVR_IO_REGBIT(SPI0_INTFLAGS, SPI_IF_bp),
			.vector = SPI0_INT_vect,
			.raise_sticky = 1,
		},
	},
	.nvmctrl = {
		.r_base = NVMCTRL_CTRLA,
		.eeprom_start = EEPROM_START,
		.eeprom_size = EEPROM_SIZE,
		.page_size = EEPROM_PAGE_SIZE,
		.eeready = {
			.enable = AVR_IO_REGBIT(NVMCTRL_INTCTRL, NVMCTRL_EEREADY_bp),
			.vector = NVMCTRL_EE_vect,
			.raise_sticky = 1,
		},
	},
	.twi0 = {
		.name = 0,		// AVR_IOCTL_TWI_GETIRQ(0), like the classic parts
		.r_base = TWI0_CTRLA,
		.twim = {
			.enable = AVR_IO_REGBITS(TWI0_MCTRLA, TWI_WIEN_bp, 0x3),	// WIEN, RIEN
			.vector = TWI0_TWIM_vect,
			.raise_sticky = 1,
		},
	},
	UART_DECLARE(0),
	UART_DECLARE(1),
	UART_DECLARE(2),
	UART_DECLARE(3),
	TCB_DECLARE(0, 'A', 2, 'F', 4),
	TCB_DECLARE(1, 'A', 3, 'F', 5),
	TCB_DECLARE(2, 'C', 0, 'B', 4),
	TCB_DECLARE(3, 'B', 5, 'C', 1),
};

/*
 * CPUINT: the level 0/1 execution flags and the level 1 vector are kept in
 * the interrupt table, sim_interrupts.c applies them (isa_xt). Round robin
 * and the compact vector table are not simulated.
 */
static uint8_t
cpuint_read(struct avr_t * avr, avr_io_addr_t addr, void * param)
{
	return avr->data[addr] = avr->interrupts.xt_status;
}

static void
cpuint_write(struct avr_t * avr, avr_io_addr_t addr, uint8_t v, void * param)
{
	switch (addr) {
		case CPUINT_LVL1VEC:
			avr->interrupts.xt_lvl1vec = v;
			// a blocked pending vector may be allowed now
			if (avr->sreg[S_I] && avr->interrupt_state == 0 &&
					avr_has_pending_interrupts(avr))
				avr->interrupt_state = 1;
			break;
		case CPUINT_CTRLA:
			if (v & (CPUINT_CVT_bm | CPUINT_LVL0RR_bm | CPUINT_IVSEL_bm))
				AVR_LOG(avr, LOG_WARNING, "CPUINT: CTRLA %02x is not simulated\n", v);
			break;
		case CPUINT_STATUS:
			return;	// NMIEX/LVLnEX are cleared by RETI only
	}
	avr->data[addr] = v;
}

static void
m4809_init(struct avr_t * avr)
{
	struct mcu_t * mcu = (struct mcu_t*)avr;

	avr_register_io_read(avr, CPUINT_STATUS, cpuint_read, NULL);
	avr_register_io_write(avr, CPUINT_STATUS, cpuint_write, NULL);
	avr_register_io_write(avr, CPUINT_LVL1VEC, cpuint_write, NULL);
	avr_register_io_write(avr, CPUINT_CTRLA, cpuint_write, NULL);

	avr_port_init(avr, &mcu->porta);
	avr_port_init(avr, &mcu->portb);
	avr_port_init(avr, &mcu->portc);
	avr_port_init(avr, &mcu->portd);
	avr_port_init(avr, &mcu->porte);
	avr_port_init(avr, &mcu->portf);
	avr_uart_init(avr, &mcu->uart0);
	avr_uart_init(avr, &mcu->uart1);
	avr_uart_init(avr, &mcu->uart2);
	avr_uart_init(avr, &mcu->uart3);
	avr_tca_init(avr, &mcu->tca0);	// before the TCBs, they use its clock
	avr_tcb_init(avr, &mcu->tcb0);
	avr_tcb_init(avr, &mcu->tcb1);
	avr_tcb_init(avr, &mcu->tcb2);
	avr_tcb_init(avr, &mcu->tcb3);
	avr_adc_xt_init(avr, &mcu->adc0);
	avr_spi_xt_init(avr, &mcu->spi0);
	avr_twi_xt_init(avr, &mcu->twi0);
	avr_nvmctrl_init(avr, &mcu->nvmctrl);
}

static void
m4809_reset(struct avr_t * avr)
{
	// SIGROW, read by the firmware for oscillator calibration
	avr->data[SIGROW_DEVICEID0] = SIGNATURE_0;
	avr->data[SIGROW_DEVICEID1] = SIGNATURE_1;
	avr->data[SIGROW_DEVICEID2] = SIGNATURE_2;
}

static avr_t * make()
{
	return avr_core_allocate(&mcu_mega4809.core, sizeof(struct mcu_t));
}

avr_kind_t mega4809 = {
	.names = { "atmega4809" },
	.make = make
};
