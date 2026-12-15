/*
 * RP6 Base bootloader - open replacement for the AREXX bootloader
 * Copyright (c) 2026 Philipp Breitsprecher
 * SPDX-License-Identifier: MIT
 *
 * Target: ATmega32 at 8 MHz on the RP6 Robot Base, boot section of
 * 1024 words at byte address 0x7800 (BOOTSZ = 01, BOOTRST programmed).
 *
 * Speaks the serial protocol of the original RobotLoader, so the RP6 Web
 * Loader and the AREXX RobotLoader can both upload programs:
 *
 *   Reset           -> "[RP6BOOT]\n", after one second idle "[READY]\n"
 *   'H'             -> 9 byte ID: "RP6B", board id, fw major, fw minor,
 *                      board revision, spare
 *   0x95            -> battery ADC value, 2 bytes little endian
 *   '5'             -> 'F', switch to 500 kBaud, wait for AA .. 99, 'V'
 *   'I'             -> 'g', then the host sends 'K' to start programming
 *   programming     -> '[' requests a frame:
 *                      AA 80 addrHigh addrMid <256 bytes> crcLo crcHi AA
 *                      answer 'B' (CRC ok) or 'M' (CRC error), then
 *                      ']' (written and verified), 0xD8 (verify error)
 *                      or 'c' (address out of range); a 0x00 instead of
 *                      a frame ends programming
 *   's'             -> start the application at address 0
 *   Start button    -> start the application at address 0
 *
 * CRC: CRC-16 CCITT (avr-libc _crc_ccitt_update), start value 0xFFFF,
 * calculated over AA, command, both address bytes and the data.
 *
 * Interrupts are not used, everything is polled.
 */

#include <stdint.h>
#include <avr/io.h>
#include <avr/boot.h>
#include <avr/pgmspace.h>
#include <avr/wdt.h>
#include <util/crc16.h>
#include <util/delay.h>

#ifndef F_CPU
#error "F_CPU must be defined"
#endif

#define BOOT_START      0x7800u
#define FRAME_SIZE      256u
#define BOARD_ID        1
#define FW_MAJOR        2
#define FW_MINOR        0
#define BOARD_REV       5

#define UBRR_LOW        ((F_CPU / (16UL * 38400UL)) - 1)
#define UBRR_HIGH       ((F_CPU / (16UL * 500000UL)) - 1)

#define ADC_BAT         7
#define START_BUTTON    (1 << PINB5)
#define LED_SL1         (1 << PC4)

/* About 1 ms per tick of the receive timeout. */
#define TICKS_PER_MS    (F_CPU / 1000UL / 16UL)

static uint8_t frame[FRAME_SIZE];
static uint8_t highSpeed;
static uint8_t txUsed;

/* Keep the jump target out of the reach of the compiler's main(). */
typedef void (*appEntry)(void) __attribute__((noreturn));

static void uartSetBaud(uint16_t ubrr)
{
	/* Let the last byte leave the shift register first. TXC is only set
	   once something was sent, so do not wait for it after reset. */
	if (txUsed) {
		while (!(UCSRA & (1 << UDRE)));
		while (!(UCSRA & (1 << TXC)));
	}
	UBRRH = (uint8_t)(ubrr >> 8);
	UBRRL = (uint8_t)ubrr;
	UCSRC = (1 << URSEL) | (1 << UCSZ1) | (1 << UCSZ0);
	UCSRB = (1 << RXEN) | (1 << TXEN);
	/* Drop anything received at the old speed. */
	while (UCSRA & (1 << RXC)) (void)UDR;
}

static void uartPut(uint8_t data)
{
	while (!(UCSRA & (1 << UDRE)));
	UCSRA |= (1 << TXC);  /* write one to clear, other bits stay */
	UDR = data;
	txUsed = 1;
}

static void uartPutString(const char *text)
{
	char c;
	while ((c = pgm_read_byte(text++)) != 0) uartPut((uint8_t)c);
}

/* Returns the received byte, or -1 after roughly timeoutMs. */
static int16_t uartGet(uint16_t timeoutMs)
{
	uint32_t ticks = (uint32_t)timeoutMs * TICKS_PER_MS;
	while (!(UCSRA & (1 << RXC))) {
		if (ticks-- == 0) return -1;
	}
	return UDR;
}

static uint16_t readBatteryAdc(void)
{
	/* AVCC reference, channel UBAT, prescaler 64 (125 kHz at 8 MHz). */
	ADMUX = (1 << REFS0) | ADC_BAT;
	ADCSRA = (1 << ADEN) | (1 << ADSC) | (1 << ADPS2) | (1 << ADPS1);
	while (ADCSRA & (1 << ADSC));
	/* The first conversion after enabling the ADC is discarded. */
	ADCSRA |= (1 << ADSC);
	while (ADCSRA & (1 << ADSC));
	uint16_t value = ADC;
	ADCSRA = 0;
	ADMUX = 0;
	return value;
}

static void startApplication(void) __attribute__((noreturn));
static void startApplication(void)
{
	/* The UART stays enabled at 38400 baud, the RP6 library sets it up
	   again anyway. Only wait until the last byte has left. */
	uartSetBaud(UBRR_LOW);
	ADCSRA = 0;
	PORTC &= ~LED_SL1;
	DDRC = 0;
	PORTC = 0;
	boot_rww_enable_safe();
	((appEntry)0x0000)();
}

/* Program 256 bytes from frame[] at addr (two 128 byte pages) and verify. */
static uint8_t writeFrame(uint16_t addr)
{
	for (uint16_t page = 0; page < FRAME_SIZE; page += SPM_PAGESIZE) {
		uint16_t base = addr + page;
		boot_page_erase_safe(base);
		boot_spm_busy_wait();
		for (uint16_t i = 0; i < SPM_PAGESIZE; i += 2) {
			uint16_t word = frame[page + i] | ((uint16_t)frame[page + i + 1] << 8);
			boot_page_fill_safe(base + i, word);
		}
		boot_page_write_safe(base);
		boot_spm_busy_wait();
	}
	boot_rww_enable_safe();
	for (uint16_t i = 0; i < FRAME_SIZE; i++) {
		if (pgm_read_byte(addr + i) != frame[i]) return 0;
	}
	return 1;
}

static void program(void)
{
	for (;;) {
		uartPut('[');
		int16_t first = uartGet(5000);
		if (first != 0xAA) break;  /* 0x00, framing noise or timeout: done */

		uint16_t crc = _crc_ccitt_update(0xFFFF, 0xAA);
		int16_t cmd = uartGet(1000);
		int16_t addrHigh = uartGet(1000);
		int16_t addrMid = uartGet(1000);
		uint8_t ok = (cmd >= 0 && addrHigh >= 0 && addrMid >= 0);
		if (ok) {
			crc = _crc_ccitt_update(crc, (uint8_t)cmd);
			crc = _crc_ccitt_update(crc, (uint8_t)addrHigh);
			crc = _crc_ccitt_update(crc, (uint8_t)addrMid);
			for (uint16_t i = 0; i < FRAME_SIZE && ok; i++) {
				int16_t b = uartGet(1000);
				if (b < 0) {
					ok = 0;
				} else {
					frame[i] = (uint8_t)b;
					crc = _crc_ccitt_update(crc, (uint8_t)b);
				}
			}
		}
		int16_t crcLow = ok ? uartGet(1000) : -1;
		int16_t crcHigh = ok ? uartGet(1000) : -1;
		int16_t tail = ok ? uartGet(1000) : -1;
		if (!ok || crcLow < 0 || crcHigh < 0 || tail != 0xAA || cmd != 0x80
				|| crc != ((uint16_t)crcLow | ((uint16_t)crcHigh << 8))) {
			uartPut('M');
			continue;
		}
		uartPut('B');

		uint16_t addr = (uint16_t)addrMid << 8;
		if (addrHigh != 0 || addr >= BOOT_START) {
			uartPut('c');
			continue;
		}
		PORTC ^= LED_SL1;
		uartPut(writeFrame(addr) ? ']' : 0xD8);
	}
	if (highSpeed) {
		uartSetBaud(UBRR_LOW);
		highSpeed = 0;
	}
	PORTC |= LED_SL1;
}

static void switchToHighSpeed(void)
{
	uartPut('F');
	uartSetBaud(UBRR_HIGH);
	/* The host sends AA AA AA AA AA 99 at the new speed. */
	for (uint8_t i = 0; i < 32; i++) {
		int16_t b = uartGet(1000);
		if (b < 0) break;
		if (b == 0x99) {
			highSpeed = 1;
			uartPut('V');
			return;
		}
	}
	uartSetBaud(UBRR_LOW);
}

static void sendId(void)
{
	uartPut('R');
	uartPut('P');
	uartPut('6');
	uartPut('B');
	uartPut(BOARD_ID);
	uartPut(FW_MAJOR);
	uartPut(FW_MINOR);
	uartPut(BOARD_REV);
	uartPut(0);
}

static const char bannerText[] PROGMEM = "[RP6BOOT]\n";
static const char readyText[] PROGMEM = "[READY]\n";

int main(void) __attribute__((OS_main));
int main(void)
{
	/* An application may have left the watchdog running. */
	MCUCSR = 0;
	wdt_disable();

	/* Safe port state as set up by the RP6 library: motors, power and
	   IRCOMM off. */
	PORTA = 0x00; DDRA = 0x00;
	PORTB = 0x00; DDRB = 0x58;
	PORTC = 0x00; DDRC = 0x8C | LED_SL1;
	PORTD = 0x01; DDRD = 0xF2;
	PORTC |= LED_SL1;

	uartSetBaud(UBRR_LOW);
	uartPutString(bannerText);

	uint8_t announced = 0;
	uint16_t idleMs = 0;
	uint8_t pressed = 0;

	for (;;) {
		int16_t c = uartGet(1);
		if (c < 0) {
			if (!announced && ++idleMs >= 1000) {
				uartPutString(readyText);
				announced = 1;
			}
			/* Start button with a short debounce. */
			if (PINB & START_BUTTON) {
				if (++pressed >= 30) startApplication();
			} else {
				pressed = 0;
			}
			continue;
		}
		announced = 1;
		switch ((uint8_t)c) {
		case 'H':
			sendId();
			break;
		case 0x95: {
			uint16_t adc = readBatteryAdc();
			uartPut((uint8_t)adc);
			uartPut((uint8_t)(adc >> 8));
			break;
		}
		case '5':
			switchToHighSpeed();
			break;
		case 'I':
			uartPut('g');
			if (uartGet(2000) == 'K') program();
			break;
		case 's':
			startApplication();
		default:
			break;
		}
	}
}
