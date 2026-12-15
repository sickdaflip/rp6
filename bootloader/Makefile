# RP6 Base bootloader
# Copyright (c) 2026 Philipp Breitsprecher
# SPDX-License-Identifier: MIT

MCU      = atmega32
F_CPU    = 8000000UL
TARGET   = rp6base_boot
BOOT_ADR = 0x7800

CC       = avr-gcc
OBJCOPY  = avr-objcopy
SIZE     = avr-size

CFLAGS   = -mmcu=$(MCU) -DF_CPU=$(F_CPU) -Os -std=gnu99 -Wall -Wextra \
           -ffunction-sections -fdata-sections -mrelax
LDFLAGS  = -mmcu=$(MCU) -Wl,--gc-sections -Wl,--section-start=.text=$(BOOT_ADR)

all: $(TARGET).hex size

$(TARGET).elf: $(TARGET).c
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $<

$(TARGET).hex: $(TARGET).elf
	$(OBJCOPY) -O ihex -R .eeprom $< $@

size: $(TARGET).elf
	@$(SIZE) $<
	@bytes=$$($(SIZE) -A $< | awk '/^\.text|^\.data/ {s += $$2} END {print s}'); \
	if [ $$bytes -gt 2048 ]; then echo "Bootloader too large: $$bytes bytes"; exit 1; fi

clean:
	rm -f $(TARGET).elf $(TARGET).hex

.PHONY: all size clean
