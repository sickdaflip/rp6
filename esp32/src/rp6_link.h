/*
 * RP6 WiFi bridge - serial link, reset line and bootloader protocol
 * Copyright (c) 2026 Philipp Breitsprecher
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include <Arduino.h>
#include <functional>

struct Rp6Id {
	char tag[5];
	uint8_t boardId, fwMajor, fwMinor, boardRev;
};

struct Rp6UploadJob {
	uint8_t *data;       // page aligned image, owned by the job
	uint32_t start;      // flash address of data[0]
	uint32_t length;     // multiple of 256
	bool highSpeed;
	bool startAfter;
	bool ignoreLowBattery;
};

/* Events reported to the web layer: key is an i18n key in the web UI. */
using Rp6EventFn = std::function<void(const char *json)>;
using Rp6DataFn = std::function<void(const uint8_t *data, size_t len)>;

namespace rp6 {

void begin(Rp6DataFn onData, Rp6EventFn onEvent);

/* Plain serial bridge */
void write(const uint8_t *data, size_t len);
bool busy();                       // bootloader session running

/* Reset line */
void reset(uint16_t holdMs = 50);  // pulse reset, RP6 then waits in the bootloader
bool startProgram();               // reset and send 's' to start the application
bool int1();

/* Bootloader sessions run in their own task; results arrive as events. */
bool startUpload(const Rp6UploadJob &job);  // takes ownership of job.data
bool startInfo();

}  // namespace rp6
