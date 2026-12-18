/*
 * RP6 WiFi bridge - camera
 * Copyright (c) 2026 Philipp Breitsprecher
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include <Arduino.h>

namespace cam {

bool begin();
bool ok();
const char *sensorName();
int error();            // last esp_camera_init() result, 0 = ok
String probe();         // id registers read after a failed init

/* Settings are stored in NVS and applied on boot. */
struct Settings {
	uint8_t frameSize;   // framesize_t, default FRAMESIZE_VGA
	uint8_t quality;     // 4..63, lower is better
	bool vflip;
	bool hmirror;
	int8_t brightness;   // -2..2
};
Settings get();
bool set(const char *key, int value);

}  // namespace cam
