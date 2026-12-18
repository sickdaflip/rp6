/*
 * RP6 WiFi bridge - HTTP API, web socket and camera stream
 * Copyright (c) 2026 Philipp Breitsprecher
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include <Arduino.h>

namespace web {

void begin();

/* Thread safe: may be called from any task. */
void broadcastSerial(const uint8_t *data, size_t len);
void broadcastEvent(const char *json);

uint8_t clientCount();

}  // namespace web
