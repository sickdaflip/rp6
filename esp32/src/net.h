/*
 * RP6 WiFi bridge - WiFi, access point fallback, mDNS
 * Copyright (c) 2026 Philipp Breitsprecher
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include <Arduino.h>

namespace net {

void begin();
void loop();

bool apActive();
bool staConnected();
String apSsid();
String staSsid();          // stored network name
String ip();               // station address, or AP address
int rssi();

/* Saves the network and reconnects. An empty SSID clears it. */
void setCredentials(const String &ssid, const String &pass);

/* JSON array with the networks around, blocking for about two seconds. */
String scanJson();

}  // namespace net
