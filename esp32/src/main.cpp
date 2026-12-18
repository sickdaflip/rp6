/*
 * RP6 WiFi bridge for the Freenove ESP32-S3 WROOM CAM
 * Copyright (c) 2026 Philipp Breitsprecher
 * SPDX-License-Identifier: MIT
 *
 * Sits on the RP6 expansion board and connects the robot to WiFi:
 *   - web app with live camera, joystick, telemetry dashboard and terminal
 *   - wireless program upload through the RP6 bootloader (reset via MRESET)
 *   - ESP firmware updates over the air
 *
 * RGB LED: blue = own access point, green = joined a network,
 *          magenta = bootloader session running.
 */
#include <Arduino.h>
#include <ArduinoOTA.h>
#include "camera.h"
#include "config.h"
#include "net.h"
#include "rp6_link.h"
#include "web.h"

static void statusLed()
{
	static uint32_t last;
	if (millis() - last < 100) return;
	last = millis();
	uint8_t pulse = (millis() / 100) % 20 < 2 ? 24 : 4;
	if (rp6::busy()) neopixelWrite(PIN_RGB_LED, 20, 0, 20);
	else if (net::staConnected()) neopixelWrite(PIN_RGB_LED, 0, pulse, 0);
	else neopixelWrite(PIN_RGB_LED, 0, 0, pulse);
}

void setup()
{
	Serial.begin(115200);
	neopixelWrite(PIN_RGB_LED, 8, 8, 8);
	log_i("%s %s", FW_NAME, FW_VERSION);

	if (!cam::begin()) log_w("camera not available, continuing without");
	net::begin();
	web::begin();
	rp6::begin(web::broadcastSerial, web::broadcastEvent);

	ArduinoOTA.setHostname(HOSTNAME);
	ArduinoOTA.setMdnsEnabled(false);   // mDNS is already running
	ArduinoOTA.begin();

	log_i("ready at http://%s/ (http://%s.local/)", net::ip().c_str(), HOSTNAME);
}

void loop()
{
	net::loop();
	ArduinoOTA.handle();
	statusLed();
	if (millis() > 15000) cam::confirmRunning();
	delay(5);
}
