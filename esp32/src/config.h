/*
 * RP6 WiFi bridge - pin map and settings
 * Copyright (c) 2026 Philipp Breitsprecher
 * SPDX-License-Identifier: MIT
 */
#pragma once

#define FW_NAME     "RP6 WiFi Bridge"
#define FW_VERSION  "1.0.6"

// Expansion board wiring (see the wiring plan)
#define PIN_RP6_RX      41   // from RP6 TX (USRBUS Y1) via level shifter A
#define PIN_RP6_TX      42   // to RP6 RX (USRBUS Y2) via level shifter A + 1k
#define PIN_RP6_RESET   21   // to MRESET via level shifter B, low = reset
#define PIN_RP6_INT1    47   // from XBUS INT1 via level shifter B
#define PIN_I2C_SDA     1
#define PIN_I2C_SCL     14
#define PIN_RGB_LED     48   // on-board WS2812

#define RP6_BAUD        38400
#define RP6_BAUD_HIGH   500000

// Fallback access point when no known network is reachable
#define AP_SSID_PREFIX  "RP6-"
#define AP_PASSWORD     "rp6robot"
#define HOSTNAME        "rp6"

// Camera (Freenove ESP32-S3 WROOM CAM, same as ESP32-S3-EYE)
#define CAM_PIN_PWDN    -1
#define CAM_PIN_RESET   -1
#define CAM_PIN_XCLK    15
#define CAM_PIN_SIOD    4
#define CAM_PIN_SIOC    5
#define CAM_PIN_D7      16
#define CAM_PIN_D6      17
#define CAM_PIN_D5      18
#define CAM_PIN_D4      12
#define CAM_PIN_D3      10
#define CAM_PIN_D2      8
#define CAM_PIN_D1      9
#define CAM_PIN_D0      11
#define CAM_PIN_VSYNC   6
#define CAM_PIN_HREF    7
#define CAM_PIN_PCLK    13

#define OTA_URL         "https://sickdaflip.github.io/rp6/esp32/firmware.bin"
#define OTA_MANIFEST    "https://sickdaflip.github.io/rp6/esp32/manifest.json"

#define MAX_IMAGE_BYTES 0x8000   // largest AVR image accepted for upload
