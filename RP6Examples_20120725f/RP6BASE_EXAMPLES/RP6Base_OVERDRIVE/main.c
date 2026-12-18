/*
 * RP6 OVERDRIVE - a thoroughly over-engineered program for the RP6 Robot Base
 * Copyright (c) 2026 Philipp Breitsprecher
 * SPDX-License-Identifier: MIT
 *
 * Features
 *   - Behaviour based control with priority arbitration (subsumption):
 *       SAFETY > ESCAPE (bumpers) > AVOID (ACS) > MODE behaviour > IDLE
 *   - Modes: idle, explore, moth (seek light), shy (hide from light),
 *            remote (RC5 TV remote), dance, patrol (square), home
 *            (drive back to the start point using odometry)
 *   - Dead reckoning odometry from the wheel encoders (x, y, heading)
 *   - Guards: low battery, motor stall and motor over-current
 *   - Command shell on the serial port (38400 baud, lines end with \n)
 *   - Non-blocking transmit queue, so the main loop never waits for the UART
 *   - Telemetry lines starting with "@" (JSON) for the RP6 Web Loader
 *     dashboard, events as lines starting with "!"
 *   - LED animations per mode
 *
 * Shell commands: help, status, mode <name>, stop, go <mm>, turn <deg>,
 *   speed <20..160>, acs <off|low|med|high>, tele <ms|off>, zero, leds <0..63>
 */

#include "RP6RobotBaseLib.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <avr/pgmspace.h>

/*****************************************************************************/
// Configuration

#define MM_PER_COUNT        0.24f   // encoder resolution, see RP6Config.h
#define TRACK_WIDTH_MM      189.2f  // effective track width, from ROTATION_FACTOR
#define BAT_LOW_MV          5900    // stop everything below this voltage
#define BAT_LOW_TIME_MS     3000
#define STALL_TIME_MS       700
#define OVERCURRENT_ADC     600
#define OVERCURRENT_TIME_MS 400
#define CRUISE_SPEED_DEFAULT 70
#define ESCAPE_SPEED_BWD    60
#define ESCAPE_SPEED_ROTATE 50
#define AVOID_SPEED_ROTATE  50
#define REMOTE_TIMEOUT_MS   300
#define HOME_TOLERANCE_MM   40.0f
#define LIGHT_DARK_LEVEL    120     // sum of both sensors below this is "dark"

/*****************************************************************************/
// Non-blocking transmit queue

#define TX_SIZE 256
static char txBuf[TX_SIZE];
static volatile uint8_t txHead, txTail;

/* Called from the main loop: hands one byte at a time to the UART. */
static void txPump(void)
{
	if (txHead != txTail && (UCSRA & (1 << UDRE))) {
		UDR = txBuf[txTail];
		txTail++;
	}
}

/* Queue one byte. Only long shell answers ever fill the queue; then this
   waits for the UART instead of losing text. Telemetry checks txFree()
   first and never waits. */
static void txPut(char c)
{
	uint8_t next = (uint8_t)(txHead + 1);
	while (next == txTail) txPump();
	txBuf[txHead] = c;
	txHead = next;
}

static uint8_t txFree(void)
{
	return (uint8_t)(txTail - txHead - 1);
}

static void txStr(const char *s)
{
	while (*s) txPut(*s++);
}

static void txStrP(const char *s)
{
	char c;
	while ((c = pgm_read_byte(s++))) txPut(c);
}
#define TXP(__s) txStrP(PSTR(__s))

static void txInt(int32_t v)
{
	char buf[12];
	ltoa(v, buf, 10);
	txStr(buf);
}

/* Key/value helpers for the JSON telemetry. */
static void jsonInt(const char *key, int32_t v)
{
	txPut('"');
	txStrP(key);
	txStrP(PSTR("\":"));
	txInt(v);
	txPut(',');
}

static void jsonStr(const char *key, const char *value)
{
	txPut('"');
	txStrP(key);
	txStrP(PSTR("\":\""));
	txStrP(value);
	txStrP(PSTR("\","));
}

/*****************************************************************************/
// Modes and behaviours

enum {
	MODE_IDLE, MODE_EXPLORE, MODE_MOTH, MODE_SHY, MODE_REMOTE,
	MODE_DANCE, MODE_PATROL, MODE_HOME, MODE_COUNT
};

static const char modeName0[] PROGMEM = "idle";
static const char modeName1[] PROGMEM = "explore";
static const char modeName2[] PROGMEM = "moth";
static const char modeName3[] PROGMEM = "shy";
static const char modeName4[] PROGMEM = "remote";
static const char modeName5[] PROGMEM = "dance";
static const char modeName6[] PROGMEM = "patrol";
static const char modeName7[] PROGMEM = "home";
static const char * const modeNames[MODE_COUNT] PROGMEM = {
	modeName0, modeName1, modeName2, modeName3,
	modeName4, modeName5, modeName6, modeName7
};

static const char behName0[] PROGMEM = "idle";
static const char behName1[] PROGMEM = "mode";
static const char behName2[] PROGMEM = "avoid";
static const char behName3[] PROGMEM = "escape";
static const char behName4[] PROGMEM = "safety";
static const char behName5[] PROGMEM = "command";

/* A behaviour's wish for the motors. Same idea as the RP6 Move_05 example. */
typedef struct {
	uint8_t speedLeft;
	uint8_t speedRight;
	uint8_t dir:2;
	uint8_t move:1;      // relative move of moveValue mm
	uint8_t rotate:1;    // rotation of moveValue degrees
	uint8_t state;       // 0 = inactive
	uint16_t moveValue;
} command_t;

#define IDLE 0

static command_t cmdStop = {0, 0, FWD, false, false, IDLE, 0};
static command_t cmdMode;
static command_t cmdAvoid;
static command_t cmdEscape;
static command_t cmdSafety;
static command_t cmdShell;   // go / turn from the shell
static command_t *lastCmd = &cmdStop;
static const char *activeName = behName0;

static uint8_t mode = MODE_IDLE;
static uint8_t modeState;
static uint8_t cruiseSpeed = CRUISE_SPEED_DEFAULT;

static void emitEvent(const char *textP);
static void setMode(uint8_t newMode);

/*****************************************************************************/
// Odometry

static float odoX, odoY, odoH;     // mm, mm, rad (counter clockwise)
static uint16_t prevDistL, prevDistR;
static int32_t odoTotalCountsL, odoTotalCountsR;

static void readDistances(uint16_t *l, uint16_t *r)
{
	cli();
	*l = getLeftDistance();
	*r = getRightDistance();
	sei();
}

static void odometryUpdate(void)
{
	uint16_t l, r;
	readDistances(&l, &r);
	int16_t dl = (int16_t)(l - prevDistL);
	int16_t dr = (int16_t)(r - prevDistR);
	prevDistL = l;
	prevDistR = r;
	if (dl < 0) dl = 0;
	if (dr < 0) dr = 0;
	if (getLeftDir() == BWD) dl = -dl;
	if (getRightDir() == BWD) dr = -dr;
	if (dl == 0 && dr == 0) return;
	odoTotalCountsL += dl;
	odoTotalCountsR += dr;

	float sl = dl * MM_PER_COUNT;
	float sr = dr * MM_PER_COUNT;
	float ds = (sl + sr) * 0.5f;
	float dh = (sr - sl) / TRACK_WIDTH_MM;
	float mid = odoH + dh * 0.5f;
	odoX += ds * cosf(mid);
	odoY += ds * sinf(mid);
	odoH += dh;
	if (odoH > (float)M_PI) odoH -= 2.0f * (float)M_PI;
	if (odoH < -(float)M_PI) odoH += 2.0f * (float)M_PI;
}

/* move() and rotate() reset the library's distance counters. */
static void odometryCountersReset(void)
{
	prevDistL = 0;
	prevDistR = 0;
}

static void odometryZero(void)
{
	odometryUpdate();
	odoX = odoY = odoH = 0;
	odoTotalCountsL = odoTotalCountsR = 0;
}

static int16_t headingDeg(void)
{
	return (int16_t)lroundf(odoH * 180.0f / (float)M_PI);
}

/*****************************************************************************/
// Command execution

static void execute(command_t *cmd)
{
	if (cmd->moveValue > 0) {
		odometryUpdate();
		if (cmd->rotate) {
			rotate(cmd->speedLeft, cmd->dir, cmd->moveValue, false);
		} else if (cmd->move) {
			move(cmd->speedLeft, cmd->dir, DIST_MM(cmd->moveValue), false);
		}
		odometryCountersReset();
		cmd->moveValue = 0;
	} else if (!(cmd->move || cmd->rotate)) {
		changeDirection(cmd->dir);
		moveAtSpeed(cmd->speedLeft, cmd->speedRight);
	} else if (isMovementComplete()) {
		cmd->rotate = false;
		cmd->move = false;
	}
}

static void arbitrate(void)
{
	command_t *cmd;
	const char *name;
	if (cmdSafety.state != IDLE)      { cmd = &cmdSafety; name = behName4; }
	else if (cmdEscape.state != IDLE) { cmd = &cmdEscape; name = behName3; }
	else if (cmdAvoid.state != IDLE)  { cmd = &cmdAvoid;  name = behName2; }
	else if (cmdShell.state != IDLE)  { cmd = &cmdShell;  name = behName5; }
	else if (cmdMode.state != IDLE)   { cmd = &cmdMode;   name = behName1; }
	else                              { cmd = &cmdStop;   name = behName0; }

	if (cmd != lastCmd) {
		/* A pending move or rotation of the previous behaviour is dropped,
		   otherwise the library would keep counting its distance. */
		if (lastCmd->move || lastCmd->rotate) {
			lastCmd->move = false;
			lastCmd->rotate = false;
			stop();
		}
		lastCmd = cmd;
		activeName = name;
	}
	execute(cmd);
}

/*****************************************************************************/
// Behaviour: escape (bumpers)

enum { ESC_FRONT = 1, ESC_LEFT, ESC_RIGHT, ESC_WAIT_BACK, ESC_WAIT_TURN };
static uint8_t escapeCount;
static uint8_t escapeTurn;

static void behaviourEscape(void)
{
	switch (cmdEscape.state) {
	case IDLE:
		break;
	case ESC_FRONT:
	case ESC_LEFT:
	case ESC_RIGHT:
		escapeTurn = cmdEscape.state;
		cmdEscape.speedLeft = ESCAPE_SPEED_BWD;
		cmdEscape.dir = BWD;
		cmdEscape.move = true;
		cmdEscape.moveValue = escapeCount > 3 ? 200 : 120;
		cmdEscape.state = ESC_WAIT_BACK;
		escapeCount++;
		break;
	case ESC_WAIT_BACK:
		if (!cmdEscape.move) {
			cmdEscape.speedLeft = ESCAPE_SPEED_ROTATE;
			if (escapeTurn == ESC_LEFT) {
				cmdEscape.dir = RIGHT;
				cmdEscape.moveValue = 60;
			} else if (escapeTurn == ESC_RIGHT) {
				cmdEscape.dir = LEFT;
				cmdEscape.moveValue = 60;
			} else {
				cmdEscape.dir = (TCNT0 & 1) ? LEFT : RIGHT;
				cmdEscape.moveValue = escapeCount > 3 ? 150 : 100;
			}
			cmdEscape.rotate = true;
			cmdEscape.state = ESC_WAIT_TURN;
		}
		break;
	case ESC_WAIT_TURN:
		if (!cmdEscape.rotate) cmdEscape.state = IDLE;
		break;
	}
}

static void bumpersChanged(void)
{
	if (mode == MODE_IDLE || mode == MODE_REMOTE) return;
	if (bumper_left && bumper_right) cmdEscape.state = ESC_FRONT;
	else if (bumper_left) cmdEscape.state = ESC_LEFT;
	else if (bumper_right) cmdEscape.state = ESC_RIGHT;
	else return;
	emitEvent(PSTR("bumper"));
}

/*****************************************************************************/
// Behaviour: avoid (ACS)

enum { AVOID_LEFT = 1, AVOID_RIGHT, AVOID_BOTH, AVOID_WAIT };
static uint8_t avoidLast;

static void behaviourAvoid(void)
{
	if (mode == MODE_IDLE || mode == MODE_REMOTE || mode == MODE_DANCE) {
		cmdAvoid.state = IDLE;
		return;
	}
	if (cmdAvoid.state == AVOID_WAIT) {
		if (!cmdAvoid.rotate) cmdAvoid.state = IDLE;
		return;
	}
	uint8_t seen = (obstacle_left ? 1 : 0) | (obstacle_right ? 2 : 0);
	if (!seen) {
		avoidLast = 0;
		cmdAvoid.state = IDLE;
		return;
	}
	if (seen != avoidLast) emitEvent(PSTR("obstacle"));
	avoidLast = seen;
	cmdAvoid.speedLeft = AVOID_SPEED_ROTATE;
	cmdAvoid.speedRight = AVOID_SPEED_ROTATE;
	if (seen == 3) {
		cmdAvoid.dir = (TCNT0 & 1) ? LEFT : RIGHT;
		cmdAvoid.rotate = true;
		cmdAvoid.moveValue = 90;
		cmdAvoid.state = AVOID_WAIT;
	} else {
		/* Turn on the spot away from the obstacle while it is visible. */
		cmdAvoid.dir = seen == 1 ? RIGHT : LEFT;
		cmdAvoid.rotate = false;
		cmdAvoid.move = false;
		cmdAvoid.state = seen == 1 ? AVOID_LEFT : AVOID_RIGHT;
	}
}

static void acsChanged(void)
{
	/* Picked up by behaviourAvoid in the next loop. */
}

/*****************************************************************************/
// Mode behaviours

static uint16_t lightL, lightR;
static uint8_t remoteKey = 0xff;
static int16_t joyLeft, joyRight;     // signed wheel speeds from "drive"
static uint8_t remoteFresh;

static void driveCurve(int16_t left, int16_t right)
{
	if (left < 0) left = 0;
	if (right < 0) right = 0;
	if (left > 160) left = 160;
	if (right > 160) right = 160;
	cmdMode.dir = FWD;
	cmdMode.move = false;
	cmdMode.rotate = false;
	cmdMode.speedLeft = (uint8_t)left;
	cmdMode.speedRight = (uint8_t)right;
}

static void driveSpin(uint8_t dir, uint8_t speed)
{
	cmdMode.dir = dir;
	cmdMode.move = false;
	cmdMode.rotate = false;
	cmdMode.speedLeft = speed;
	cmdMode.speedRight = speed;
}

static void modeExplore(void)
{
	/* Wander: change the curve every few seconds. */
	static int8_t bias;
	if (getStopwatch2() > 2500) {
		setStopwatch2(0);
		bias = (int8_t)((TCNT0 % 31) - 15);
	}
	driveCurve(cruiseSpeed - bias, cruiseSpeed + bias);
}

static void modeLight(uint8_t seek)
{
	int16_t sum = (int16_t)(lightL + lightR);
	int16_t diff = (int16_t)lightL - (int16_t)lightR;
	if (!seek && sum < LIGHT_DARK_LEVEL) {
		/* Hidden in the dark: rest. */
		driveCurve(0, 0);
		return;
	}
	if (seek && sum < LIGHT_DARK_LEVEL) {
		/* Too dark to follow anything: look around. */
		driveSpin(LEFT, 40);
		return;
	}
	if (!seek) diff = -diff;
	int16_t steer = diff / 4;
	if (steer > 50) steer = 50;
	if (steer < -50) steer = -50;
	/* Brighter left: right wheel faster to turn left. */
	driveCurve(cruiseSpeed - steer, cruiseSpeed + steer);
}

static void modeRemote(void)
{
	if (remoteFresh && getStopwatch3() > REMOTE_TIMEOUT_MS) {
		remoteFresh = 0;
		remoteKey = 0xff;
	}
	switch (remoteKey) {
	case 2:  driveCurve(cruiseSpeed, cruiseSpeed); cmdMode.dir = FWD; break;
	case 8:  driveCurve(cruiseSpeed, cruiseSpeed); cmdMode.dir = BWD; break;
	case 4:  driveSpin(LEFT, cruiseSpeed / 2 + 20); break;
	case 6:  driveSpin(RIGHT, cruiseSpeed / 2 + 20); break;
	case 1:  driveCurve(cruiseSpeed / 3, cruiseSpeed); break;
	case 3:  driveCurve(cruiseSpeed, cruiseSpeed / 3); break;
	case 7:  driveCurve(cruiseSpeed / 3, cruiseSpeed); cmdMode.dir = BWD; break;
	case 9:  driveCurve(cruiseSpeed, cruiseSpeed / 3); cmdMode.dir = BWD; break;
	case 0xfe: // joystick from the shell ("drive <left> <right>")
		if (joyLeft >= 0 && joyRight >= 0) {
			driveCurve(joyLeft, joyRight);
		} else if (joyLeft <= 0 && joyRight <= 0) {
			driveCurve(-joyLeft, -joyRight);
			cmdMode.dir = BWD;
		} else {
			uint8_t spin = (uint8_t)((abs(joyLeft) + abs(joyRight)) / 2);
			driveSpin(joyLeft < 0 ? LEFT : RIGHT, spin);
		}
		break;
	default: driveCurve(0, 0); break;
	}
}

/* Dance steps: direction, left speed, right speed, duration in 10 ms. */
typedef struct {
	uint8_t dir, left, right, time;
} danceStep_t;

static const danceStep_t danceSteps[] PROGMEM = {
	{LEFT,  80,  80,  60}, {RIGHT, 80,  80,  60},
	{FWD,   60,  60,  40}, {BWD,   60,  60,  40},
	{FWD,   20, 100,  80}, {FWD,  100,  20,  80},
	{LEFT, 120, 120, 120}, {FWD,    0,   0,  30},
	{RIGHT, 60,  60,  25}, {LEFT,  60,  60,  25},
	{RIGHT, 60,  60,  25}, {LEFT,  60,  60,  25},
	{BWD,   80,  80,  50}, {FWD,    0,   0,  50},
};
#define DANCE_STEPS (sizeof(danceSteps) / sizeof(danceSteps[0]))

static void modeDance(void)
{
	danceStep_t step;
	memcpy_P(&step, &danceSteps[modeState % DANCE_STEPS], sizeof(step));
	if (getStopwatch2() >= (uint16_t)step.time * 10) {
		setStopwatch2(0);
		modeState = (uint8_t)((modeState + 1) % DANCE_STEPS);
		memcpy_P(&step, &danceSteps[modeState], sizeof(step));
	}
	cmdMode.dir = step.dir;
	cmdMode.move = false;
	cmdMode.rotate = false;
	cmdMode.speedLeft = step.left;
	cmdMode.speedRight = step.right;
}

static void modePatrol(void)
{
	/* Square with 400 mm sides: even states drive, odd states turn. */
	if (cmdMode.move || cmdMode.rotate) return;
	if (modeState & 1) {
		cmdMode.speedLeft = 50;
		cmdMode.dir = LEFT;
		cmdMode.rotate = true;
		cmdMode.moveValue = 90;
	} else {
		cmdMode.speedLeft = cruiseSpeed;
		cmdMode.dir = FWD;
		cmdMode.move = true;
		cmdMode.moveValue = 400;
	}
	modeState = (uint8_t)((modeState + 1) & 7);
}

static void modeHome(void)
{
	if (cmdMode.move || cmdMode.rotate) return;
	float dx = -odoX, dy = -odoY;
	float dist = sqrtf(dx * dx + dy * dy);
	if (dist < HOME_TOLERANCE_MM) {
		emitEvent(PSTR("home"));
		setMode(MODE_IDLE);
		return;
	}
	float err = atan2f(dy, dx) - odoH;
	while (err > (float)M_PI) err -= 2.0f * (float)M_PI;
	while (err < -(float)M_PI) err += 2.0f * (float)M_PI;
	float errDeg = err * 180.0f / (float)M_PI;
	if (fabsf(errDeg) > 25.0f) {
		/* Face the start point first. */
		cmdMode.speedLeft = 40;
		cmdMode.dir = errDeg > 0 ? LEFT : RIGHT;
		cmdMode.rotate = true;
		cmdMode.moveValue = (uint16_t)fabsf(errDeg);
		return;
	}
	/* Then drive with proportional steering, slower when close. */
	int16_t base = dist < 200.0f ? 40 : cruiseSpeed;
	int16_t steer = (int16_t)(errDeg * 1.5f);
	driveCurve(base - steer, base + steer);
}

static void behaviourMode(void)
{
	if (mode == MODE_IDLE) {
		cmdMode.state = IDLE;
		return;
	}
	cmdMode.state = 1;
	switch (mode) {
	case MODE_EXPLORE: modeExplore(); break;
	case MODE_MOTH:    modeLight(1); break;
	case MODE_SHY:     modeLight(0); break;
	case MODE_REMOTE:  modeRemote(); break;
	case MODE_DANCE:   modeDance(); break;
	case MODE_PATROL:  modePatrol(); break;
	case MODE_HOME:    modeHome(); break;
	}
}

static void setMode(uint8_t newMode)
{
	if (newMode >= MODE_COUNT) return;
	mode = newMode;
	modeState = 0;
	memset(&cmdMode, 0, sizeof(cmdMode));
	cmdAvoid.state = IDLE;
	cmdEscape.state = IDLE;
	escapeCount = 0;
	remoteKey = 0xff;
	setStopwatch2(0);
	if (mode == MODE_IDLE) {
		cmdShell.state = IDLE;
		stop();
	}
	TXP("!mode ");
	txStrP((const char *)pgm_read_word(&modeNames[mode]));
	txPut('\n');
}

/*****************************************************************************/
// Behaviour: safety (battery, stall, over-current)

static uint16_t batteryMv;
static uint8_t safetyReason;  // 0 none, 1 battery, 2 stall, 3 current
static uint16_t lowBatMs, stallMs, currentMs;

static const char reason0[] PROGMEM = "";
static const char reason1[] PROGMEM = "battery";
static const char reason2[] PROGMEM = "stall";
static const char reason3[] PROGMEM = "current";
static const char * const reasons[] PROGMEM = {reason0, reason1, reason2, reason3};

static void triggerSafety(uint8_t reason)
{
	if (safetyReason == reason) return;
	safetyReason = reason;
	TXP("!safety ");
	txStrP((const char *)pgm_read_word(&reasons[reason]));
	txPut('\n');
	setMode(MODE_IDLE);
	cmdSafety.state = 1;
	cmdSafety.speedLeft = 0;
	cmdSafety.speedRight = 0;
	cmdSafety.dir = FWD;
}

/* Runs every 50 ms. */
static void behaviourSafety(void)
{
	batteryMv = (uint16_t)(((uint32_t)adcBat * 10000UL) / 1024UL + 100UL);
	lowBatMs = batteryMv < BAT_LOW_MV ? lowBatMs + 50 : 0;
	if (lowBatMs > BAT_LOW_TIME_MS) triggerSafety(1);

	uint8_t pushing = (getDesSpeedLeft() > 20 && getLeftSpeed() < 3 && mleft_power > 150)
			|| (getDesSpeedRight() > 20 && getRightSpeed() < 3 && mright_power > 150);
	stallMs = pushing ? stallMs + 50 : 0;
	if (stallMs > STALL_TIME_MS) triggerSafety(2);

	uint8_t hot = adcMotorCurrentLeft > OVERCURRENT_ADC || adcMotorCurrentRight > OVERCURRENT_ADC;
	currentMs = hot ? currentMs + 50 : 0;
	if (currentMs > OVERCURRENT_TIME_MS) triggerSafety(3);
}

static void safetyClear(void)
{
	safetyReason = 0;
	cmdSafety.state = IDLE;
	lowBatMs = stallMs = currentMs = 0;
}

/*****************************************************************************/
// RC5 remote

static void rc5Received(RC5data_t rc5)
{
	uint8_t key = rc5.key_code;
	remoteFresh = 1;
	setStopwatch3(0);
	if (key == 12) {                     // standby: stop everything
		setMode(MODE_IDLE);
		return;
	}
	if (key == 32 || key == 33) {        // program +/-: remote mode
		if (mode != MODE_REMOTE) setMode(MODE_REMOTE);
		return;
	}
	if (key == 16 && cruiseSpeed < 150) cruiseSpeed += 10;   // volume +
	if (key == 17 && cruiseSpeed > 30) cruiseSpeed -= 10;    // volume -
	if (mode == MODE_REMOTE) {
		remoteKey = key;
		return;
	}
	/* Digits select a mode when not driving by remote. */
	switch (key) {
	case 1: setMode(MODE_EXPLORE); break;
	case 2: setMode(MODE_MOTH); break;
	case 3: setMode(MODE_SHY); break;
	case 4: setMode(MODE_DANCE); break;
	case 5: setMode(MODE_PATROL); break;
	case 6: setMode(MODE_HOME); break;
	case 0: setMode(MODE_IDLE); break;
	}
}

/*****************************************************************************/
// LEDs

static uint8_t ledOverride = 0xff;

/* Runs every 100 ms. */
static void updateLeds(void)
{
	static uint8_t frame;
	frame++;
	if (ledOverride != 0xff) {
		setLEDs(ledOverride);
		return;
	}
	uint8_t leds = 0;
	if (safetyReason) {
		leds = (frame & 2) ? 0b111111 : 0;
	} else if (lastCmd == &cmdEscape) {
		leds = (frame & 1) ? 0b100100 : 0b011011;
	} else if (lastCmd == &cmdAvoid) {
		leds = (obstacle_left ? 0b111000 : 0) | (obstacle_right ? 0b000111 : 0);
	} else {
		switch (mode) {
		case MODE_IDLE: {
			/* Slow breathing of LED 1 and 4. */
			leds = (frame & 8) ? 0b001001 : 0;
			break;
		}
		case MODE_EXPLORE:
		case MODE_PATROL: {
			/* Knight Rider scanner across the six LEDs. */
			static const uint8_t scan[] PROGMEM = {
				0b000001, 0b000010, 0b000100, 0b100000, 0b010000, 0b001000,
				0b010000, 0b100000, 0b000100, 0b000010
			};
			leds = pgm_read_byte(&scan[frame % sizeof(scan)]);
			break;
		}
		case MODE_MOTH:
		case MODE_SHY:
			leds = (lightL > lightR ? 0b111000 : 0b000111);
			break;
		case MODE_REMOTE:
			leds = remoteKey != 0xff ? 0b110110 : 0b000000;
			break;
		case MODE_DANCE:
			leds = (uint8_t)((frame * 13) & 0b111111);
			break;
		case MODE_HOME:
			leds = (frame & 1) ? 0b001001 : 0b110110;
			break;
		}
	}
	setLEDs(leds);
}

/*****************************************************************************/
// Telemetry and events

static uint16_t teleInterval = 250;
static uint32_t uptimeMs;

static void emitEvent(const char *textP)
{
	txPut('!');
	txStrP(textP);
	txPut('\n');
}

static void emitTelemetry(void)
{
	/* Skip a frame rather than overflow the queue. */
	if (txFree() < 200) return;
	txPut('@');
	txPut('{');
	jsonInt(PSTR("t"), (int32_t)uptimeMs);
	jsonStr(PSTR("m"), (const char *)pgm_read_word(&modeNames[mode]));
	jsonStr(PSTR("b"), activeName);
	jsonInt(PSTR("x"), lroundf(odoX));
	jsonInt(PSTR("y"), lroundf(odoY));
	jsonInt(PSTR("h"), headingDeg());
	jsonInt(PSTR("vl"), getLeftSpeed());
	jsonInt(PSTR("vr"), getRightSpeed());
	jsonInt(PSTR("sl"), getDesSpeedLeft());
	jsonInt(PSTR("sr"), getDesSpeedRight());
	jsonInt(PSTR("pl"), mleft_power);
	jsonInt(PSTR("pr"), mright_power);
	jsonInt(PSTR("il"), adcMotorCurrentLeft);
	jsonInt(PSTR("ir"), adcMotorCurrentRight);
	jsonInt(PSTR("ub"), batteryMv);
	jsonInt(PSTR("ll"), lightL);
	jsonInt(PSTR("lr"), lightR);
	jsonInt(PSTR("bl"), bumper_left ? 1 : 0);
	jsonInt(PSTR("br"), bumper_right ? 1 : 0);
	jsonInt(PSTR("ol"), obstacle_left ? 1 : 0);
	jsonInt(PSTR("or"), obstacle_right ? 1 : 0);
	jsonInt(PSTR("cs"), cruiseSpeed);
	jsonInt(PSTR("rc"), remoteKey == 0xff ? -1 : remoteKey);
	jsonStr(PSTR("sf"), (const char *)pgm_read_word(&reasons[safetyReason]));
	txStrP(PSTR("\"v\":1}\n"));
}

/*****************************************************************************/
// Shell

#define LINE_MAX 32
static char line[LINE_MAX];
static uint8_t lineLen;

static uint8_t findMode(const char *name)
{
	for (uint8_t i = 0; i < MODE_COUNT; i++) {
		if (strcmp_P(name, (const char *)pgm_read_word(&modeNames[i])) == 0) return i;
	}
	return 0xff;
}

static void shellHelp(void)
{
	TXP("RP6 OVERDRIVE commands:\n"
	    "  mode <idle|explore|moth|shy|remote|dance|patrol|home>\n"
	    "  stop | go <mm> | turn <deg, + = left> | speed <20..160>\n"
	    "  drive <left> <right>  (-160..160, repeat within 300 ms)\n"
	    "  acs <off|low|med|high> | tele <ms|off> | zero | leds <0..63|auto>\n"
	    "  status | help\n"
	    "Remote: 1 explore 2 moth 3 shy 4 dance 5 patrol 6 home 0 idle,\n"
	    "  P+/P- remote mode (2 4 6 8 5 drive), Vol+/- speed, standby stops\n");
}

static void shellStatus(void)
{
	TXP("mode ");
	txStrP((const char *)pgm_read_word(&modeNames[mode]));
	TXP(", behaviour ");
	txStrP(activeName);
	TXP("\nposition x ");
	txInt(lroundf(odoX));
	TXP(" mm, y ");
	txInt(lroundf(odoY));
	TXP(" mm, heading ");
	txInt(headingDeg());
	TXP(" deg\nbattery ");
	txInt(batteryMv);
	TXP(" mV, cruise speed ");
	txInt(cruiseSpeed);
	TXP(", uptime ");
	txInt((int32_t)(uptimeMs / 1000));
	TXP(" s\n");
}

static void shellExecute(void)
{
	char *cmd = strtok(line, " ");
	char *arg = strtok(NULL, " ");
	if (!cmd) return;
	if (strcmp_P(cmd, PSTR("help")) == 0 || strcmp_P(cmd, PSTR("?")) == 0) {
		shellHelp();
	} else if (strcmp_P(cmd, PSTR("status")) == 0) {
		shellStatus();
	} else if (strcmp_P(cmd, PSTR("mode")) == 0 && arg) {
		uint8_t m = findMode(arg);
		if (m == 0xff) {
			TXP("?unknown mode\n");
		} else {
			safetyClear();
			setMode(m);
		}
	} else if (strcmp_P(cmd, PSTR("stop")) == 0) {
		setMode(MODE_IDLE);
		safetyClear();
	} else if ((strcmp_P(cmd, PSTR("go")) == 0 || strcmp_P(cmd, PSTR("turn")) == 0) && arg) {
		int16_t v = atoi(arg);
		safetyClear();
		cmdShell.speedLeft = cmd[0] == 'g' ? cruiseSpeed : 50;
		if (cmd[0] == 'g') {
			cmdShell.dir = v < 0 ? BWD : FWD;
			cmdShell.move = true;
		} else {
			cmdShell.dir = v < 0 ? RIGHT : LEFT;
			cmdShell.rotate = true;
		}
		cmdShell.moveValue = (uint16_t)abs(v);
		cmdShell.state = cmdShell.moveValue ? 1 : IDLE;
	} else if (strcmp_P(cmd, PSTR("drive")) == 0 && arg) {
		char *arg2 = strtok(NULL, " ");
		int16_t l = atoi(arg), r = arg2 ? atoi(arg2) : l;
		if (l > 160) l = 160;
		if (l < -160) l = -160;
		if (r > 160) r = 160;
		if (r < -160) r = -160;
		joyLeft = l;
		joyRight = r;
		if (mode != MODE_REMOTE) setMode(MODE_REMOTE);
		remoteKey = 0xfe;
		remoteFresh = 1;
		setStopwatch3(0);
	} else if (strcmp_P(cmd, PSTR("speed")) == 0 && arg) {
		int16_t v = atoi(arg);
		if (v < 20) v = 20;
		if (v > 160) v = 160;
		cruiseSpeed = (uint8_t)v;
		TXP("!speed\n");
	} else if (strcmp_P(cmd, PSTR("acs")) == 0 && arg) {
		if (strcmp_P(arg, PSTR("off")) == 0) setACSPwrOff();
		else if (strcmp_P(arg, PSTR("low")) == 0) setACSPwrLow();
		else if (strcmp_P(arg, PSTR("high")) == 0) setACSPwrHigh();
		else setACSPwrMed();
		TXP("!acs\n");
	} else if (strcmp_P(cmd, PSTR("tele")) == 0 && arg) {
		teleInterval = strcmp_P(arg, PSTR("off")) == 0 ? 0 : (uint16_t)atoi(arg);
		if (teleInterval && teleInterval < 100) teleInterval = 100;
	} else if (strcmp_P(cmd, PSTR("zero")) == 0) {
		odometryZero();
		TXP("!zero\n");
	} else if (strcmp_P(cmd, PSTR("leds")) == 0 && arg) {
		ledOverride = strcmp_P(arg, PSTR("auto")) == 0 ? 0xff : (uint8_t)(atoi(arg) & 0x3f);
	} else {
		TXP("?unknown command, try help\n");
	}
}

static void shellPoll(void)
{
	while (getBufferLength()) {
		char c = readChar();
		if (c == '\r') continue;
		if (c == '\n') {
			line[lineLen] = 0;
			if (lineLen) shellExecute();
			lineLen = 0;
		} else if (lineLen < LINE_MAX - 1) {
			line[lineLen++] = c;
		}
	}
}

/*****************************************************************************/
// Main

int main(void)
{
	initRobotBase();
	setLEDs(0b111111);
	mSleep(300);
	setLEDs(0);

	BUMPERS_setStateChangedHandler(bumpersChanged);
	ACS_setStateChangedHandler(acsChanged);
	IRCOMM_setRC5DataReadyHandler(rc5Received);

	powerON();
	setACSPwrMed();

	TXP("\n"
	    "  ___  _   _ ___ ___ ___  ___ _____   _____ \n"
	    " / _ \\| | | | __| _ \\   \\| _ \\_ _\\ \\ / / __|\n"
	    "| (_) | |_| | _||   / |) |   /| | \\ V /| _| \n"
	    " \\___/ \\___/|___|_|_\\___/|_|_\\___| \\_/ |___|\n"
	    "RP6 OVERDRIVE ready. Type help.\n");
	setMode(MODE_IDLE);

	startStopwatch1();   // 10 ms scheduler tick
	startStopwatch2();   // mode timer
	startStopwatch3();   // remote timeout
	startStopwatch4();   // telemetry
	uint8_t tick = 0;

	for (;;) {
		task_RP6System();
		txPump();
		shellPoll();

		if (getStopwatch1() >= 10) {
			uptimeMs += getStopwatch1();
			setStopwatch1(0);
			tick++;

			odometryUpdate();
			lightL = adcLSL;
			lightR = adcLSR;

			behaviourEscape();
			behaviourAvoid();
			behaviourMode();
			arbitrate();

			if (cmdEscape.state == IDLE && !(bumper_left || bumper_right) && (tick % 200) == 0) {
				escapeCount = 0;
			}
			if (cmdShell.state != IDLE && !cmdShell.move && !cmdShell.rotate && cmdShell.moveValue == 0) {
				cmdShell.state = IDLE;
			}
			if ((tick % 5) == 0) behaviourSafety();
			if ((tick % 10) == 0) updateLeds();
		}

		if (teleInterval && getStopwatch4() >= teleInterval) {
			setStopwatch4(0);
			emitTelemetry();
		}
	}
	return 0;
}
