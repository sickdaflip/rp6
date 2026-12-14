/*
 * RP6 Web Loader - AREXX RP6 bootloader protocol
 * Copyright (c) 2026 Philipp Breitsprecher
 * SPDX-License-Identifier: MIT
 *
 * Protocol reconstructed from the behaviour of the original AREXX
 * RobotLoader (2013). The bootloader in the MCU is left untouched.
 *
 * Session overview (8N1, 38400 baud unless noted):
 *   1. Pulse RTS (reset). The bootloader prints "[RP6BOOT]\n".
 *   2. Host sends 'H'. Target answers with a 9 byte ID block:
 *      4 ASCII chars, board id, firmware major, firmware minor, board rev, 1 spare.
 *   3. Boards with a battery sensor: host sends 0x95, target answers with the
 *      raw 10 bit ADC value (little endian, 2 bytes).
 *   4. Optional high speed: host sends '5', target answers 'F', both switch to
 *      500000 baud, host sends AA AA AA AA AA 99, target answers 'V', host
 *      sends 'H' again and compares the ID block.
 *   5. Host sends 'I', target answers 'g', host sends 'K'.
 *   6. For every 256 byte page the target requests data with '['. The host
 *      sends: AA 80 addrHigh addrMid <256 data bytes> crcLo crcHi AA.
 *      The target answers 'B' (CRC ok) or 'M' (CRC error, page is requested
 *      again), then ']' after programming. 0xD8 means verify error, 'c'
 *      means address out of range.
 *   7. After the last page the target sends '[' once more; the host switches
 *      back to 38400 baud and sends 0x00.
 *   8. Start the application by sending 's' while the bootloader is active.
 */

import { sleep } from './serial-link.js';

export const BOARDS = {
  1: { name: 'RP6 Robot Base', memEnd: 0x7800, highSpeed: true, battery: 'base', batteryWarning: 5.5, uploadSupported: true },
  2: { name: 'RP6 Control M32', memEnd: 0x7800, highSpeed: true, battery: null, batteryWarning: 0, uploadSupported: true },
  3: { name: 'RP6 Generic Expansion', memEnd: 0x3c00, highSpeed: true, battery: null, batteryWarning: 0, uploadSupported: false },
  4: { name: 'Robot Arm', memEnd: 0xf000, highSpeed: true, battery: 'arm', batteryWarning: 4.4, uploadSupported: false },
  5: { name: 'Caterpillar Robot', memEnd: 0x3800, highSpeed: true, battery: 'cat', batteryWarning: 4.4, uploadSupported: false },
  6: { name: 'Wild Thumper MAIN', memEnd: 0xf000, highSpeed: false, battery: 'wt', batteryWarning: 5.5, uploadSupported: false },
  7: { name: 'Wild Thumper MOTOR', memEnd: 0xf000, highSpeed: false, battery: null, batteryWarning: 0, uploadSupported: false },
  8: { name: 'RP6 M256 WIFI', memEnd: 0x3e000, highSpeed: true, battery: null, batteryWarning: 0, uploadSupported: false },
  9: { name: 'RP6 M256 WIFI MULTI', memEnd: 0x3c000, highSpeed: true, battery: null, batteryWarning: 0, uploadSupported: false },
  10: { name: 'Robot Arm v3', memEnd: 0xf000, highSpeed: true, battery: 'arm3', batteryWarning: 6.7, uploadSupported: false },
};

const BAUD_LOW = 38400;
const BAUD_HIGH = 500000;
const PAGE_SIZE = 256;
const CMD_WRITE_PAGE = 0x80;
const MAX_RETRIES = 5;

const ch = (c) => c.charCodeAt(0);

/** Format received bytes as hex plus printable ASCII for diagnostics. */
function dumpBytes(bytes) {
  if (bytes.length === 0) return '(none)';
  const shown = bytes.slice(-64);
  const hexPart = shown.map((b) => b.toString(16).toUpperCase().padStart(2, '0')).join(' ');
  const asciiPart = shown.map((b) => (b >= 0x20 && b < 0x7f ? String.fromCharCode(b) : '.')).join('');
  const prefix = bytes.length > shown.length ? `... (${bytes.length}) ` : '';
  return `${prefix}${hexPart}  |${asciiPart}|`;
}

/** CRC-16 CCITT update step, identical to avr-libc _crc_ccitt_update(). */
export function crcUpdate(crc, data) {
  let d = (data ^ crc) & 0xff;
  d = (d ^ (d << 4)) & 0xff;
  return ((((d << 8) | ((crc >> 8) & 0xff)) ^ (d >> 4) ^ (d << 3)) & 0xffff) >>> 0;
}

/** Build one page frame exactly as the RobotLoader sends it. */
export function buildPageFrame(address, page, memEnd) {
  if (page.length !== PAGE_SIZE) throw new Error('page must be 256 bytes');
  const addrHigh = memEnd > 0xffff ? (address >> 16) & 0xff : 0;
  const addrMid = (address >> 8) & 0xff;
  const frame = new Uint8Array(PAGE_SIZE + 7);
  let crc = crcUpdate(0xffff, 0xaa);
  frame[0] = 0xaa;
  frame[1] = CMD_WRITE_PAGE;
  frame[2] = addrHigh;
  frame[3] = addrMid;
  crc = crcUpdate(crc, CMD_WRITE_PAGE);
  crc = crcUpdate(crc, addrHigh);
  crc = crcUpdate(crc, addrMid);
  for (let i = 0; i < PAGE_SIZE; i++) {
    frame[4 + i] = page[i];
    crc = crcUpdate(crc, page[i]);
  }
  frame[PAGE_SIZE + 4] = crc & 0xff;
  frame[PAGE_SIZE + 5] = (crc >> 8) & 0xff;
  frame[PAGE_SIZE + 6] = 0xaa;
  return { frame, crc };
}

/** Convert the raw battery ADC value with the formula of the original loader. */
export function batteryVoltage(kind, adc, fwMinor) {
  switch (kind) {
    case 'arm3':
      return fwMinor > 0 ? ((adc << 1) * 12.56) / 1024 + 0.2 : (adc * 5) / 1024 + 0.1;
    case 'arm':
      return fwMinor >= 7 ? (adc * 10) / 1024 + 0.1 : (adc * 5) / 1024 + 0.1;
    case 'cat':
      return (adc * 5) / 1024 + 0.1;
    case 'wt':
      return (adc * 12.56) / 1024;
    default:
      return (adc * 10) / 1024 + 0.1;
  }
}

export class Rp6Bootloader {
  /**
   * @param {import('./serial-link.js').SerialLink} link
   * @param {{log?:(key:string, params?:object)=>void}} hooks
   */
  constructor(link, hooks = {}) {
    this.link = link;
    this.log = hooks.log || (() => {});
  }

  async withProtocol(fn) {
    const link = this.link;
    const previous = link.mode;
    link.queue.clear();
    link.mode = 'protocol';
    try {
      return await fn();
    } finally {
      if (link.baudRate !== BAUD_LOW) {
        try {
          await link.setBaudRate(BAUD_LOW);
        } catch (err) {
          // Port may be gone.
        }
      }
      link.queue.clear();
      link.mode = previous;
    }
  }

  /** Reset the MCU and wait for the bootloader banner. */
  async enterBootloader() {
    const link = this.link;
    if (link.baudRate !== BAUD_LOW) await link.setBaudRate(BAUD_LOW);
    link.queue.clear();
    this.log('log.reset');
    await link.pulseReset(100);
    try {
      await link.waitForText('[RP6BOOT]', 3000);
    } catch (err) {
      throw new LoaderError('err.noBanner');
    }
    try {
      await link.waitForAny([0x0a], 1000);
    } catch (err) {
      // Some firmware revisions may omit the newline; continue anyway.
    }
    this.log('log.banner');
    await sleep(25);
  }

  async readId() {
    await this.link.write([ch('H')]);
    let raw;
    try {
      raw = await this.link.readBytes(9, 2000);
    } catch (err) {
      throw new LoaderError('err.noId');
    }
    const tag = String.fromCharCode(raw[0], raw[1], raw[2], raw[3]);
    return {
      raw,
      tag,
      boardId: raw[4],
      fwMajor: raw[5],
      fwMinor: raw[6],
      boardRev: raw[7],
    };
  }

  async readBattery(board, id) {
    if (!board || !board.battery) return null;
    await this.link.write([board.battery === 'arm3' ? 0x96 : 0x95]);
    const raw = await this.link.readBytes(2, 2000);
    const adc = raw[0] | (raw[1] << 8);
    return batteryVoltage(board.battery, adc, id.fwMinor);
  }

  /** Connect to the bootloader and report board details. */
  async getInfo() {
    return this.withProtocol(async () => {
      await this.enterBootloader();
      const id = await this.readId();
      const board = BOARDS[id.boardId] || null;
      let voltage = null;
      try {
        voltage = await this.readBattery(board, id);
      } catch (err) {
        voltage = null;
      }
      return { ...id, board, voltage };
    });
  }

  async switchToHighSpeed(id) {
    const link = this.link;
    this.log('log.highSpeed');
    await link.write([ch('5')]);
    try {
      await link.waitForAny([ch('F')], 2000);
    } catch (err) {
      throw new LoaderError('err.highSpeed');
    }
    await link.setBaudRate(BAUD_HIGH);
    link.queue.clear();
    await sleep(1);
    await link.write([0xaa, 0xaa, 0xaa, 0xaa, 0xaa, 0x99]);
    try {
      await link.waitForAny([ch('V')], 2000);
    } catch (err) {
      throw new LoaderError('err.highSpeed');
    }
    const again = await this.readId();
    for (let i = 0; i < 8; i++) {
      if (again.raw[i] !== id.raw[i]) throw new LoaderError('err.idMismatch');
    }
  }

  /**
   * Upload a flash image.
   * @param {{start:number,end:number,data:Uint8Array}} image
   * @param {{highSpeed?:boolean, ignoreLowBattery?:boolean, startAfter?:boolean,
   *          onProgress?:(done:number,total:number)=>void}} options
   */
  async upload(image, options = {}) {
    const { highSpeed = false, ignoreLowBattery = false, startAfter = false, onProgress = () => {} } = options;
    return this.withProtocol(async () => {
      const link = this.link;
      const started = performance.now();

      await this.enterBootloader();
      const id = await this.readId();
      const board = BOARDS[id.boardId];
      if (!board) throw new LoaderError('err.unknownBoard', { id: id.boardId });
      if (!board.uploadSupported) throw new LoaderError('err.boardNotSupported', { name: board.name });
      if (image.end > board.memEnd) {
        throw new LoaderError('err.tooLarge', { size: image.end, max: board.memEnd });
      }

      let voltage = null;
      try {
        voltage = await this.readBattery(board, id);
      } catch (err) {
        voltage = null;
      }
      if (voltage !== null && board.batteryWarning > 0 && voltage <= board.batteryWarning && !ignoreLowBattery) {
        throw new LoaderError('err.lowBattery', { volts: voltage.toFixed(2), limit: board.batteryWarning });
      }

      const useHigh = highSpeed && board.highSpeed;
      if (useHigh) await this.switchToHighSpeed(id);

      await link.write([ch('I')]);
      try {
        await link.waitForAny([ch('g')], 3000);
      } catch (err) {
        throw new LoaderError('err.noGo');
      }
      await link.write([ch('K')]);
      this.log('log.uploading', { start: hex(image.start), end: hex(image.end) });

      const pages = (image.end - image.start) / PAGE_SIZE;
      let imageCrc = 0xffff;
      for (const b of image.data) imageCrc = crcUpdate(imageCrc, b);

      for (let p = 0; p < pages; p++) {
        const address = image.start + p * PAGE_SIZE;
        const page = image.data.subarray(p * PAGE_SIZE, (p + 1) * PAGE_SIZE);
        const { frame } = buildPageFrame(address, page, board.memEnd);
        let retries = 0;
        // Raw bytes received for this page; logged when something goes wrong.
        const trace = [];
        const fail = (key, params = {}) => {
          this.log('log.rxTrace', { page: p, bytes: dumpBytes(trace) });
          return new LoaderError(key, params);
        };
        for (;;) {
          try {
            await link.waitForAny([ch('[')], 5000, trace);
          } catch (err) {
            throw fail('err.timeout');
          }
          await link.write(frame);
          let answer;
          try {
            answer = await link.waitForAny([ch('B'), ch('M')], 5000, trace);
          } catch (err) {
            throw fail('err.timeout');
          }
          if (answer === ch('B')) break;
          retries += 1;
          this.log('log.retry', { page: p, retry: retries });
          if (retries > MAX_RETRIES) throw fail('err.crc');
        }
        let done;
        try {
          done = await link.waitForAny([ch(']'), 0xd8, ch('c')], 5000, trace);
        } catch (err) {
          throw fail('err.timeout');
        }
        if (done === 0xd8) throw fail('err.verify');
        if (done === ch('c')) throw fail('err.range');
        onProgress(p + 1, pages);
      }

      try {
        await link.waitForAny([ch('[')], 5000);
      } catch (err) {
        throw new LoaderError('err.timeout');
      }
      await sleep(50);
      if (useHigh) await link.setBaudRate(BAUD_LOW);
      await link.write([0x00]);

      const elapsed = Math.round(performance.now() - started);
      this.log('log.done', { bytes: image.end - image.start, crc: hex(imageCrc, 4), ms: elapsed });

      if (startAfter) {
        await sleep(550);
        await link.setReset(false);
        await link.write([ch('s')]);
        this.log('log.started');
      }
      return { id, board, voltage, elapsed, crc: imageCrc };
    });
  }

  /** Reset into the bootloader and tell it to start the application. */
  async startProgram() {
    return this.withProtocol(async () => {
      await this.enterBootloader();
      await this.link.write([ch('s')]);
      this.log('log.started');
    });
  }
}

export class LoaderError extends Error {
  constructor(key, params = {}) {
    super(key);
    this.key = key;
    this.params = params;
  }
}

function hex(value, digits = 4) {
  return '0x' + value.toString(16).toUpperCase().padStart(digits, '0');
}
