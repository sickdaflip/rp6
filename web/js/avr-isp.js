/*
 * RP6 Web Loader - AVR in-system programming (ISP) for the ATmega32
 * Copyright (c) 2026 Philipp Breitsprecher
 * SPDX-License-Identifier: MIT
 *
 * Uses an FT232R in synchronous bit-bang mode as SPI master.
 * Wiring with the Waveshare FT232 cable:
 *   TXD (D0, green)  -> SCK   (ISP pin 7)
 *   RXD (D1, blue)   <- MISO  (ISP pin 9)
 *   RTS (D2, yellow) -> RESET (MRESET, PROG/UART pin 1)
 *   CTS (D3, orange) -> MOSI  (ISP pin 1)
 *   GND (black)      -> GND   (ISP pin 10)
 *
 * Instruction set: ATmega32 datasheet, "Serial Programming Instruction Set".
 */

import { sleep } from './serial-link.js';

export const PIN_SCK = 0x01;
export const PIN_MISO = 0x02;
export const PIN_RESET = 0x04;
export const PIN_MOSI = 0x08;
const OUTPUTS = PIN_SCK | PIN_RESET | PIN_MOSI;

export const ATMEGA32 = {
  name: 'ATmega32',
  signature: [0x1e, 0x95, 0x02],
  flashSize: 0x8000,
  pageSize: 128,
};

/** Sample rate divisors for the FT232R, larger is slower. */
export const SPEEDS = { normal: 120, slow: 960 };

const BYTES_PER_EXCHANGE = 256;

export class IspError extends Error {
  constructor(key, params = {}) {
    super(key);
    this.key = key;
    this.params = params;
  }
}

/**
 * Build the pin sequence for a series of SPI bytes (mode 0, MSB first).
 * Each bit uses three samples: data with SCK low, SCK high, SCK high again.
 * MISO is taken from the state after the second sample. That moment lies in
 * the SCK high phase whichever way the chip aligns its samples.
 */
export function buildSpiSequence(bytes, resetLevel = 0) {
  const out = new Uint8Array(bytes.length * 24 + 1);
  const samples = new Uint32Array(bytes.length * 8);
  let o = 0;
  let s = 0;
  for (const b of bytes) {
    for (let bit = 7; bit >= 0; bit--) {
      const mosi = (b >> bit) & 1 ? PIN_MOSI : 0;
      out[o++] = mosi | resetLevel;
      out[o++] = mosi | PIN_SCK | resetLevel;
      samples[s++] = o - 1;
      out[o++] = mosi | PIN_SCK | resetLevel;
    }
  }
  out[o++] = resetLevel;
  return { out, samples };
}

/** Collect the bytes clocked in on MISO. */
export function decodeSpi(states, samples) {
  const result = new Uint8Array(samples.length / 8);
  for (let i = 0; i < samples.length; i++) {
    const bit = states[samples[i]] & PIN_MISO ? 1 : 0;
    result[i >> 3] = (result[i >> 3] << 1) | bit;
  }
  return result;
}

export class AvrIsp {
  constructor(bitbang, hooks = {}) {
    this.bb = bitbang;
    this.log = hooks.log || (() => {});
    this.active = false;
  }

  /** Send 4 byte instructions, returns the 4 answer bytes of each. */
  async commands(list) {
    const flat = new Uint8Array(list.length * 4);
    list.forEach((cmd, i) => flat.set(cmd, i * 4));
    const { out, samples } = buildSpiSequence(flat, 0);
    const states = await this.bb.exchange(out);
    const bytes = decodeSpi(states, samples);
    const answers = [];
    for (let i = 0; i < list.length; i++) answers.push(bytes.subarray(i * 4, i * 4 + 4));
    return answers;
  }

  async command(cmd) {
    const [answer] = await this.commands([cmd]);
    return answer;
  }

  /** Put the target into programming mode. Reset stays low until leave(). */
  async enter(speed = 'normal') {
    const divisor = SPEEDS[speed] || SPEEDS.normal;
    await this.bb.startSyncBitbang(OUTPUTS, divisor, 0);
    this.active = true;
    for (let attempt = 1; attempt <= 8; attempt++) {
      // Reset low with SCK low, then a short positive pulse on reset.
      await this.bb.hold(0, 5);
      await this.bb.exchange(new Uint8Array([PIN_RESET, PIN_RESET, PIN_RESET, PIN_RESET, 0, 0]));
      await sleep(30);
      const answer = await this.command([0xac, 0x53, 0x00, 0x00]);
      if (answer[2] === 0x53) {
        this.log('isp.log.enabled', { attempt });
        return;
      }
      this.log('isp.log.noEcho', { attempt, bytes: hexList(answer) });
    }
    throw new IspError('isp.err.noSync');
  }

  /** Release reset and give the pins back to the UART. */
  async leave() {
    if (!this.bb.isOpen) return;
    try {
      if (this.active) {
        await this.bb.hold(PIN_RESET, 2);
        await this.bb.stopBitbang();
      }
    } finally {
      this.active = false;
    }
  }

  async readSignature() {
    const answers = await this.commands([0, 1, 2].map((i) => [0x30, 0x00, i, 0x00]));
    return answers.map((a) => a[3]);
  }

  async readFusesAndLock() {
    const [low, high, lock, cal] = await this.commands([
      [0x50, 0x00, 0x00, 0x00],
      [0x58, 0x08, 0x00, 0x00],
      [0x58, 0x00, 0x00, 0x00],
      [0x38, 0x00, 0x00, 0x00],
    ]);
    return { lfuse: low[3], hfuse: high[3], lock: lock[3], calibration: cal[3] };
  }

  /** Read the program memory. */
  async readFlash(part, onProgress = () => {}, from = 0, length = part.flashSize) {
    const data = new Uint8Array(length);
    for (let off = 0; off < length; off += BYTES_PER_EXCHANGE) {
      const count = Math.min(BYTES_PER_EXCHANGE, length - off);
      const list = [];
      for (let i = 0; i < count; i++) {
        const addr = from + off + i;
        const word = addr >> 1;
        list.push([addr & 1 ? 0x28 : 0x20, (word >> 8) & 0xff, word & 0xff, 0x00]);
      }
      const answers = await this.commands(list);
      answers.forEach((a, i) => { data[off + i] = a[3]; });
      onProgress(off + count, length);
    }
    return data;
  }

  /** Erase flash, EEPROM and lock bits. Fuses are kept. */
  async chipErase(speed = 'normal') {
    await this.command([0xac, 0x80, 0x00, 0x00]);
    await sleep(30);
    // A new programming enable is required after an erase.
    await this.enter(speed);
  }

  async waitReady() {
    for (let i = 0; i < 50; i++) {
      const answer = await this.command([0xf0, 0x00, 0x00, 0x00]);
      if ((answer[3] & 0x01) === 0) return;
      await sleep(2);
    }
    throw new IspError('isp.err.busy');
  }

  /**
   * Write an image ({start, end, data}) page by page. Pages that hold only
   * 0xFF are skipped, they are blank after a chip erase anyway.
   */
  async writeFlash(part, image, onProgress = () => {}) {
    const pages = [];
    for (let addr = image.start - (image.start % part.pageSize); addr < image.end; addr += part.pageSize) {
      const page = new Uint8Array(part.pageSize).fill(0xff);
      for (let i = 0; i < part.pageSize; i++) {
        const a = addr + i;
        if (a >= image.start && a < image.end) page[i] = image.data[a - image.start];
      }
      if (page.some((b) => b !== 0xff)) pages.push({ addr, page });
    }
    if (pages.length === 0) return 0;
    const last = pages[pages.length - 1].addr + part.pageSize;
    if (last > part.flashSize) throw new IspError('isp.err.tooLarge', { size: last, max: part.flashSize });

    let done = 0;
    for (const { addr, page } of pages) {
      const list = [];
      const words = part.pageSize / 2;
      for (let w = 0; w < words; w++) {
        list.push([0x40, 0x00, w, page[w * 2]]);
        list.push([0x48, 0x00, w, page[w * 2 + 1]]);
      }
      const word = addr >> 1;
      list.push([0x4c, (word >> 8) & 0xff, word & 0xff, 0x00]);
      await this.commands(list);
      await sleep(5);
      await this.waitReady();
      done++;
      onProgress(done, pages.length * 2);
    }

    // Verify everything that was written.
    let checked = 0;
    for (const { addr, page } of pages) {
      const back = await this.readFlash(part, () => {}, addr, part.pageSize);
      for (let i = 0; i < part.pageSize; i++) {
        if (back[i] !== page[i]) {
          throw new IspError('isp.err.verify', { addr: hex(addr + i, 4), want: hex(page[i]), got: hex(back[i]) });
        }
      }
      checked++;
      onProgress(pages.length + checked, pages.length * 2);
    }
    return pages.length;
  }
}

export function hex(value, digits = 2) {
  return '0x' + value.toString(16).toUpperCase().padStart(digits, '0');
}

function hexList(bytes) {
  return Array.from(bytes, (b) => b.toString(16).toUpperCase().padStart(2, '0')).join(' ');
}

/** Lock bit modes of the ATmega32, 0 means programmed. */
export function describeLock(lock) {
  const lb = lock & 0x03;
  const blb0 = (lock >> 2) & 0x03;
  const blb1 = (lock >> 4) & 0x03;
  return {
    lb: lb === 3 ? 'none' : lb === 2 ? 'write' : 'readWrite',
    blb0: blb0 === 3 ? 'none' : blb0 === 2 ? 'spm' : blb0 === 0 ? 'spmLpm' : 'lpm',
    blb1: blb1 === 3 ? 'none' : blb1 === 2 ? 'spm' : blb1 === 0 ? 'spmLpm' : 'lpm',
  };
}

/** Selected high fuse fields of the ATmega32, 0 means programmed. */
export function describeHighFuse(hfuse) {
  const bootsz = (hfuse >> 1) & 0x03;
  const bootWords = [2048, 1024, 512, 256][bootsz];
  return {
    bootStart: 0x8000 - bootWords * 2,
    bootSize: bootWords * 2,
    bootReset: (hfuse & 0x01) === 0,
    jtag: (hfuse & 0x40) === 0,
    spi: (hfuse & 0x20) === 0,
    eesave: (hfuse & 0x08) === 0,
  };
}

/** Intel HEX text of a memory image, rows that are all 0xFF are left out. */
export function toIntelHex(data, base = 0) {
  const lines = [];
  const record = (type, addr, bytes) => {
    let sum = bytes.length + ((addr >> 8) & 0xff) + (addr & 0xff) + type;
    let line = ':' + h2(bytes.length) + h2((addr >> 8) & 0xff) + h2(addr & 0xff) + h2(type);
    for (const b of bytes) {
      line += h2(b);
      sum += b;
    }
    lines.push(line + h2((-sum) & 0xff));
  };
  let segment = -1;
  for (let off = 0; off < data.length; off += 16) {
    const row = data.subarray(off, Math.min(off + 16, data.length));
    if (row.every((b) => b === 0xff)) continue;
    const addr = base + off;
    const seg = addr >> 16;
    if (seg !== segment) {
      segment = seg;
      if (seg > 0) record(0x04, 0, [(seg >> 8) & 0xff, seg & 0xff]);
    }
    record(0x00, addr & 0xffff, Array.from(row));
  }
  record(0x01, 0, []);
  return lines.join('\n') + '\n';
}

function h2(b) {
  return b.toString(16).toUpperCase().padStart(2, '0');
}
