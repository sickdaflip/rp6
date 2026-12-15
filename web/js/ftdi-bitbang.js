/*
 * RP6 Web Loader - FT232R synchronous bit-bang over WebUSB
 * Copyright (c) 2026 Philipp Breitsprecher
 * SPDX-License-Identifier: MIT
 *
 * Drives the eight data pins of an FT232R directly. Pin numbers follow the
 * FTDI bit-bang mapping: D0 = TXD, D1 = RXD, D2 = RTS, D3 = CTS, D4 = DTR,
 * D5 = DSR, D6 = DCD, D7 = RI.
 *
 * In synchronous bit-bang mode every byte written to the chip is put on the
 * output pins, and for every byte the chip returns one sample of all pins.
 * The sample is taken before the new output value is applied, so sample n+1
 * shows the pins after write n.
 *
 * On Windows the cable needs the WinUSB driver (for example via Zadig).
 */

import { sleep } from './serial-link.js';

const FTDI_VID = 0x0403;
const FT232R_PID = 0x6001;

const SIO_RESET = 0x00;
const SIO_SET_FLOW_CTRL = 0x02;
const SIO_SET_BAUDRATE = 0x03;
const SIO_SET_LATENCY_TIMER = 0x09;
const SIO_SET_BITMODE = 0x0b;

const SIO_RESET_SIO = 0;
const SIO_RESET_PURGE_RX = 1;
const SIO_RESET_PURGE_TX = 2;

const BITMODE_RESET = 0x00;
const BITMODE_SYNCBB = 0x04;

const INTERFACE_INDEX = 1;
const EP_IN = 1;
const EP_OUT = 2;
const PACKET_SIZE = 64;
const CHUNK_SIZE = 4096;

export class FtdiError extends Error {
  constructor(key, params = {}) {
    super(key);
    this.key = key;
    this.params = params;
  }
}

export class FtdiBitbang {
  constructor() {
    this.device = null;
    this.mask = 0;
  }

  static isSupported() {
    return typeof navigator !== 'undefined' && 'usb' in navigator;
  }

  get isOpen() {
    return !!(this.device && this.device.opened);
  }

  /** Show the browser's device picker and open the chosen FT232R. */
  async requestAndOpen() {
    const device = await navigator.usb.requestDevice({
      filters: [{ vendorId: FTDI_VID, productId: FT232R_PID }],
    });
    await this.open(device);
  }

  async open(device) {
    this.device = device;
    try {
      await device.open();
      if (device.configuration === null) await device.selectConfiguration(1);
      await device.claimInterface(0);
    } catch (err) {
      this.device = null;
      throw new FtdiError('isp.err.open', { msg: err && err.message ? err.message : String(err) });
    }
  }

  async close() {
    const device = this.device;
    this.device = null;
    if (!device || !device.opened) return;
    try {
      await this.control(SIO_SET_BITMODE, (BITMODE_RESET << 8) | 0x00, INTERFACE_INDEX, device);
    } catch (err) {
      // The cable may already be gone.
    }
    try {
      await device.releaseInterface(0);
    } catch (err) {
      // Ignore.
    }
    try {
      await device.close();
    } catch (err) {
      // Ignore.
    }
  }

  async control(request, value, index, device = this.device) {
    const result = await device.controlTransferOut({
      requestType: 'vendor',
      recipient: 'device',
      request,
      value,
      index,
    });
    if (result.status !== 'ok') throw new FtdiError('isp.err.usb', { msg: result.status });
  }

  /**
   * Switch to synchronous bit-bang.
   * @param {number} mask    pins driven as outputs (1 = output)
   * @param {number} divisor FT232R baud divisor, sets the sample rate
   * @param {number} initial value put on the outputs right away
   */
  async startSyncBitbang(mask, divisor, initial = 0) {
    this.mask = mask;
    await this.control(SIO_RESET, SIO_RESET_SIO, INTERFACE_INDEX);
    await this.control(SIO_SET_LATENCY_TIMER, 1, INTERFACE_INDEX);
    await this.control(SIO_SET_FLOW_CTRL, 0, INTERFACE_INDEX);
    // FT232R: integer divisor in the low 14 bits, no fractional part.
    await this.control(SIO_SET_BAUDRATE, divisor & 0x3fff, 0);
    await this.control(SIO_SET_BITMODE, (BITMODE_SYNCBB << 8) | (mask & 0xff), INTERFACE_INDEX);
    await this.control(SIO_RESET, SIO_RESET_PURGE_RX, INTERFACE_INDEX);
    await this.control(SIO_RESET, SIO_RESET_PURGE_TX, INTERFACE_INDEX);
    await this.drain();
    await this.exchange(new Uint8Array([initial, initial, initial, initial]));
  }

  /** Leave bit-bang mode, the pins return to normal UART use. */
  async stopBitbang() {
    await this.control(SIO_SET_BITMODE, (BITMODE_RESET << 8) | 0x00, INTERFACE_INDEX);
  }

  /** Read and drop whatever is still waiting in the chip. */
  async drain() {
    for (let i = 0; i < 8; i++) {
      const res = await this.device.transferIn(EP_IN, CHUNK_SIZE);
      if (!res.data || res.data.byteLength <= 2) return;
    }
  }

  /**
   * Write the output values and return the pin state after each of them.
   * result[i] holds the pins as they were once out[i] was applied.
   * @param {Uint8Array} out
   * @returns {Promise<Uint8Array>}
   */
  async exchange(out) {
    if (!this.isOpen) throw new FtdiError('isp.err.notOpen');
    // One extra sample at the end delivers the state after the last write.
    const tx = new Uint8Array(out.length + 1);
    tx.set(out);
    tx[out.length] = out.length ? out[out.length - 1] : 0;
    const raw = new Uint8Array(tx.length);
    let got = 0;

    const reader = (async () => {
      let idle = 0;
      while (got < tx.length) {
        const res = await this.device.transferIn(EP_IN, CHUNK_SIZE);
        if (res.status !== 'ok') throw new FtdiError('isp.err.usb', { msg: res.status });
        const view = res.data;
        const len = view ? view.byteLength : 0;
        let received = 0;
        for (let off = 0; off < len; off += PACKET_SIZE) {
          const end = Math.min(off + PACKET_SIZE, len);
          for (let i = off + 2; i < end && got < tx.length; i++) {
            raw[got++] = view.getUint8(i);
            received++;
          }
        }
        idle = received ? 0 : idle + 1;
        if (idle > 2000) throw new FtdiError('isp.err.timeout');
      }
    })();

    const writer = (async () => {
      for (let off = 0; off < tx.length; off += CHUNK_SIZE) {
        const res = await this.device.transferOut(EP_OUT, tx.subarray(off, Math.min(off + CHUNK_SIZE, tx.length)));
        if (res.status !== 'ok') throw new FtdiError('isp.err.usb', { msg: res.status });
      }
    })();

    await Promise.all([reader, writer]);
    return raw.subarray(1);
  }

  /** Hold the given output value for a while (simple delay on the pins). */
  async hold(value, ms) {
    await this.exchange(new Uint8Array([value, value]));
    await sleep(ms);
  }
}
