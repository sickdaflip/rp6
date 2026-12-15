/*
 * RP6 Web Loader - Web Serial transport
 * Copyright (c) 2026 Philipp Breitsprecher
 * SPDX-License-Identifier: MIT
 */

export const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

/**
 * Byte FIFO with awaitable reads. The bootloader protocol is strictly
 * request/response, so a simple queue with a single pending waiter is enough.
 */
class ByteQueue {
  constructor() {
    this.buffer = [];
    this.waiter = null;
  }

  push(chunk) {
    for (const b of chunk) this.buffer.push(b);
    if (this.waiter && this.buffer.length > 0) {
      const { resolve, timer } = this.waiter;
      this.waiter = null;
      clearTimeout(timer);
      resolve(this.buffer.shift());
    }
  }

  clear() {
    this.buffer.length = 0;
  }

  read(timeoutMs) {
    if (this.buffer.length > 0) return Promise.resolve(this.buffer.shift());
    return new Promise((resolve, reject) => {
      const timer = setTimeout(() => {
        this.waiter = null;
        reject(new Error('timeout'));
      }, timeoutMs);
      this.waiter = { resolve, timer };
    });
  }

  cancel() {
    if (this.waiter) {
      clearTimeout(this.waiter.timer);
      this.waiter = null;
    }
  }
}

/**
 * Thin wrapper around a Web Serial port.
 *
 * Two consumers share the incoming byte stream: the bootloader protocol
 * (via the awaitable queue) and the terminal (via a callback). Exactly one
 * of them is active at a time, selected with `mode`.
 */
export class SerialLink {
  constructor() {
    this.port = null;
    this.reader = null;
    this.writer = null;
    this.readLoopDone = null;
    this.baudRate = 38400;
    this.queue = new ByteQueue();
    this.mode = 'terminal';
    this.onTerminalData = null;
    this.onDisconnect = null;
    this.invertReset = false;
  }

  static isSupported() {
    return 'serial' in navigator;
  }

  get isOpen() {
    return this.port !== null && this.writer !== null;
  }

  async requestAndOpen(baudRate = 38400) {
    // FTDI vendor id as a hint; the user may still pick any port.
    const port = await navigator.serial.requestPort({});
    this.port = port;
    navigator.serial.addEventListener('disconnect', (event) => {
      if (event.target === this.port) {
        this.port = null;
        this.writer = null;
        if (this.onDisconnect) this.onDisconnect();
      }
    });
    await this.open(baudRate);
  }

  async open(baudRate) {
    this.baudRate = baudRate;
    await this.port.open({ baudRate, dataBits: 8, stopBits: 1, parity: 'none', bufferSize: 4096 });
    // Many platforms assert RTS on open, which holds the RP6 in reset.
    await this.setReset(false);
    this.writer = this.port.writable.getWriter();
    this.startReadLoop();
  }

  startReadLoop() {
    this.closing = false;
    this.readLoopDone = (async () => {
      // Framing, break and buffer overrun errors (for example while the robot
      // resets or sends at another baud rate) only end the current stream.
      // Web Serial then provides a fresh port.readable, so keep reading.
      let failed = false;
      while (!this.closing && this.port && this.port.readable) {
        this.reader = this.port.readable.getReader();
        try {
          for (;;) {
            const { value, done } = await this.reader.read();
            if (done) break;
            if (!value || value.length === 0) continue;
            if (this.mode === 'protocol') {
              this.queue.push(value);
            } else if (this.onTerminalData) {
              this.onTerminalData(value);
            }
          }
        } catch (err) {
          // Recoverable read error, try again with a new reader.
          failed = true;
        } finally {
          try {
            this.reader.releaseLock();
          } catch (err) {
            // Already released.
          }
        }
        // Give the browser a moment to set up the new stream.
        if (failed) await sleep(10);
        failed = false;
      }
    })();
  }

  async closeInternal() {
    this.closing = true;
    this.queue.cancel();
    if (this.reader) {
      try {
        await this.reader.cancel();
      } catch (err) {
        // Ignore.
      }
      await this.readLoopDone;
      this.reader = null;
    }
    if (this.writer) {
      try {
        this.writer.releaseLock();
      } catch (err) {
        // Ignore.
      }
      this.writer = null;
    }
    if (this.port) {
      try {
        await this.port.close();
      } catch (err) {
        // Ignore.
      }
    }
  }

  async close() {
    await this.closeInternal();
    this.port = null;
  }

  /** Web Serial cannot change the baud rate of an open port, so reopen it. */
  async setBaudRate(baudRate) {
    if (baudRate === this.baudRate) return;
    const port = this.port;
    await this.closeInternal();
    this.port = port;
    await this.open(baudRate);
  }

  async write(bytes) {
    const data = bytes instanceof Uint8Array ? bytes : Uint8Array.from(bytes);
    await this.writer.write(data);
  }

  async writeText(text) {
    await this.write(new TextEncoder().encode(text));
  }

  /** The RP6 USB interface drives the MCU reset line from RTS. */
  async setReset(active) {
    const level = this.invertReset ? !active : active;
    await this.port.setSignals({ requestToSend: level });
  }

  async pulseReset(ms = 100) {
    await this.setReset(true);
    await sleep(ms);
    await this.setReset(false);
  }

  readByte(timeoutMs = 3000) {
    return this.queue.read(timeoutMs);
  }

  async readBytes(count, timeoutMs = 3000) {
    const out = new Uint8Array(count);
    for (let i = 0; i < count; i++) out[i] = await this.readByte(timeoutMs);
    return out;
  }

  /**
   * Wait until one of the given byte values arrives; other bytes are skipped.
   * Every received byte is appended to `trace` when an array is given.
   */
  async waitForAny(values, timeoutMs = 5000, trace = null) {
    const deadline = Date.now() + timeoutMs;
    for (;;) {
      const left = deadline - Date.now();
      if (left <= 0) throw new Error('timeout');
      const b = await this.readByte(left);
      if (trace) trace.push(b);
      if (values.includes(b)) return b;
    }
  }

  /** Wait until an ASCII marker appears in the stream. */
  async waitForText(marker, timeoutMs = 5000) {
    const deadline = Date.now() + timeoutMs;
    let window = '';
    for (;;) {
      const left = deadline - Date.now();
      if (left <= 0) throw new Error('timeout');
      const b = await this.readByte(left);
      window = (window + String.fromCharCode(b)).slice(-marker.length);
      if (window === marker) return;
    }
  }
}
