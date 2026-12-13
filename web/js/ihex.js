/*
 * RP6 Web Loader - Intel HEX parser
 * Copyright (c) 2026 Philipp Breitsprecher
 * SPDX-License-Identifier: MIT
 */

/**
 * Parse an Intel HEX file into a flat, page-aligned flash image.
 *
 * Gaps and the tail of the last page are filled with 0xFF, which is the
 * erased state of AVR flash. This mirrors what the original RobotLoader
 * does before it streams the image page by page.
 *
 * @param {string} text      Content of the .hex file
 * @param {number} pageSize  Bootloader page size in bytes (RP6: 256)
 * @returns {{start:number, end:number, size:number, data:Uint8Array}}
 */
export function parseIntelHex(text, pageSize = 256) {
  const bytes = new Map();
  let base = 0;
  let minAddr = Infinity;
  let maxAddr = 0;
  let sawEof = false;

  const lines = text.split(/\r?\n/);
  for (let lineNo = 0; lineNo < lines.length; lineNo++) {
    const line = lines[lineNo].trim();
    if (line.length === 0) continue;
    if (line[0] !== ':') {
      throw new Error(`HEX line ${lineNo + 1}: missing ':' start code`);
    }
    const raw = hexToBytes(line.slice(1), lineNo);
    if (raw.length < 5) {
      throw new Error(`HEX line ${lineNo + 1}: record too short`);
    }
    const count = raw[0];
    if (raw.length !== count + 5) {
      throw new Error(`HEX line ${lineNo + 1}: length mismatch`);
    }
    const sum = raw.reduce((a, b) => (a + b) & 0xff, 0);
    if (sum !== 0) {
      throw new Error(`HEX line ${lineNo + 1}: checksum error`);
    }
    const offset = (raw[1] << 8) | raw[2];
    const type = raw[3];
    const payload = raw.subarray(4, 4 + count);

    switch (type) {
      case 0x00: {
        const addr = base + offset;
        for (let i = 0; i < payload.length; i++) {
          bytes.set(addr + i, payload[i]);
        }
        if (payload.length > 0) {
          minAddr = Math.min(minAddr, addr);
          maxAddr = Math.max(maxAddr, addr + payload.length);
        }
        break;
      }
      case 0x01:
        sawEof = true;
        break;
      case 0x02:
        base = ((payload[0] << 8) | payload[1]) << 4;
        break;
      case 0x04:
        base = ((payload[0] << 8) | payload[1]) << 16;
        break;
      case 0x03:
      case 0x05:
        // Start address records are irrelevant for AVR flash images.
        break;
      default:
        throw new Error(`HEX line ${lineNo + 1}: unsupported record type ${type}`);
    }
    if (sawEof) break;
  }

  if (bytes.size === 0) {
    throw new Error('HEX file contains no data');
  }

  const start = Math.floor(minAddr / pageSize) * pageSize;
  const end = Math.ceil(maxAddr / pageSize) * pageSize;
  const data = new Uint8Array(end - start).fill(0xff);
  for (const [addr, value] of bytes) {
    data[addr - start] = value;
  }
  return { start, end, size: maxAddr - minAddr, data };
}

function hexToBytes(hex, lineNo) {
  if (hex.length % 2 !== 0 || /[^0-9a-fA-F]/.test(hex)) {
    throw new Error(`HEX line ${lineNo + 1}: invalid characters`);
  }
  const out = new Uint8Array(hex.length / 2);
  for (let i = 0; i < out.length; i++) {
    out[i] = parseInt(hex.substr(i * 2, 2), 16);
  }
  return out;
}
