/*
 * RP6 Web Loader - user interface state (Alpine.js component)
 * Copyright (c) 2026 Philipp Breitsprecher
 * SPDX-License-Identifier: MIT
 */

import { SerialLink } from './serial-link.js';
import { Rp6Bootloader, LoaderError } from './rp6boot.js';
import { parseIntelHex } from './ihex.js';
import { LANGUAGES, detectLanguage, translate } from './i18n.js';

const TERMINAL_LIMIT = 200000;

// Kept outside of Alpine's reactive proxies: Web Serial objects and large
// typed arrays must not be wrapped in Proxy instances.
const link = new SerialLink();
const boot = new Rp6Bootloader(link, {});
let image = null;

function loadSetting(key, fallback) {
  try {
    const value = localStorage.getItem('rp6loader.' + key);
    return value === null ? fallback : JSON.parse(value);
  } catch (err) {
    return fallback;
  }
}

function saveSetting(key, value) {
  try {
    localStorage.setItem('rp6loader.' + key, JSON.stringify(value));
  } catch (err) {
    // Storage may be unavailable; settings then last for this visit only.
  }
}

document.addEventListener('alpine:init', () => {
  window.Alpine.data('rp6loader', () => ({
    languages: LANGUAGES,
    lang: detectLanguage(),
    supported: SerialLink.isSupported(),
    connected: false,
    busy: false,
    info: null,
    programs: [],
    manifestError: false,
    source: 'builtin',
    selectedId: '',
    hasImage: false,
    imageName: '',
    imageSize: 0,
    dragging: false,
    progress: 0,
    options: {
      startAfter: loadSetting('startAfter', true),
      highSpeed: loadSetting('highSpeed', false),
      ignoreBattery: false,
      invertReset: loadSetting('invertReset', false),
      lineEnding: loadSetting('lineEnding', 'lf'),
    },
    logLines: [],
    terminal: '',
    terminalPending: '',
    autoScroll: true,
    hideDisplayData: loadSetting('hideDisplayData', true),
    live: null,
    terminalInput: '',

    init() {
      document.documentElement.lang = this.lang;
      boot.log = (key, params) => this.addLog(key, params);
      link.onTerminalData = (bytes) => this.appendTerminal(bytes);
      link.onDisconnect = () => {
        this.connected = false;
        this.busy = false;
      };
      this.$watch('lang', (value) => {
        document.documentElement.lang = value;
        try {
          localStorage.setItem('rp6loader.lang', value);
        } catch (err) {
          // Ignore.
        }
      });
      this.$watch('options.startAfter', (v) => saveSetting('startAfter', v));
      this.$watch('options.highSpeed', (v) => saveSetting('highSpeed', v));
      this.$watch('options.lineEnding', (v) => saveSetting('lineEnding', v));
      this.$watch('hideDisplayData', (v) => saveSetting('hideDisplayData', v));
      this.$watch('options.invertReset', (v) => {
        saveSetting('invertReset', v);
        link.invertReset = v;
      });
      link.invertReset = this.options.invertReset;
      this.loadManifest();
    },

    t(key, params) {
      return translate(this.lang, key, params);
    },

    addLog(key, params = {}, level = 'info') {
      const time = new Date().toLocaleTimeString(this.lang);
      this.logLines.push({ time, text: this.t(key, params), level });
      this.$nextTick(() => {
        const el = this.$refs.log;
        if (el) el.scrollTop = el.scrollHeight;
      });
    },

    reportError(err) {
      if (err instanceof LoaderError) {
        this.addLog(err.key, err.params, 'error');
      } else if (err && err.name === 'NotFoundError') {
        // User closed the port picker.
      } else {
        this.addLog('err.port', { msg: err && err.message ? err.message : String(err) }, 'error');
      }
    },

    async loadManifest() {
      try {
        const res = await fetch('firmware/manifest.json', { cache: 'no-cache' });
        if (!res.ok) throw new Error(res.statusText);
        const manifest = await res.json();
        this.programs = manifest.programs || [];
        const selftest = this.programs.find((p) => p.id === 'RP6Base_SELFTEST');
        if (selftest) await this.selectBuiltin(selftest.id);
      } catch (err) {
        this.manifestError = true;
        this.source = 'local';
      }
    },

    async selectBuiltin(id) {
      this.selectedId = id;
      const program = this.programs.find((p) => p.id === id);
      if (!program) return;
      try {
        const res = await fetch('firmware/' + program.file, { cache: 'no-cache' });
        if (!res.ok) throw new Error(res.statusText);
        this.setImage(await res.text(), program.title);
      } catch (err) {
        image = null;
        this.hasImage = false;
        this.addLog('fw.loadError', { msg: err.message }, 'error');
      }
    },

    async loadLocalFile(file) {
      if (!file) return;
      try {
        this.setImage(await file.text(), file.name);
      } catch (err) {
        image = null;
        this.hasImage = false;
        this.addLog('fw.loadError', { msg: err.message }, 'error');
      }
    },

    setImage(text, name) {
      image = parseIntelHex(text);
      this.hasImage = true;
      this.imageName = name;
      this.imageSize = image.size;
      this.progress = 0;
      this.addLog('fw.loaded', { name, bytes: image.size });
    },

    onDrop(event) {
      this.dragging = false;
      const file = event.dataTransfer.files && event.dataTransfer.files[0];
      this.loadLocalFile(file);
    },

    async connect() {
      try {
        await link.requestAndOpen(38400);
        this.connected = true;
      } catch (err) {
        this.reportError(err);
      }
    },

    async disconnect() {
      await link.close();
      this.connected = false;
    },

    async run(task) {
      if (this.busy) return;
      this.busy = true;
      try {
        await task();
      } catch (err) {
        this.reportError(err);
      } finally {
        this.busy = false;
      }
    },

    readInfo() {
      return this.run(async () => {
        const info = await boot.getInfo();
        this.info = info;
        const boardName = info.board ? info.board.name : `#${info.boardId}`;
        this.addLog('log.info', { board: boardName, fw: `${info.fwMajor}.${info.fwMinor}`, rev: info.boardRev });
        if (info.voltage !== null) this.addLog('log.battery', { volts: info.voltage.toFixed(2) });
      });
    },

    upload() {
      if (!image) return Promise.resolve();
      return this.run(async () => {
        this.progress = 0;
        const result = await boot.upload(image, {
          highSpeed: this.options.highSpeed,
          startAfter: this.options.startAfter,
          ignoreLowBattery: this.options.ignoreBattery,
          onProgress: (done, total) => {
            this.progress = Math.round((done / total) * 100);
          },
        });
        this.info = { ...result.id, board: result.board, voltage: result.voltage };
      });
    },

    startProgram() {
      return this.run(() => boot.startProgram());
    },

    resetRobot() {
      return this.run(() => link.pulseReset(100));
    },

    appendTerminal(bytes) {
      let text = '';
      for (const b of bytes) {
        if (b === 0x0d) continue;
        if (b === 0x0a || b === 0x09 || (b >= 0x20 && b < 0x7f)) text += String.fromCharCode(b);
        else if (b >= 0xa0) text += String.fromCharCode(b);
      }
      const parts = (this.terminalPending + text).split('\n');
      this.terminalPending = parts.pop();
      let out = '';
      for (const line of parts) {
        this.parseStatusLine(line);
        // RobotLoader graph packets such as <%(1,40,100,x)%> are noise in a plain terminal.
        if (this.hideDisplayData && /^\s*<%/.test(line)) continue;
        out += line + '\n';
      }
      if (out) this.terminal += out;
      if (this.terminal.length > TERMINAL_LIMIT) {
        this.terminal = this.terminal.slice(-TERMINAL_LIMIT / 2);
      }
      this.scrollTerminal();
    },

    scrollTerminal() {
      if (!this.autoScroll) return;
      this.$nextTick(() => {
        const el = this.$refs.terminal;
        if (el) el.scrollTop = el.scrollHeight;
      });
    },

    get terminalView() {
      const pending = this.hideDisplayData && /^\s*<%/.test(this.terminalPending) ? '' : this.terminalPending;
      return this.terminal + pending;
    },

    /** Pick up the status lines of the self test (tests 8 and c) for the live panel. */
    parseStatusLine(line) {
      const m = line.match(/(?:P|T): *(\d+) *\|VL: *(\d+) *\|VR: *(\d+) *\|(?:PL: *(\d+) *\|PR: *(\d+) *\|)?IL: *(\d+) *\|IR: *(\d+) *\|(?:DCL: *(-?\d+):(-?\d+) *\|DCR: *(-?\d+):(-?\d+) *\|)?UB: *([\d.]+)V/);
      if (!m) return;
      const num = (v) => (v === undefined ? null : parseInt(v, 10));
      this.live = {
        vl: num(m[2]),
        vr: num(m[3]),
        pl: m[4] !== undefined ? num(m[4]) : num(m[1]),
        pr: m[5] !== undefined ? num(m[5]) : num(m[1]),
        il: num(m[6]),
        ir: num(m[7]),
        dcl: m[8] !== undefined ? [num(m[8]), num(m[9])] : null,
        dcr: m[10] !== undefined ? [num(m[10]), num(m[11])] : null,
        ub: parseFloat(m[12]),
        time: new Date().toLocaleTimeString(this.lang),
      };
    },

    dutyText(pair) {
      if (!pair) return '–';
      if (pair[0] < 0) return this.t('live.noSignal');
      return pair[0] + ' : ' + pair[1];
    },

    dutyClass(pair) {
      if (!pair) return 'text-gray-400';
      if (pair[0] < 0) return 'text-red-600';
      const low = Math.min(pair[0], pair[1]);
      if (low >= 30) return 'text-teal-600';
      if (low >= 25) return 'text-amber-600';
      return 'text-red-600';
    },

    async sendTerminal() {
      if (!this.connected || this.busy) return;
      const line = this.terminalInput;
      this.terminalInput = '';
      const endings = { lf: '\n', crlf: '\r\n', cr: '\r' };
      // Local echo, the RP6 programs do not echo input back.
      if (this.terminal.length > 0 && !this.terminal.endsWith('\n')) this.terminal += '\n';
      this.terminal += '> ' + line + '\n';
      this.scrollTerminal();
      try {
        await link.writeText(line + (endings[this.options.lineEnding] || '\n'));
      } catch (err) {
        this.reportError(err);
      }
    },

    clearTerminal() {
      this.terminal = '';
      this.terminalPending = '';
      this.live = null;
    },

    get batteryText() {
      if (!this.info || this.info.voltage === null || this.info.voltage === undefined) return '–';
      return this.info.voltage.toFixed(2) + ' V';
    },

    get batteryLow() {
      return !!(this.info && this.info.board && this.info.voltage !== null && this.info.board.batteryWarning > 0 && this.info.voltage <= this.info.board.batteryWarning);
    },

    get groupedPrograms() {
      const groups = {};
      for (const p of this.programs) {
        (groups[p.group] ||= []).push(p);
      }
      return groups;
    },
  }));
});
