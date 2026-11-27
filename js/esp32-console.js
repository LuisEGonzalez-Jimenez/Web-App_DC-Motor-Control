import { LivePlotter } from './livePlotter.js';

class ESP32Console extends HTMLElement {
  constructor() {
    super();
    this.attachShadow({ mode: 'open' });

    this.device = null;
    this.server = null;
    this.txCharacteristic = null; // ESP32 -> browser (notify)
    this.rxCharacteristic = null; // browser -> ESP32 (write)

    this.isReading = false;
    this._lineBuffer = '';        // reassemble lines split across BLE packets
    this._decoder = new TextDecoder();

    // Stable handler references
    this._onConnectClick    = () => this.connect();
    this._onDisconnectClick = () => this.disconnect();
    this._onGattDisconnect  = () => this.handleDeviceUnplug();
    this._onNotify          = (e) => this.handleNotification(e);
    this._sendChain = Promise.resolve();   // serialize concurrent sends

    this.shadowRoot.innerHTML = `
      <style>
        :host { display: block; font-family: monospace; }
        button { margin: 2px; padding: 4px 10px; cursor: pointer; }
        button:disabled { cursor: not-allowed; opacity: 0.5; }
        #status { font-weight: bold; color: #888; margin-left: 6px; }
        #realtime_console {
          background: #111; color: #0f0; padding: 8px;
          height: 200px; overflow-y: auto; white-space: pre-wrap;
          border: 1px solid #333; margin-top: 8px;
        }
        #realtime_console .err {
          color: #ff5555;
          font-weight: bold;
        }
      </style>
      <h2>ESP32 BLE Monitor</h2>
      <button id="connectBtn">Connect</button>
      <button id="disconnectBtn" disabled>Disconnect</button>
      <div id="realtime_console"></div>
    `;

    // for saving live data to the csv
    this._recordedLines = [];
    this._currentSimType = 'live';
  }


  /* ---------- public API used by the rest of the app ---------- */

  get connected() {
    return !!(this.device && this.device.gatt &&
              this.device.gatt.connected && this.rxCharacteristic);
  }

  log(msg, isError = false) {
    if (!this.outputDiv) return;
    const entry = document.createElement('div');
    entry.textContent = msg;
    if (isError) entry.className = 'err';
    this.outputDiv.appendChild(entry);
    this.outputDiv.scrollTop = this.outputDiv.scrollHeight;
  }

  /**
   * Send a command to the ESP32.
   * Accepts a JSON string or a plain object.
   * Chunks into MTU-safe writes (20 B) and appends '\n'.
   * @returns {Promise<boolean>} true on success
   */
  async sendCommand(cmd) {
    if (!this.rxCharacteristic || !this.connected) {
      this.log('Not connected.', true);
      return false;
    }
    const text  = (typeof cmd === 'string') ? cmd : JSON.stringify(cmd);
    const bytes = new TextEncoder().encode(text + '\n');
    const CHUNK = 20;

    // to save data
    const parsedCmd = (typeof cmd === 'string') ? JSON.parse(cmd) : cmd;
    if (parsedCmd.interruptor === 'on') {
      const typeName = (parsedCmd.Type || 'live').toLowerCase(); // "step", "sine", or "pid"
      this._recordedLines = [
        'current_mA,w_rad_s,time_s,Vt,w_filt,current_filt,duty,e' // CSV header
      ];

      // Point window.simulationData to a lazy object
      const recordedRef = this._recordedLines;
      window.simulationData = {
        filename: `${typeName}_live.csv`,
        get content() {
          // Only builds the CSV string when the Save button is clicked
          return recordedRef.length > 1 ? recordedRef.join('\n') : '';
        }
      };
    }

    const run = async () => {
      try {
        for (let i = 0; i < bytes.length; i += CHUNK) {
          await this.rxCharacteristic.writeValue(bytes.slice(i, i + CHUNK));
        }
        this.log('>> ' + text);
        return true;
      } catch (err) {
        this.log('[WRITE ERROR] ' + err.message, true);
        return false;
      }
    };
    this._sendChain = this._sendChain.then(run, run);
    return this._sendChain;
  }

  /* ---------- lifecycle ---------- */

  connectedCallback() {
    this.connectBtn    = this.shadowRoot.getElementById('connectBtn');
    this.disconnectBtn = this.shadowRoot.getElementById('disconnectBtn');
    this.outputDiv     = this.shadowRoot.getElementById('realtime_console');
    this.statusSpan    = this.shadowRoot.getElementById('status');

    this.connectBtn.addEventListener('click', this._onConnectClick);
    this.disconnectBtn.addEventListener('click', this._onDisconnectClick);

    if (!navigator.bluetooth) {
      this.log('Error: Web Bluetooth not supported. Use Chrome or Edge.', true);
      this.connectBtn.disabled = true;
    }
  }

  disconnectedCallback() {
    this.connectBtn?.removeEventListener('click', this._onConnectClick);
    this.disconnectBtn?.removeEventListener('click', this._onDisconnectClick);
    this.disconnect().catch(() => {});
  }

  async connect() {
    if (this.device || this.isReading) return;
    this.connectBtn.disabled = true;

    try {
      this.device = await navigator.bluetooth.requestDevice({
        filters: [{ namePrefix: 'ESP32' }],
        optionalServices: ['6e400001-b5a3-f393-e0a9-e50e24dcca9e']
      });

      this.server = await this.device.gatt.connect();

      const service = await this.server.getPrimaryService(
        '6e400001-b5a3-f393-e0a9-e50e24dcca9e'
      );
      this.txCharacteristic = await service.getCharacteristic(
        '6e400003-b5a3-f393-e0a9-e50e24dcca9e' // notify: ESP32 -> us
      );
      this.rxCharacteristic = await service.getCharacteristic(
        '6e400002-b5a3-f393-e0a9-e50e24dcca9e' // write:  us -> ESP32
      );

      this.txCharacteristic.addEventListener(
        'characteristicvaluechanged', this._onNotify
      );
      await this.txCharacteristic.startNotifications();

      this.device.addEventListener('gattserverdisconnected', this._onGattDisconnect);
      this.isReading = true;

      this.log('[CONNECTED to ' + (this.device.name || 'ESP32') + ']');
      this._setStatus('connected', 'green');
      this.connectBtn.disabled    = true;
      this.disconnectBtn.disabled = false;

      this.dispatchEvent(new CustomEvent('connectionchange',
        { detail: { connected: true } }));

    } catch (err) {
      this.log('Error: ' + err.message, true);
      this._setStatus('disconnected', 'red');
      await this.disconnect();
    }
  }

  async disconnect() {
    if (!this.device && !this.isReading) return;
    this.isReading = false;

    if (this.txCharacteristic) {
      try {
        this.txCharacteristic.removeEventListener(
          'characteristicvaluechanged', this._onNotify);
      } catch (e) {}
      try { await this.txCharacteristic.stopNotifications(); } catch (e) {}
    }

    if (this.device) {
      try {
        this.device.removeEventListener(
          'gattserverdisconnected', this._onGattDisconnect);
      } catch (e) {}
      if (this.device.gatt.connected) {
        try { this.device.gatt.disconnect(); } catch (e) {}
      }
    }

    this.device = null;
    this.server = null;
    this.txCharacteristic = null;
    this.rxCharacteristic = null;
    this._lineBuffer = '';

    if (this.connectBtn) {
      this.connectBtn.disabled    = false;
      this.disconnectBtn.disabled = true;
    }
    this._setStatus('disconnected', 'red');

    this.dispatchEvent(new CustomEvent('connectionchange',
      { detail: { connected: false } }));
  }

  /* ---------- incoming data ---------- */

  /**
   * The ESP32 streams CSV batches (one sample per line) and occasional
   * "ERR:<reason>" messages when a command is rejected.
   */
  handleNotification(event) {
    this._lineBuffer += this._decoder.decode(event.target.value, { stream: true });

    const lines = this._lineBuffer.split('\n');
    this._lineBuffer = lines.pop(); // incomplete tail

    for (let line of lines) {
      line = line.replace(/\r$/, '').trim();
      if (!line) continue;

      // Display firmware error messages returned over BLE
      if (line.startsWith('ERR:')) {
        const reason = line.slice(4).trim();
        this.log('[ESP32 ERROR] ' + reason, true);
        console.error('[ESP32 ERROR]', reason);
        this.dispatchEvent(new CustomEvent('esp-error', { detail: { reason } }));
        continue;
      }

      const sample = this._parseSample(line);
      if (!sample) continue;

      // Save sample without printing to the console
      if (window.simulationData) {
        this._recordedLines.push(line);
      }

      this.dispatchEvent(new CustomEvent('sample', { detail: sample }));
    }
  }

  _parseSample(line) {
    const parts = line.split(',');
    if (parts.length < 8) return null;
    const nums = parts.slice(0, 8).map(Number);
    if (nums.some(isNaN)) return null;
    const [current, w, time_s, Vt, w_filt, current_filt, duty, e] = nums;
    return { current, w, time_s, Vt, w_filt, current_filt, duty, e };
  }

  handleDeviceUnplug() {
    this.log('[DEVICE DISCONNECTED]', true);
    this._setStatus('disconnected', 'red');
    this.disconnect().catch(() => {});
  }

  _setStatus(text, color) {
    if (this.statusSpan) {
      this.statusSpan.textContent = text;
      this.statusSpan.style.color = color;
    }

    // Update external status circle & text in the main DOM
    const svgPath = document.getElementById('statusCircleId');
    if (svgPath) {
      svgPath.setAttribute('fill', color); // 'green' on connect, 'red' on disconnect
    }

    const statusText = document.getElementById('statusTextId');
    if (statusText) {
      statusText.textContent = (text === 'connected') ? '  System On' : '  System Off';
    }
  }
}

customElements.define('esp32-console', ESP32Console);