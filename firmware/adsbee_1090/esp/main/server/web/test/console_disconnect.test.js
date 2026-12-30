// Checks the stat boxes of both web consoles after a disconnect: every box stays in its place without its last value,
// and the next device's values replace them. Runs the consoles' own connection code against a small stand-in for the
// page, a stand-in serial port and stand-in sockets. Runs in CI (web_ui_test job).
// Run: node --test firmware/adsbee_1090/esp/main/server/web/test/console_disconnect.test.js
'use strict';
const test = require('node:test');
const assert = require('node:assert');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const REPO = path.join(__dirname, '../../../../../../..');
const read = (p) => fs.readFileSync(path.join(REPO, p), 'utf8');
const CONSOLE_1090 = read('software/adsbee_1090_console/adsbee_1090_console.html');
const CONSOLE_1421 = read('software/adsbee_1421_console/adsbee_1421_console.html');
const SPEED = 10;   // the consoles' timers run this much faster
const DASH = '—';

const realSleep = (ms) => new Promise((res) => setTimeout(res, ms));

// Waits until fn() is true (at most 5 s).
async function until(fn, what) {
    for (let i = 0; i < 500; i++) {
        if (fn()) return;
        await realSleep(10);
    }
    assert.fail(`timed out waiting: ${what}`);
}

// ─── Stand-in page ───

class El {
    constructor(tag = 'div', id = '') {
        this.tag = tag; this.id = id; this.className = ''; this.childNodes = []; this.parentNode = null;
        this.attrs = {}; this.style = {}; this.title = ''; this.value = ''; this.listeners = {}; this._text = '';
        this.classList = {
            contains: (c) => this._classes().includes(c),
            add: (c) => { if (!this._classes().includes(c)) this.className = `${this.className} ${c}`.trim(); },
            remove: (c) => { this.className = this._classes().filter((x) => x !== c).join(' '); },
            toggle: (c, on) => (on ? this.classList.add(c) : this.classList.remove(c)),
        };
    }
    _classes() { return this.className.split(/\s+/).filter(Boolean); }
    get children() { return this.childNodes; }
    get textContent() { return this._text + this.childNodes.map((c) => c.textContent).join(''); }
    set textContent(t) { this.childNodes = []; this._text = String(t); }
    set innerHTML(html) {
        this.childNodes = []; this._text = '';
        let at = this;
        for (const [, close, tag, attrs, text] of html.matchAll(/<(\/?)(\w+)([^>]*)>|([^<]+)/g)) {
            if (text !== undefined) {
                if (text.trim()) at.appendChild(new El('#text'))._text = text.trim();
            } else if (close) at = at.parentNode;
            else {
                const el = at.appendChild(new El(tag));
                for (const [, k, v] of attrs.matchAll(/([\w-]+)="([^"]*)"/g)) {
                    if (k === 'class') el.className = v; else if (k === 'id') el.id = v; else el.attrs[k] = v;
                }
                at = el;
            }
        }
    }
    appendChild(el) { el.remove(); el.parentNode = this; this.childNodes.push(el); return el; }
    insertBefore(el, ref) {
        el.remove(); el.parentNode = this;
        const i = this.childNodes.indexOf(ref);
        this.childNodes.splice(i < 0 ? this.childNodes.length : i, 0, el);
        return el;
    }
    removeChild(el) {
        const i = this.childNodes.indexOf(el);
        assert.ok(i >= 0, 'removeChild: not a child');
        this.childNodes.splice(i, 1); el.parentNode = null;
        return el;
    }
    replaceChild(el, old) { this.insertBefore(el, old); this.removeChild(old); return old; }
    replaceWith(el) { this.parentNode.replaceChild(el, this); }
    remove() { this.parentNode?.removeChild(this); }
    setAttribute(k, v) { this.attrs[k] = String(v); }
    getAttribute(k) { return this.attrs[k] ?? null; }
    removeAttribute(k) { delete this.attrs[k]; }
    addEventListener(type, fn) { (this.listeners[type] ||= []).push(fn); }
    click() { for (const fn of this.listeners.click || []) fn({}); }
    focus() { }
    getBoundingClientRect() { return { width: 100 }; }
    all() { return this.childNodes.flatMap((c) => [c, ...c.all()]); }
    _matches(part) {
        return part.split(/(?=[.#])/).every((p) => (p[0] === '.' ? this._classes().includes(p.slice(1))
            : p[0] === '#' ? this.id === p.slice(1) : this.tag === p));
    }
    querySelectorAll(selector) {
        return this.all().filter((el) => selector.split(',').some((s) => {
            const parts = s.trim().split(/\s+/);
            if (!el._matches(parts.pop())) return false;
            let at = el.parentNode;
            for (const part of parts.reverse()) {
                while (at && !at._matches(part)) at = at.parentNode;
                if (!at) return false;
                at = at.parentNode;
            }
            return true;
        }));
    }
    querySelector(selector) { return this.querySelectorAll(selector)[0] || null; }
}

function makePage(ids) {
    const root = new El('body');
    for (const id of ids) root.appendChild(new El('div', id));
    return {
        root,
        hidden: false,
        createElement: (tag) => new El(tag),
        createElementNS: (_, tag) => new El(tag),
        getElementById: (id) => root.all().find((el) => el.id === id) || null,
        querySelectorAll: (s) => root.querySelectorAll(s),
        querySelector: (s) => root.querySelector(s),
    };
}

/** What a person sees: {box title: value}, with 'STATUS key' for the rows of the device status cards. */
function boxes(page) {
    const seen = {};
    const put = (k, v) => { assert.ok(!(k in seen), `two boxes "${k}"`); seen[k] = v; };
    for (const card of page.querySelectorAll('.metrics-card')) {
        put(card.querySelector('.metric-title').textContent, card.querySelector('.metric-value').textContent);
    }
    for (const card of page.querySelectorAll('.device-card')) {
        const title = card.querySelector('.device-status-title').textContent;
        for (const row of card.querySelectorAll('.status-item')) {
            put(`${title} ${row.querySelector('.status-key').textContent.replace(/:$/, '')}`,
                row.querySelector('.status-value').textContent);
        }
    }
    return seen;
}

/** Same boxes in the same order as before, all without a value, an empty graph and no old ID. */
function assertBlank(page, before, what) {
    const now = boxes(page);
    assert.deepStrictEqual(Object.keys(now), Object.keys(before), `${what}: the boxes stay`);
    for (const [k, v] of Object.entries(now)) assert.strictEqual(v, DASH, `${what}: "${k}" shows no old value`);
    for (const p of page.querySelectorAll('.sparkline path')) assert.ok(!p.attrs.d, `${what}: the graphs are empty`);
    for (const chip of page.querySelectorAll('.rid-chip')) assert.strictEqual(chip.textContent, DASH);
    for (const card of page.querySelectorAll('.metrics-card')) assert.strictEqual(card.title, '', `${what}: no old tip`);
    for (const card of page.querySelectorAll('.metrics-card, .device-card')) {
        assert.strictEqual(card.style.minWidth, '100px', `${what}: a box keeps its width`);
    }
}

// ─── Stand-in devices ───

// A serial port whose device answers with answer(command); null or '' is no answer.
class FakePort {
    constructor(answer) { this.answer = answer; }
    async open() {
        this.readable = new ReadableStream({ start: (c) => { this.controller = c; } });
        let buf = '';
        this.writable = new WritableStream({
            write: (bytes) => {
                buf += new TextDecoder().decode(bytes);
                for (let i; (i = buf.indexOf('\n')) >= 0; buf = buf.slice(i + 1)) {
                    const reply = this.answer(buf.slice(0, i).trim());
                    if (reply) this.controller.enqueue(new TextEncoder().encode(reply));
                }
            },
        });
    }
    async setSignals() { }
    async close() { this.readable = null; }
    pull() {
        this.readable = null;
        this.controller.error(new Error('The device has been lost.'));
    }
}

function makeSocketClass() {
    return class FakeWebSocket {
        static CONNECTING = 0; static OPEN = 1; static CLOSING = 2; static CLOSED = 3;
        static all = [];
        constructor(url) { this.url = url; this.readyState = 0; FakeWebSocket.all.push(this); }
        open() { this.readyState = 1; this.onopen?.({}); }
        report(...messages) { for (const m of messages) this.onmessage?.({ data: JSON.stringify(m) }); }
        end(code) {
            if (this.readyState === 3) return;
            this.readyState = 3;
            this.onclose?.({ code });
        }
        send() { }
        // As in a browser, the close event comes a little later.
        close(code) { if (this.readyState < 2) { this.readyState = 2; setTimeout(() => this.end(code), 5); } }
        static metrics() { return this.all.filter((s) => /\/metrics$/.test(s.url)).at(-1); }
    };
}

// ─── The consoles' code ───

/** The source of the page's own declarations of these names. */
function pick(html, names) {
    const lines = html.split('\n');
    return names.map((name) => {
        const start = lines.findIndex((l) => new RegExp(`^ *(class|const|function) ${name}\\b`).test(l));
        if (start < 0) return '';     // a name the page lacks fails where it is used
        const indent = /^ */.exec(lines[start])[0];
        let end = start;
        // A block ends at its closing bracket, any other declaration at its semicolon.
        const last = /[{[]$/.test(lines[start]) ? new RegExp(`^${indent}[}\\]]`) : /;( *\/\/.*)?$/;
        while (!last.test(lines[end])) end++;
        return lines.slice(start, end + 1).join('\n');
    }).join('\n');
}

const quiet = () => ({ stop() { }, check() { }, reset() { }, sync() { }, clear() { }, leave() { } });

function runConsole(html, names, ids, globals) {
    const page = makePage(ids);
    const frames = new Set();
    const fast = (set) => (fn, ms, ...args) => set(fn, (ms || 0) / SPEED, ...args);
    const context = vm.createContext({
        document: page, navigator: {}, performance, TextEncoder, TextDecoder, Event, console: { log() { }, error: console.error },
        ReadableStream, WritableStream, setTimeout: fast(setTimeout), setInterval: (...args) => fast(setInterval)(...args).unref(), clearTimeout, clearInterval,
        requestAnimationFrame: (fn) => { frames.add(fn); return fn; }, cancelAnimationFrame: (fn) => frames.delete(fn),
        localStorage: { getItem: () => null, setItem() { } }, terminal: '',
        firmwareCheck: null, liveMap: null, acTable: null, settingsTab: quiet(), weatherSource: quiet(), mapWeather: quiet(),
        healthPanel: { show() { } }, setWeatherHint() { }, stopMapTimers() { }, focusTerminal() { },
        Fisb: { isUplinkLine: () => false }, aircraftStore: { aircraft: new Map(), clearAll() { this.aircraft.clear(); } },
        ...globals,
    });
    vm.runInContext(`function appendToTerminal(text) { terminal += text; }
        ${pick(html, names)}
        const serial = new SerialManager();
        const atQueue = new AtQueue();
        ${html === CONSOLE_1090 ? `let consoleWebSocket = null, metricsWebSocket = null, aircraftWebSocket = null;
            let latestGNSSStatus = null;
            this.api = { serial, connectionManager, metrics: () => metricsWebSocket };`
        : 'this.api = { serial, statsPanel, connectionUI };'}`, context);
    return {
        page, context, ...context.api, boxes: () => boxes(page),
        drawFrame: () => { const now = [...frames]; frames.clear(); now.forEach((fn) => fn()); },
    };
}

const SERIAL_NAMES = ['SerialManager', 'LineSink', 'AtQueue', 'lineRouter'];

// ─── ADSBee 1090 console ───

const NOTES = 4;    // texts that say what is only available over the network, one with the device status

function device1090(command) {
    if (command === 'AT+UPTIME?') return 'UPTIME=5025\r\n';
    if (command === 'AT+DEVICE_INFO?') return 'Part Code: 000000000A-20250101-000001\r\nRP2040 Firmware Version: 1.0.0\r\n';
    if (command === 'AT+GNSS_FIX?') return 'GNSS_FIX=1,40.0,-105.0,5280,0.0,0.0,11,12:34:56,1\r\n';
    if (command === 'AT+FEED?') {
        return 'FEED=0(INDEX),feed.example.com(URI),30004(PORT),1(ACTIVE),BEAST(PROTOCOL),0000000000000001(RECEIVER_ID)\r\n' +
            'FEED=1(INDEX),(URI),0(PORT),0(ACTIVE),NONE(PROTOCOL),0000000000000001(RECEIVER_ID)\r\n';
    }
    return 'OK\r\n';
}

// The two messages of one report over the /metrics socket.
const REPORT = [{
    aircraft_dictionary_metrics: { demods_1090: 1400, num_uat_aircraft: 5, corrected_frames: { one_bit: 21, rejected: 4 } },
    server_metrics: { feed_uri: ['feed.example.com', 'data.example.net'], feed_mps: [240, 238] },
    feed_receiver_id: ['0000000000000001', '0000000000000001'],
}, {
    device_status: { rp2040: { uptime_ms: 5025000, noise_floor_dbm: -88, noise_floor_mv: 612 }, esp32: { temperature_deg_c: 41 } },
}];
// A device with other firmware: no UAT count, no noise floor, one feed in another slot.
const OTHER_REPORT = [{
    aircraft_dictionary_metrics: { demods_1090: 77 },
    server_metrics: { feed_uri: ['', 'feed.example.com'], feed_mps: [0, 12] },
}, { device_status: { rp2040: { uptime_ms: 61000 } } }];
const OTHER_BOXES = { demods_1090: '77 msg/s', 'feed.example.com#1': '12 msg/s', 'RP2040 Uptime': '61s' };

function open1090() {
    const WebSocket = makeSocketClass();
    const Other = class { pause() { } resume() { } close() { } disconnect() { } getState() { return 'OPEN'; } };
    const c = runConsole(CONSOLE_1090, [...SERIAL_NAMES, 'NO_VALUE', 'METRICS_SILENT_MS', 'METRIC_UNITS',
        'SparklineChart', 'UNCORRECTED_KINDS', 'keepWidth', 'receiverMetricCards', 'MetricCard', 'MetricsWebSocket', 'FEED_ID_RE',
        'RECEIVER_ID_RE', 'FEED_UUID_TIP', 'RECEIVER_ID_TIP', 'receiverIdUuid', 'receiverIdChip', 'ridEl',
        'atSplitArgs', 'atStripAnnotation', 'serialStatus', 'connectionManager'],
    ['receiver-metrics-container', 'feed-metrics-container', 'feed-count', 'add-feed-btn', 'device-status-cards-container'], {
        WebSocket, SERIAL_BAUD: 115200, LINE_SINK_IDLE_MS: 50, NET_FAIL_HINT_MS: 5000, NET_DROP_HINT_MS: 30000,
        LAST_HOST_KEY: 'h', LAST_MODE_KEY: 'm', WS_CONFIG: {}, FeedEditor: { open() { } },
        labelToHostname: () => null, normalizeHost: (h) => h, devicePageUrl: () => null,
        ConsoleWebSocket: Other, Settings1090Transport: Other,
    });
    // What tabController does on the Console tab.
    vm.runInContext(`tabController = { active: 'console', gen: 0, mapStreamEngaged: false,
        onConnected() { if (connectionManager.mode === 'serial') serialStatus.start(); } };`, c.context);
    const el = () => new El();
    const cm = c.connectionManager;
    cm.els = { dot: el(), btn: el(), modeSel: el(), hostInput: el(), scanBtn: el(), pageLink: el(), hint: el(), hintText: el(), hintBtn: el() };
    c.serial.onDisconnect = () => cm._onSerialLost();
    return Object.assign(c, {
        socket: () => WebSocket.metrics(),
        network(report) {
            cm.els.modeSel.value = 'network';
            cm.els.hostInput.value = 'adsbee.local';
            cm.connect();
            WebSocket.metrics().open();
            if (report) WebSocket.metrics().report(...report);
        },
        async usb() {
            c.port = cm.rememberedPort = new FakePort(device1090);
            cm.els.modeSel.value = 'serial';
            await cm.connect();
            await until(() => 'feed.example.com#0' in c.boxes() && c.boxes()['GNSS Satellites'] === '11', 'the USB boxes');
        },
        notes: () => c.page.querySelectorAll('.metrics-unavailable').length,
    });
}

async function networkFilled() {
    const c = open1090();
    c.network(REPORT);
    await realSleep(5);
    c.socket().report(...REPORT);    // a graph needs two points
    c.drawFrame();
    const before = c.boxes();
    assert.deepStrictEqual(before, {
        demods_1090: '1400 msg/s', num_uat_aircraft: '5 aircraft', corrected_frames: '21 msg/s',
        noise_floor: '-88 dBm (612 mV)', 'feed.example.com#0': '240 msg/s', 'data.example.net#1': '238 msg/s',
        'RP2040 Uptime': '5025s', 'RP2040 Noise Floor': '-88 dBm (612 mV)', 'ESP32 Temperature': '41°C',
    });
    assert.ok(c.page.querySelectorAll('.sparkline path').every((p) => p.attrs.d), 'every graph is drawn');
    return { c, before };
}

const serialBoxes = (c) => Object.fromEntries(Object.entries(c.boxes()).sort());

test('1090 network: Disconnect keeps every box, the next device fills only its own', async () => {
    const { c, before } = await networkFilled();
    await c.connectionManager.disconnect();
    c.drawFrame();
    assertBlank(c.page, before, 'Disconnect');
    assert.strictEqual(c.page.getElementById('feed-count').textContent, `Feeds: ${DASH}`);
    c.network();
    assertBlank(c.page, before, 'connected, nothing reported yet');
    await realSleep(20);    // the old socket's close event comes now
    c.socket().report(...OTHER_REPORT);
    assert.deepStrictEqual(c.boxes(), OTHER_BOXES);
    await realSleep(20);
    assert.deepStrictEqual(c.boxes(), OTHER_BOXES, 'nothing of the old connection touches the new boxes');
    await c.connectionManager.disconnect();
    c.network(REPORT);
    assert.deepStrictEqual(c.boxes(), before, 'the first device again, in the same order');
});

test('1090 network: a closed link keeps every box, and they fill again when the device is back', async () => {
    const { c, before } = await networkFilled();
    const lost = c.socket();
    lost.end(1006);
    c.drawFrame();
    assertBlank(c.page, before, 'link closed');
    await until(() => c.socket() !== lost, 'the retry');
    c.socket().open();
    c.socket().report(...REPORT);
    assert.deepStrictEqual(c.boxes(), before);
    await c.connectionManager.disconnect();
    assertBlank(c.page, before, 'Disconnect after the retry');
});

test('1090 network: a link that only goes silent keeps every box', async () => {
    const { c, before } = await networkFilled();
    await until(() => c.boxes().noise_floor === DASH, 'the silent link');
    c.drawFrame();
    assertBlank(c.page, before, 'silent link');
    c.socket().report(...OTHER_REPORT);
    assert.deepStrictEqual(c.boxes(), OTHER_BOXES);
});

test('1090 network, then USB: the network boxes go, the USB boxes and notes appear as on a first connect', async () => {
    const fresh = open1090();
    await fresh.usb();
    assert.strictEqual(fresh.notes(), NOTES - 1);
    const { c } = await networkFilled();
    await c.connectionManager.disconnect();
    await c.usb();
    await until(() => JSON.stringify(serialBoxes(c)) === JSON.stringify(serialBoxes(fresh)), 'the same boxes as on a first connect')
        .catch(() => assert.deepStrictEqual(serialBoxes(c), serialBoxes(fresh)));
    assert.strictEqual(c.notes(), NOTES - 1);
    await realSleep(50);
    assert.ok(!Object.values(c.boxes()).includes(DASH), 'the network connection\'s end does not blank the USB boxes');
    await c.connectionManager.disconnect();
    c.network(REPORT);
    assert.strictEqual(c.notes(), 0);
    assert.strictEqual(c.boxes().noise_floor, '-88 dBm (612 mV)');
    assert.ok(!('GNSS Satellites' in c.boxes()));
});

for (const [how, end] of [
    ['Disconnect', (c) => c.connectionManager.disconnect()],
    ['USB pulled', async (c) => { c.port.pull(); await until(() => c.connectionManager.state === 'disconnected', 'the loss'); }],
]) {
    test(`1090 USB: ${how} keeps every box and note, and they fill again`, async () => {
        const c = open1090();
        await c.usb();
        const before = c.boxes();
        await end(c);
        assertBlank(c.page, before, how);
        assert.strictEqual(c.notes(), NOTES - 1);
        await c.usb();
        await until(() => !Object.values(c.boxes()).includes(DASH), 'the values');
        assert.deepStrictEqual(serialBoxes(c), Object.fromEntries(Object.entries(before).sort()));
    });
}

// ─── ADSBee 1421 console ───

const MODULE_A = {
    'AT+BAUD_RATE?': 'BAUD_RATE=CONSOLE,1000000\r\n',
    'AT+RX_STATS?': 'RX_STATS=pkt_rx=18342,crc_error=412,fifo_full=3\r\n',
    'AT+UPTIME?': 'UPTIME=5025\r\n',
    'AT+DEVICE_INFO?': 'Part Code: 000000000A-20250101-000001\r\nCC1314R10 Firmware Version: 1.0.0\r\nCC1314R10 Firmware Build: today\r\n',
};
const BOXES_A = {
    num_aircraft: '0 aircraft', uptime: '01:23:45', pkt_rx: '18342', crc_error: '412', fifo_full: '3',
    'CC1314R10 Part Code': '000000000A-20250101-000001', 'CC1314R10 Firmware': '1.0.0', 'CC1314R10 Build': 'today',
};
// Other firmware: fewer counts, no AT+UPTIME?.
const MODULE_B = {
    'AT+BAUD_RATE?': 'BAUD_RATE=CONSOLE,1000000\r\n',
    'AT+RX_STATS?': 'RX_STATS=pkt_rx=77,crc_error=2\r\n',
    'AT+UPTIME?': 'ERROR: unknown command\r\n',
    'AT+DEVICE_INFO?': 'Part Code: 000000000B-20250101-000002\r\nCC1314R10 Firmware Version: 0.9.0\r\n',
};
const BOXES_B = {
    num_aircraft: '0 aircraft', pkt_rx: '77', crc_error: '2',
    'CC1314R10 Part Code': '000000000B-20250101-000002', 'CC1314R10 Firmware': '0.9.0',
};

async function open1421() {
    const c = runConsole(CONSOLE_1421, [...SERIAL_NAMES, 'NO_VALUE', 'keepWidth', 'statsPanel', 'deviceInfoCard', 'clearDeviceValues',
        'connectionUI', 'sleep'],
    ['stats-cards', 'stats-refresh-btn', 'stats-updated', 'device-status-cards-container'], {
        HOST_BAUD: 1000000, PROBE_ATTEMPTS: 3, SIGNALS_RUN: {}, LINE_SINK_IDLE_MS: 50, isConsoleBaud: Number.isInteger,
        flashController: { active: false, invalidateVerification() { } },
    });
    vm.runInContext(`tabController = { active: 'console', gen: 0, mapStreamEngaged: false, notice: appendToTerminal,
        onConnected() { deviceInfoCard.query(); statsPanel.queryUptime(); } };`, c.context);
    c.connectionUI.btn = new El();
    c.connectionUI.dot = new El();
    c.serial.onDisconnect = () => c.connectionUI.onLost();
    c.statsPanel.init();
    const shows = (want) => until(() => JSON.stringify(serialBoxes(c)) === JSON.stringify(Object.fromEntries(Object.entries(want).sort())),
        'the boxes').catch(() => assert.deepStrictEqual(c.boxes(), want));
    Object.assign(c, {
        module: MODULE_A,
        refresh: () => c.page.getElementById('stats-refresh-btn').click(),
        async connect() {
            c.port = c.connectionUI.rememberedPort = new FakePort((command) => c.module && (c.module[command] ?? 'OK\r\n'));
            await c.connectionUI.connect();
        },
        shows,
    });
    await c.connect();
    c.refresh();
    await shows(BOXES_A);
    return c;
}

for (const [how, end] of [
    ['Disconnect', (c) => c.connectionUI.disconnect()],
    ['USB pulled', async (c) => { c.port.pull(); await until(() => !c.serial.connected, 'the loss'); }],
    ['module taken off, then Refresh', async (c) => {
        c.module = null;
        c.refresh();
        await until(() => c.boxes().pkt_rx === DASH, 'the link check');
    }],
]) {
    test(`1421: ${how} keeps every box, another module fills only its own`, async () => {
        const c = await open1421();
        const before = c.boxes();
        await end(c);
        assertBlank(c.page, before, how);
        assert.strictEqual(c.page.getElementById('stats-updated').style.visibility, 'hidden');
        await realSleep(250);     // the aircraft count's timer runs meanwhile
        assertBlank(c.page, before, `${how}, a while later`);
        c.module = MODULE_B;
        if (!c.serial.connected) await c.connect();
        c.refresh();
        await c.shows(BOXES_B);
        c.module = MODULE_A;
        c.refresh();
        await c.shows(BOXES_A);
        for (const card of c.page.querySelectorAll('.metrics-card, .device-card')) assert.ok(!card.style.minWidth);
        assert.ok(!c.page.getElementById('stats-updated').style.visibility);
    });
}

test('1421: connecting without a module keeps the boxes empty', async () => {
    const c = await open1421();
    const before = c.boxes();
    await c.connectionUI.disconnect();
    c.module = null;
    await c.connect();
    await realSleep(100);
    assertBlank(c.page, before, 'no module');
});

test('1421: counts the module cannot read now (1090 MHz radio off) show no value, the rest stays', async () => {
    const c = await open1421();
    c.module = { ...MODULE_A, 'AT+RX_STATS?': 'ERROR: LR2021 interface disabled\r\n' };
    c.refresh();
    await c.shows({ ...BOXES_A, pkt_rx: DASH, crc_error: DASH, fifo_full: DASH });
});
