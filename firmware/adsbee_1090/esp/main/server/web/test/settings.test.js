// Tests for the settings GUI engine in settings.js against a scripted AT transport. These are run
// locally when changing settings.js; CI only runs settings_drift.test.js.
// Run: node --test firmware/adsbee_1090/esp/main/server/web/test/settings.test.js
'use strict';
const test = require('node:test');
const assert = require('node:assert');

// ── Minimal DOM: just what SettingsEngine touches ──
class FakeElement {
    constructor(doc, tag) {
        this.doc = doc; this.tagName = tag.toUpperCase(); this.children = []; this.listeners = {};
        this.dataset = {}; this.style = {}; this.textContent = ''; this.value = ''; this.checked = false;
        this.disabled = false; this._id = ''; this._classes = new Set();
        const self = this;
        this.classList = {
            add: (c) => self._classes.add(c),
            toggle: (c, on) => { if (on === undefined ? !self._classes.has(c) : on) self._classes.add(c); else self._classes.delete(c); },
            contains: (c) => self._classes.has(c),
        };
    }
    get id() { return this._id; }
    set id(v) { this._id = v; this.doc.byId.set(v, this); }
    get className() { return [...this._classes].join(' '); }
    set className(v) { this._classes = new Set(v.split(/\s+/).filter(Boolean)); }
    appendChild(c) { this.children.push(c); return c; }
    addEventListener(t, f) { (this.listeners[t] ||= []).push(f); }
    querySelectorAll(sel) {
        const out = [];
        const walk = (el) => { for (const c of el.children) { if (c.tagName === 'INPUT' && (sel === 'input' || c.type === 'checkbox')) out.push(c); walk(c); } };
        walk(this);
        return out;
    }
}
class FakeDocument {
    constructor() { this.byId = new Map(); }
    createElement(tag) { return new FakeElement(this, tag); }
    createTextNode(t) { return new FakeElement(this, '#text'); }
    getElementById(id) { return this.byId.get(id) || null; }
}

global.document = new FakeDocument();
global.confirm = () => true;
const { SettingsEngine, SETTINGS_SCHEMA_1090, parseIPv6 } = require('../settings.js');

// The AT+SETTINGS?JSON line from an ADSBee 1090 running 0.9.1-rc9, plus ETHERNET_IP and WIFI_STA_IP (0.9.1-rc12):
// IPv4 mode and five addresses, then IPv6 mode, addr/prefix and three addresses; and BLE_OUTPUT (0.10.0-rc2).
const DUMP = 'SETTINGS={"ASTERIX_SAC_SIC":[0,0],"AUTO_UPDATE":[0],"BAUD_RATE":[115207,9600],"BAROMETER":[0,1013.25],"BIAS_TEE_ENABLE":[0,0],"BLE_OUTPUT":["OFF","OFF"],"ETHERNET":[1],"ETHERNET_IP":["STATIC","192.168.1.50","255.255.255.0","192.168.1.1","1.1.1.1","",' +
    '"STATIC","2001:db8:1::50/64","fe80::1","2001:4860:4860::8888",""],"ESP32_ENABLE":[1],' +
    '"FEED_ENABLE":[1],"FILTER_ALTITUDE_FT":["OFF",0,10000],"FILTER_DISTANCE_NM":[0,100.0],"GDL90_TARGET":["BROADCAST"],"GDL90_INTERVAL":[1000],"SWARM":[0,"https://adsbee.aero",""],"GNSS":[0,"NONE",0],"HOSTNAME":["test-bee"],"IP_MODE":["DUAL"],"LED_ENABLE":[1],"LOG_LEVEL":["WARNINGS"],' +
    '"MAVLINK_ID":[1,156],"NTP_SERVER":["pool.ntp.org"],"PROTOCOL_OUT":["NONE","NONE","NONE"],"REMOTE_ID":[0,7,"0x00"],' +
    '"REMOTE_ID_TX":[0,7,"",1,2,"","0x0000"],"RX_ENABLE":[1,1],' +
    '"RX_POSITION":["LOWEST","OK",37.000000,-122.000000,-50,125,317.7,74,"000000"],"SUBG_ENABLE":["1"],"SUBG_MODE":["ADSL_RX_868_2"],' +
    '"TL_OFFSET":[600,"-104 dBm"],"WATCHDOG":[10],"WIFI_AP":[0,"test-bee","yummyflowers",1],"WIFI_STA":[0,""],' +
    '"WIFI_STA_IP":["DHCP","","","","","","AUTO","","","",""],' +
    '"WIFI_STA_NETWORK":["office",""]}';

// Scripted transport: handler(cmd, opts, n) returns body lines or throws; records every command.
function makeTransport(handler) {
    const t = { sent: [], counts: {} };
    t.sendCommand = async (cmd, opts) => {
        t.sent.push(cmd);
        t.counts[cmd] = (t.counts[cmd] || 0) + 1;
        return handler(cmd, opts, t.counts[cmd]);
    };
    return t;
}

function makeEngine(transport, bulk = true) {
    global.document = new FakeDocument();
    const mk = (tag) => document.createElement(tag);
    const engine = new SettingsEngine({
        schema: SETTINGS_SCHEMA_1090,
        transport,
        bulkQuery: bulk ? { command: 'AT+SETTINGS?JSON', expect: /^SETTINGS=/, timeoutMs: 50 } : undefined,
        formEl: mk('div'), statusEl: mk('span'), saveBtn: mk('button'), refreshBtn: mk('button'),
    });
    engine.render();
    return engine;
}

const input = (cmd, field) => document.getElementById(`settings-input-${cmd}-${field}`);
const timeout = (cmd) => { throw new Error(`Timeout waiting for response to ${cmd}.`); };

test('every GUI setting is in the dump and loads from one command', async () => {
    const json = JSON.parse(DUMP.slice('SETTINGS='.length));
    for (const entry of SETTINGS_SCHEMA_1090) assert.ok(entry.cmd in json, `${entry.cmd} missing from AT+SETTINGS?JSON`);

    const t = makeTransport((cmd) => {
        if (cmd === 'AT+SETTINGS?JSON') return [DUMP];
        throw new Error(`unexpected ${cmd}`);
    });

    const engine = makeEngine(t);
    await engine.refresh();
    assert.deepStrictEqual(t.sent, ['AT+SETTINGS?JSON']);
    assert.strictEqual(engine.statusEl.textContent, 'Settings loaded.');
    for (const entry of SETTINGS_SCHEMA_1090) assert.strictEqual(engine.readOk[entry.cmd], true, entry.cmd);

    assert.strictEqual(input('HOSTNAME', 'hostname').value, 'test-bee');
    assert.strictEqual(input('BAUD_RATE', 'COMMS_UART').value, '115207');
    assert.strictEqual(input('WIFI_AP', 'pwd').value, 'yummyflowers');
    assert.strictEqual(input('WIFI_AP', 'channel').value, '1');
    assert.strictEqual(input('WIFI_STA', 'pwd').value, '');  // write-only, never shown
    assert.strictEqual(input('WIFI_STA_NETWORK', 'ssid2').value, 'office');
    assert.strictEqual(input('WIFI_STA_NETWORK', 'ssid3').value, '');
    assert.strictEqual(input('SUBG_ENABLE', 'state').value, '1');
    assert.strictEqual(input('SUBG_MODE', 'mode').value, 'ADSL_RX_868_2');
    assert.strictEqual(input('LOG_LEVEL', 'level').value, 'WARNINGS');
    assert.strictEqual(input('RX_POSITION', 'source').value, 'LOWEST');
    assert.strictEqual(input('RX_POSITION', 'heading').value, '317.7');
    assert.strictEqual(input('REMOTE_ID_TX', 'ua_type').value, '2');
    assert.strictEqual(input('TL_OFFSET', 'dbm').textContent, '-104 dBm');
    assert.strictEqual(input('RX_ENABLE', 'subg').checked, true);
    assert.strictEqual(engine.dirtyEntries().length, 0);
});

test('BMP280/BME280 settings are grouped with a live readout and preserve empty fields', () => {
    const entry = SETTINGS_SCHEMA_1090.find(e => e.cmd === 'BAROMETER');
    assert.ok(entry);
    assert.strictEqual(entry.label, 'Baro sensor');
    assert.strictEqual(entry.group, 'Barometer');
    assert.deepStrictEqual(entry.parse(['BAROMETER=1,1013.25']), {
        enabled: true, reference_hpa: 1013.25, live: 'Waiting for live sensor data',
    });
    assert.deepStrictEqual(entry.build({ enabled: true, reference_hpa: 1013.25 }), ['AT+BAROMETER=1,1013.25']);
    assert.deepStrictEqual(entry.fields.map(f => f.type), ['bool', 'float', 'display']);
});

test('GDL90 target saves a valid EFB address and restores broadcast when cleared', async () => {
    let target = 'BROADCAST';
    const t = makeTransport(cmd => {
        if (cmd === 'AT+SETTINGS?JSON') return [DUMP.replace('"GDL90_TARGET":["BROADCAST"]', `"GDL90_TARGET":["${target}"]`)];
        if (cmd.startsWith('AT+GDL90_TARGET=')) { target = cmd.split('=')[1]; return []; }
        if (cmd === 'AT+SETTINGS=SAVE') return [];
        throw new Error(`unexpected ${cmd}`);
    });
    const engine = makeEngine(t);
    await engine.refresh();
    assert.strictEqual(input('GDL90_TARGET', 'ip').value, '');

    input('GDL90_TARGET', 'ip').value = '192.168.4.2';
    await engine.save();
    assert.deepStrictEqual(t.sent.slice(1, 3), ['AT+GDL90_TARGET=192.168.4.2', 'AT+SETTINGS=SAVE']);
    assert.strictEqual(input('GDL90_TARGET', 'ip').value, '192.168.4.2');

    input('GDL90_TARGET', 'ip').value = '192.168.4.999';
    const before = t.sent.length;
    await engine.save();
    assert.strictEqual(t.sent.length, before);
    assert.match(document.getElementById('settings-error-GDL90_TARGET-ip').textContent, /address/);

    input('GDL90_TARGET', 'ip').value = '';
    await engine.save();
    assert.deepStrictEqual(t.sent.slice(before, before + 2), ['AT+GDL90_TARGET=BROADCAST', 'AT+SETTINGS=SAVE']);
    assert.strictEqual(input('GDL90_TARGET', 'ip').value, '');
});

test('GDL90 target can load from an individual query on older firmware', async () => {
    const entry = SETTINGS_SCHEMA_1090.find(e => e.cmd === 'GDL90_TARGET');
    assert.deepStrictEqual(entry.parse(['GDL90_TARGET=192.168.4.2']), { ip: '192.168.4.2' });
    assert.deepStrictEqual(entry.parse(['GDL90_TARGET=BROADCAST']), { ip: '' });
    assert.strictEqual(entry.parse(['GDL90_TARGET=']), null);
});

test('GDL90 WiFi interval saves seconds as milliseconds and rejects invalid steps', async () => {
    let ms = 1000;
    const t = makeTransport(cmd => {
        if (cmd === 'AT+SETTINGS?JSON') return [DUMP.replace('"GDL90_INTERVAL":[1000]', `"GDL90_INTERVAL":[${ms}]`)];
        if (cmd.startsWith('AT+GDL90_INTERVAL=')) { ms = Number(cmd.split('=')[1]); return []; }
        if (cmd === 'AT+SETTINGS=SAVE') return [];
        throw new Error(`unexpected ${cmd}`);
    });
    const engine = makeEngine(t);
    await engine.refresh();
    assert.strictEqual(input('GDL90_INTERVAL', 'seconds').value, '1');
    input('GDL90_INTERVAL', 'seconds').value = '0.1';
    await engine.save();
    assert.deepStrictEqual(t.sent.slice(1, 3), ['AT+GDL90_INTERVAL=100', 'AT+SETTINGS=SAVE']);
    input('GDL90_INTERVAL', 'seconds').value = '0.15';
    const before = t.sent.length;
    await engine.save();
    assert.strictEqual(t.sent.length, before);
    assert.match(document.getElementById('settings-error-GDL90_INTERVAL-seconds').textContent, /0.1 second steps/);
});

test('a dump cut short is retried instead of falling back to per-setting queries', async () => {
    const t = makeTransport((cmd, opts, n) => {
        if (cmd !== 'AT+SETTINGS?JSON') throw new Error(`unexpected ${cmd}`);
        if (n === 1) return [DUMP.slice(0, DUMP.indexOf('"WIFI_STA"'))];  // tail lost on the console
        if (n === 2) timeout(cmd);                                       // OK lost
        return [DUMP];
    });
    const engine = makeEngine(t);
    await engine.refresh();
    assert.deepStrictEqual(t.sent, ['AT+SETTINGS?JSON', 'AT+SETTINGS?JSON', 'AT+SETTINGS?JSON']);
    assert.strictEqual(engine.statusEl.textContent, 'Settings loaded.');
});

test('a dump broken up by an interleaved log line is retried', async () => {
    const cut = DUMP.indexOf('"RX_ENABLE"');
    const t = makeTransport((cmd, opts, n) => n === 1
        ? [DUMP.slice(0, cut) + 'SPICoprocessor::SPIWaitForAck: [ESP32] Timed out while waiting for ack.']
        : [DUMP]);
    const engine = makeEngine(t);
    await engine.refresh();
    assert.strictEqual(t.sent.length, 2);
    assert.strictEqual(engine.statusEl.textContent, 'Settings loaded.');
});

test('when every dump attempt fails, reports it without querying settings one by one', async () => {
    const t = makeTransport((cmd) => timeout(cmd));
    const engine = makeEngine(t);
    await engine.refresh();
    assert.deepStrictEqual(t.sent, ['AT+SETTINGS?JSON', 'AT+SETTINGS?JSON', 'AT+SETTINGS?JSON']);
    assert.match(engine.statusEl.textContent, /^Could not read settings: Timeout/);
    for (const entry of SETTINGS_SCHEMA_1090) assert.strictEqual(engine.readOk[entry.cmd], false, entry.cmd);
    assert.strictEqual(input('HOSTNAME', 'hostname').disabled, true);
});

test('firmware that answers the dump with ERROR falls back to per-setting queries', async () => {
    const t = makeTransport((cmd) => {
        if (cmd === 'AT+SETTINGS?JSON') throw new Error('ERROR Invalid argument JSON.');
        if (cmd === 'AT+HOSTNAME?') return ['HOSTNAME=old-bee'];
        timeout(cmd);
    });
    const engine = makeEngine(t);
    await engine.refresh();
    assert.strictEqual(t.counts['AT+SETTINGS?JSON'], 1);
    assert.strictEqual(t.sent.length, 1 + SETTINGS_SCHEMA_1090.length);
    assert.strictEqual(input('HOSTNAME', 'hostname').value, 'old-bee');
    assert.strictEqual(engine.readOk.HOSTNAME, true);
    assert.strictEqual(engine.readOk.WIFI_AP, false);
});

test('entries missing from an older dump are queried individually', async () => {
    const json = JSON.parse(DUMP.slice('SETTINGS='.length));
    delete json.FEED_ENABLE;
    const t = makeTransport((cmd) => {
        if (cmd === 'AT+SETTINGS?JSON') return ['SETTINGS=' + JSON.stringify(json)];
        if (cmd === 'AT+FEED_ENABLE?') return ['FEED_ENABLE=0'];
        throw new Error(`unexpected ${cmd}`);
    });
    const engine = makeEngine(t);
    await engine.refresh();
    assert.deepStrictEqual(t.sent, ['AT+SETTINGS?JSON', 'AT+FEED_ENABLE?']);
    assert.strictEqual(input('FEED_ENABLE', 'en').checked, false);
    assert.strictEqual(engine.statusEl.textContent, 'Settings loaded.');
});

test('a save writes the changed setting, persists, and re-reads through the dump', async () => {
    let dump = DUMP;
    const t = makeTransport((cmd) => {
        if (cmd === 'AT+SETTINGS?JSON') return [dump];
        if (cmd === 'AT+HOSTNAME=new-bee') { dump = dump.replace('["test-bee"]', '["new-bee"]'); return []; }
        if (cmd === 'AT+SETTINGS=SAVE') return [];
        throw new Error(`unexpected ${cmd}`);
    });
    const engine = makeEngine(t);
    await engine.refresh();
    input('HOSTNAME', 'hostname').value = 'new-bee';
    assert.strictEqual(engine.dirtyEntries().length, 1);
    await engine.save();
    assert.deepStrictEqual(t.sent, ['AT+SETTINGS?JSON', 'AT+HOSTNAME=new-bee', 'AT+SETTINGS=SAVE', 'AT+SETTINGS?JSON']);
    assert.strictEqual(engine.deviceValues.HOSTNAME.hostname, 'new-bee');
    assert.strictEqual(engine.dirtyEntries().length, 0);
});

test('the distance filter loads from the dump and saves enable and distance in nm', async () => {
    const t = makeTransport((cmd) => {
        if (cmd === 'AT+SETTINGS?JSON') return [DUMP];
        if (cmd === 'AT+FILTER_DISTANCE_NM=1,35.5' || cmd === 'AT+SETTINGS=SAVE') return [];
        throw new Error(`unexpected ${cmd}`);
    });
    const engine = makeEngine(t);
    await engine.refresh();
    assert.strictEqual(input('FILTER_DISTANCE_NM', 'en').checked, false);
    assert.strictEqual(input('FILTER_DISTANCE_NM', 'nm').value, '100');
    assert.strictEqual(input('FILTER_DISTANCE_NM', 'nm').step, 0.1);

    input('FILTER_DISTANCE_NM', 'nm').value = '0';  // Below 0.1 nm: caught before anything is written.
    input('FILTER_DISTANCE_NM', 'en').checked = true;
    await engine.save();
    assert.deepStrictEqual(t.sent, ['AT+SETTINGS?JSON']);

    input('FILTER_DISTANCE_NM', 'nm').value = '35.5';
    await engine.save();
    assert.deepStrictEqual(t.sent.slice(1, 3), ['AT+FILTER_DISTANCE_NM=1,35.5', 'AT+SETTINGS=SAVE']);
});

test('the altitude filter loads from the dump and saves mode and altitudes in ft', async () => {
    const t = makeTransport((cmd) => {
        if (cmd === 'AT+SETTINGS?JSON') return [DUMP];
        if (cmd === 'AT+FILTER_ALTITUDE_FT=BETWEEN,1000,18000' || cmd === 'AT+SETTINGS=SAVE') return [];
        throw new Error(`unexpected ${cmd}`);
    });
    const engine = makeEngine(t);
    await engine.refresh();
    assert.strictEqual(input('FILTER_ALTITUDE_FT', 'mode').value, 'OFF');
    assert.strictEqual(input('FILTER_ALTITUDE_FT', 'a').value, '0');
    assert.strictEqual(input('FILTER_ALTITUDE_FT', 'b').value, '10000');

    input('FILTER_ALTITUDE_FT', 'mode').value = 'BETWEEN';
    input('FILTER_ALTITUDE_FT', 'b').value = '100001';  // Above 100000 ft: caught before anything is written.
    await engine.save();
    assert.deepStrictEqual(t.sent, ['AT+SETTINGS?JSON']);

    input('FILTER_ALTITUDE_FT', 'a').value = '1000';
    input('FILTER_ALTITUDE_FT', 'b').value = '18000';
    await engine.save();
    assert.deepStrictEqual(t.sent.slice(1, 3), ['AT+FILTER_ALTITUDE_FT=BETWEEN,1000,18000', 'AT+SETTINGS=SAVE']);
});

test('Bluetooth output loads its mode and state from the dump and saves the mode alone', async () => {
    let dump = DUMP;
    const t = makeTransport((cmd) => {
        if (cmd === 'AT+SETTINGS?JSON') return [dump];
        if (cmd === 'AT+BLE_OUTPUT=GDL90') { dump = dump.replace('"BLE_OUTPUT":["OFF","OFF"]', '"BLE_OUTPUT":["GDL90","ADVERTISING"]'); return []; }
        if (cmd === 'AT+SETTINGS=SAVE') return [];
        throw new Error(`unexpected ${cmd}`);
    });
    const engine = makeEngine(t);
    await engine.refresh();
    assert.strictEqual(input('BLE_OUTPUT', 'mode').value, 'OFF');
    input('BLE_OUTPUT', 'mode').value = 'GDL90';
    await engine.save();
    assert.deepStrictEqual(t.sent.slice(1, 3), ['AT+BLE_OUTPUT=GDL90', 'AT+SETTINGS=SAVE']);
    assert.strictEqual(input('BLE_OUTPUT', 'mode').value, 'GDL90');
});

test('Bluetooth output offers FLARM NMEA and saves it', async () => {
    let dump = DUMP;
    const t = makeTransport((cmd) => {
        if (cmd === 'AT+SETTINGS?JSON') return [dump];
        if (cmd === 'AT+BLE_OUTPUT=FLARM_NMEA') { dump = dump.replace('"BLE_OUTPUT":["OFF","OFF"]', '"BLE_OUTPUT":["FLARM_NMEA","STREAMING"]'); return []; }
        if (cmd === 'AT+SETTINGS=SAVE') return [];
        throw new Error(`unexpected ${cmd}`);
    });
    const engine = makeEngine(t);
    await engine.refresh();
    assert.deepStrictEqual(input('BLE_OUTPUT', 'mode').children.map((o) => o.value), ['OFF', 'GDL90', 'FLARM_NMEA']);
    input('BLE_OUTPUT', 'mode').value = 'FLARM_NMEA';
    await engine.save();
    assert.deepStrictEqual(t.sent.slice(1, 3), ['AT+BLE_OUTPUT=FLARM_NMEA', 'AT+SETTINGS=SAVE']);
    assert.strictEqual(input('BLE_OUTPUT', 'mode').value, 'FLARM_NMEA');
});

test('swarm reports load from the dump and save without resending the token', async () => {
    const t = makeTransport((cmd) => {
        if (cmd === 'AT+SETTINGS?JSON') return [DUMP];
        if (cmd === 'AT+SWARM=1,https://adsbee.aero,0123456789abcdef0123456789abcdef' ||
            cmd === 'AT+SWARM=0,http://10.0.0.2:8000' || cmd === 'AT+SETTINGS=SAVE') return [];
        throw new Error(`unexpected ${cmd}`);
    });
    const engine = makeEngine(t);
    await engine.refresh();
    assert.strictEqual(input('SWARM', 'en').checked, false);
    assert.strictEqual(input('SWARM', 'server').value, 'https://adsbee.aero');
    assert.strictEqual(input('SWARM', 'token').value, '');

    input('SWARM', 'en').checked = true;
    input('SWARM', 'token').value = '0123456789abcdef0123456789abcdef';
    await engine.save();
    assert.deepStrictEqual(t.sent.slice(1, 3), ['AT+SWARM=1,https://adsbee.aero,0123456789abcdef0123456789abcdef', 'AT+SETTINGS=SAVE']);

    // An untouched token is left out, so the device keeps it.
    input('SWARM', 'server').value = 'ftp://x';  // Rejected before anything is written.
    const num_sent = t.sent.length;
    await engine.save();
    assert.strictEqual(t.sent.length, num_sent);
    input('SWARM', 'server').value = 'http://10.0.0.2:8000';
    input('SWARM', 'en').checked = false;
    await engine.save();
    assert.ok(t.sent.includes('AT+SWARM=0,http://10.0.0.2:8000'), t.sent.join(' | '));
});

test('a save whose re-read fails still reports the save', async () => {
    let saved = false;
    const t = makeTransport((cmd) => {
        if (cmd === 'AT+SETTINGS?JSON') { if (saved) timeout(cmd); return [DUMP]; }
        if (cmd === 'AT+WATCHDOG=11') return [];
        if (cmd === 'AT+SETTINGS=SAVE') { saved = true; return []; }
        throw new Error(`unexpected ${cmd}`);
    });
    const engine = makeEngine(t);
    await engine.refresh();
    input('WATCHDOG', 'timeout').value = '11';
    await engine.save();
    assert.match(engine.statusEl.textContent, /^Saved 1 setting\. Could not read settings: Timeout/);
});

test('WiFi passwords the device would reject are caught before anything is written', async () => {
    const t = makeTransport((cmd) => {
        if (cmd === 'AT+SETTINGS?JSON') return [DUMP];
        if (cmd === 'AT+WIFI_STA=0,,12345' || cmd === 'AT+SETTINGS=SAVE') return [];
        throw new Error(`unexpected ${cmd}`);
    });
    const engine = makeEngine(t);
    await engine.refresh();
    const err = (cmd) => document.getElementById(`settings-error-${cmd}-pwd`).textContent;
    input('WIFI_AP', 'pwd').value = 'short';
    input('WIFI_STA', 'pwd').value = 'sixsix';
    await engine.save();
    assert.deepStrictEqual(t.sent, ['AT+SETTINGS?JSON']);
    assert.strictEqual(err('WIFI_AP'), 'Minimum 8 characters.');
    assert.match(err('WIFI_STA'), /8-63 characters/);

    input('WIFI_AP', 'pwd').value = 'yummyflowers';
    input('WIFI_STA', 'pwd').value = '12345';  // 5 character WEP key
    await engine.save();
    assert.deepStrictEqual(t.sent.slice(1, 3), ['AT+WIFI_STA=0,,12345', 'AT+SETTINGS=SAVE']);
});

test('extra WiFi networks are set, cleared and validated per slot', async () => {
    const t = makeTransport((cmd) => {
        if (cmd === 'AT+SETTINGS?JSON') return [DUMP];
        if (cmd.startsWith('AT+WIFI_STA_NETWORK=') || cmd === 'AT+SETTINGS=SAVE') return [];
        throw new Error(`unexpected ${cmd}`);
    });
    const engine = makeEngine(t);
    await engine.refresh();
    input('WIFI_STA_NETWORK', 'ssid3').value = 'van-hotspot';
    input('WIFI_STA_NETWORK', 'pwd3').value = 'sixsix';
    await engine.save();
    assert.deepStrictEqual(t.sent, ['AT+SETTINGS?JSON']);

    input('WIFI_STA_NETWORK', 'pwd3').value = 'hotspotpass';
    input('WIFI_STA_NETWORK', 'ssid2').value = '';
    await engine.save();
    assert.deepStrictEqual(t.sent.slice(1, 4),
        ['AT+WIFI_STA_NETWORK=2', 'AT+WIFI_STA_NETWORK=3,van-hotspot,hotspotpass', 'AT+SETTINGS=SAVE']);
});

test('extra WiFi networks read from AT+WIFI_STA_NETWORK? when the dump lacks them', async () => {
    const json = JSON.parse(DUMP.slice('SETTINGS='.length));
    delete json.WIFI_STA_NETWORK;
    const t = makeTransport((cmd) => {
        if (cmd === 'AT+SETTINGS?JSON') return ['SETTINGS=' + JSON.stringify(json)];
        if (cmd === 'AT+WIFI_STA_NETWORK?') return ['WIFI_STA_NETWORK=2,office,********', 'WIFI_STA_NETWORK=3,lab,'];
        throw new Error(`unexpected ${cmd}`);
    });
    const engine = makeEngine(t);
    await engine.refresh();
    assert.strictEqual(input('WIFI_STA_NETWORK', 'ssid2').value, 'office');
    assert.strictEqual(input('WIFI_STA_NETWORK', 'ssid3').value, 'lab');
    assert.strictEqual(input('WIFI_STA_NETWORK', 'pwd2').value, '');
});

test('static IPv4 and IPv6 load from the dump into one entry per interface', async () => {
    const engine = makeEngine(makeTransport((cmd) => {
        if (cmd === 'AT+SETTINGS?JSON') return [DUMP];
        throw new Error(`unexpected ${cmd}`);
    }));
    await engine.refresh();
    const values = (cmd, ids) => ids.map(id => input(cmd, id).value);
    assert.deepStrictEqual(values('ETHERNET_IP', ['mode', 'ip', 'netmask', 'gateway', 'dns1', 'dns2']),
        ['STATIC', '192.168.1.50', '255.255.255.0', '192.168.1.1', '1.1.1.1', '']);
    assert.deepStrictEqual(values('ETHERNET_IP', ['mode6', 'ip6', 'prefix6', 'gateway6', 'dns6_1', 'dns6_2']),
        ['STATIC', '2001:db8:1::50', '64', 'fe80::1', '2001:4860:4860::8888', '']);
    assert.deepStrictEqual(values('WIFI_STA_IP', ['mode', 'mode6']), ['DHCP', 'AUTO']);
    assert.strictEqual(engine.dirtyEntries().length, 0);
    const cmds = SETTINGS_SCHEMA_1090.map(e => e.cmd);
    assert.ok(!cmds.includes('ETHERNET_IP6') && !cmds.includes('WIFI_STA_IP6'));
});

test('static IP saves only the address families that changed, with the family first', async () => {
    const t = makeTransport((cmd) => {
        if (cmd === 'AT+SETTINGS?JSON') return [DUMP];
        if (cmd.startsWith('AT+ETHERNET_IP=') || cmd.startsWith('AT+WIFI_STA_IP=') || cmd === 'AT+SETTINGS=SAVE') return [];
        throw new Error(`unexpected ${cmd}`);
    });
    const engine = makeEngine(t);
    await engine.refresh();
    input('WIFI_STA_IP', 'mode').value = 'STATIC';
    input('WIFI_STA_IP', 'ip').value = '10.0.0.20';
    input('WIFI_STA_IP', 'netmask').value = '24';
    input('WIFI_STA_IP', 'dns2').value = '9.9.9.9';
    input('ETHERNET_IP', 'mode6').value = 'AUTO';
    await engine.save();
    assert.deepStrictEqual(t.sent.slice(1, 4),
        ['AT+WIFI_STA_IP=IPV4,10.0.0.20,24,,,9.9.9.9', 'AT+ETHERNET_IP=IPV6,AUTO', 'AT+SETTINGS=SAVE']);

    const entry = SETTINGS_SCHEMA_1090.find(e => e.cmd === 'ETHERNET_IP');
    const all = { mode: 'DHCP', ip: '', netmask: '', gateway: '', dns1: '', dns2: '',
        mode6: 'STATIC', ip6: 'fd00:42::60', prefix6: '48', gateway6: '', dns6_1: '', dns6_2: '' };
    assert.deepStrictEqual(entry.build(all), ['AT+ETHERNET_IP=IPV4,DHCP', 'AT+ETHERNET_IP=IPV6,fd00:42::60/48']);
    assert.deepStrictEqual(entry.build(all, new Set(['prefix6'])), ['AT+ETHERNET_IP=IPV6,fd00:42::60/48']);
    assert.deepStrictEqual(entry.build({ ...all, mode: 'STATIC', ip: '10.1.1.5', netmask: '/16' }, new Set(['ip'])),
        ['AT+ETHERNET_IP=IPV4,10.1.1.5,/16']);
});

test('static IP typos are caught per family before anything is written', async () => {
    const t = makeTransport((cmd) => {
        if (cmd === 'AT+SETTINGS?JSON') return [DUMP];
        throw new Error(`unexpected ${cmd}`);
    });
    const engine = makeEngine(t);
    await engine.refresh();
    const err = (field) => document.getElementById(`settings-error-WIFI_STA_IP-${field}`).textContent;
    const tryValues = async (values) => {
        for (const [id, v] of Object.entries(values)) input('WIFI_STA_IP', id).value = v;
        await engine.save();
        assert.deepStrictEqual(t.sent, ['AT+SETTINGS?JSON']);
    };
    await tryValues({ mode: 'STATIC', ip: '10.0.0.256', netmask: '31' });
    assert.match(err('ip'), /192\.168\.1\.50/);
    assert.match(err('netmask'), /1 to 30/);
    await tryValues({ mode: 'DHCP', mode6: 'STATIC', ip6: '2001:db8::zz', prefix6: '0' });
    assert.strictEqual(err('ip'), '');
    assert.match(err('ip6'), /2001:db8::50/);
    assert.match(err('prefix6'), /1 to 128/);
    await tryValues({ ip6: 'fe80::50', prefix6: '64' });
    assert.match(err('ip6'), /global/);
    await tryValues({ ip6: '2001:db8:1::', prefix6: '64' });
    assert.match(err('ip6'), /host bits/);
    await tryValues({ ip6: '2001:db8:1::50', gateway6: '2001:db8:2::1', dns6_1: 'ff02::fb' });
    assert.strictEqual(err('ip6'), '');
    assert.match(err('gateway6'), /prefix/);
    assert.match(err('dns6_1'), /unicast/);
    await tryValues({ gateway6: '2001:db8:1::50', dns6_1: '' });
    assert.match(err('gateway6'), /differ/);
});

test('static IP fields hide per family', () => {
    const entry = SETTINGS_SCHEMA_1090.find(e => e.cmd === 'ETHERNET_IP');
    const visible = (mode, mode6) => entry.fields.filter(f => !f.visibleIf || f.visibleIf({ mode, mode6 })).map(f => f.id);
    assert.deepStrictEqual(visible('DHCP', 'AUTO'), ['mode', 'mode6']);
    assert.deepStrictEqual(visible('STATIC', 'AUTO'), ['mode', 'ip', 'netmask', 'gateway', 'dns1', 'dns2', 'mode6']);
    assert.deepStrictEqual(visible('DHCP', 'STATIC'), ['mode', 'mode6', 'ip6', 'prefix6', 'gateway6', 'dns6_1', 'dns6_2']);
});

test('static IP reads both lines of AT+ETHERNET_IP? when the dump lacks it', async () => {
    const json = JSON.parse(DUMP.slice('SETTINGS='.length));
    delete json.ETHERNET_IP;
    delete json.WIFI_STA_IP;
    const t = makeTransport((cmd) => {
        if (cmd === 'AT+SETTINGS?JSON') return ['SETTINGS=' + JSON.stringify(json)];
        if (cmd === 'AT+ETHERNET_IP?') return ['ETHERNET_IP=IPV4,10.42.2.60,255.255.255.0,10.42.2.1,,', 'ETHERNET_IP=IPV6,fd00:42::60/64,,,'];
        if (cmd === 'AT+WIFI_STA_IP?') return ['WIFI_STA_IP=IPV4,DHCP', 'WIFI_STA_IP=IPV6,AUTO'];
        throw new Error(`unexpected ${cmd}`);
    });
    const engine = makeEngine(t);
    await engine.refresh();
    assert.strictEqual(input('ETHERNET_IP', 'mode').value, 'STATIC');
    assert.strictEqual(input('ETHERNET_IP', 'gateway').value, '10.42.2.1');
    assert.strictEqual(input('ETHERNET_IP', 'dns1').value, '');
    assert.strictEqual(input('ETHERNET_IP', 'mode6').value, 'STATIC');
    assert.strictEqual(input('ETHERNET_IP', 'ip6').value, 'fd00:42::60');
    assert.strictEqual(input('ETHERNET_IP', 'prefix6').value, '64');
    assert.strictEqual(input('WIFI_STA_IP', 'mode').value, 'DHCP');
    assert.strictEqual(input('WIFI_STA_IP', 'mode6').value, 'AUTO');
    assert.strictEqual(engine.dirtyEntries().length, 0);

    // Only the IPv6 line answered: IPv4 falls back to DHCP.
    const entry = SETTINGS_SCHEMA_1090.find(e => e.cmd === 'ETHERNET_IP');
    assert.strictEqual(entry.parse(['ETHERNET_IP=IPV6,AUTO']).mode, 'DHCP');
    assert.strictEqual(entry.parse(['IPV4 not used: AT+IP_MODE is IPV6.']), null);
});

test('IPv6 parser takes the usual text forms', () => {
    const hex = (str) => { const b = parseIPv6(str); return b && b.map(x => x.toString(16).padStart(2, '0')).join(''); };
    assert.strictEqual(hex('2001:db8::50'), '20010db8000000000000000000000050');
    assert.strictEqual(hex('::'), '0'.repeat(32));
    assert.strictEqual(hex('::1'), '0'.repeat(31) + '1');
    assert.strictEqual(hex('fe80::'), 'fe80' + '0'.repeat(28));
    assert.strictEqual(hex('1:2:3:4:5:6:7:8'), '00010002000300040005000600070008');
    assert.strictEqual(hex('::ffff:192.0.2.1'), '00000000000000000000ffffc0000201');
    assert.strictEqual(hex('2001:DB8:0:0:0:0:0:50'), hex('2001:db8::50'));
    for (const bad of ['', ':', ':::', '1::2::3', '1:2:3:4:5:6:7', '1:2:3:4:5:6:7:8:9', '12345::', 'g::1', 'fe80::1%eth0',
        '2001:db8::/64', '1.2.3.4', '::1.2.3', '::256.0.0.1', '1:2:3:4:5:6:7:8::', '::1:2:3:4:5:6:7:8', '1.2.3.4::']) {
        assert.strictEqual(parseIPv6(bad), null, bad);
    }
});

// AT+SETTINGS?JSON Remote ID entries from a unit without PSRAM, as [REMOTE_ID, REMOTE_ID_TX].
function ridDump(rx, tx) {
    return DUMP.replace('"REMOTE_ID":[0,7,"0x00"]', `"REMOTE_ID":${rx}`)
        .replace('"REMOTE_ID_TX":[0,7,"",1,2,"","0x0000"]', `"REMOTE_ID_TX":${tx}`);
}
const ridBits = (cmd) => Object.fromEntries(
    input(cmd, 'transports').querySelectorAll('input').map(cb => [cb.dataset.bit, { checked: cb.checked, disabled: cb.disabled }]));
const notice = (cmd) => document.getElementById(`settings-notice-${cmd}`).textContent;

test('Remote ID on Ethernet without PSRAM: WiFi Beacon can be turned off but not on', async () => {
    // Saved before the guard: all transports on, ESP32 runs Bluetooth, the WiFi Beacon receiver is paused.
    const t = makeTransport(() => [ridDump('[1,7,"0x0B",3]', '[1,4,"",1,2,"","0x1008",3]')]);
    const engine = makeEngine(t);
    await engine.refresh();
    assert.strictEqual(input('REMOTE_ID', 'en').checked, true);
    assert.strictEqual(input('REMOTE_ID', 'en').disabled, false);
    assert.deepStrictEqual(ridBits('REMOTE_ID'), {
        1: { checked: true, disabled: false }, 2: { checked: true, disabled: false }, 4: { checked: true, disabled: false },
    });
    assert.match(input('REMOTE_ID', 'status').textContent, /Bluetooth scanning, Long Range, paused for WiFi\/Ethernet/);
    assert.match(notice('REMOTE_ID'), /only the Bluetooth transports/);
    assert.strictEqual(input('REMOTE_ID_TX', 'status').textContent, 'paused for WiFi/Ethernet (no PSRAM) (0x1008)');
    // Transmit: the Bluetooth options are free, WiFi Beacon is on and can still be turned off.
    assert.deepStrictEqual(ridBits('REMOTE_ID_TX'), {
        1: { checked: false, disabled: false }, 2: { checked: false, disabled: false }, 4: { checked: true, disabled: false },
    });

    // Clearing the WiFi Beacon option locks it.
    const entry = SETTINGS_SCHEMA_1090.find(e => e.cmd === 'REMOTE_ID');
    input('REMOTE_ID', 'transports').querySelectorAll('input').find(cb => String(cb.dataset.bit) === '4').checked = false;
    engine._onFieldChanged(entry);
    assert.deepStrictEqual(ridBits('REMOTE_ID')[4], { checked: false, disabled: true });
    assert.deepStrictEqual(engine.entryValues(entry), { en: true, transports: 3 });
});

test('Remote ID with WiFi on and no PSRAM: the toggle stays off', async () => {
    const t = makeTransport(() => [ridDump('[0,7,"0x00",0]', '[0,7,"",1,2,"","0x0000",0]')]);
    const engine = makeEngine(t);
    await engine.refresh();
    for (const cmd of ['REMOTE_ID', 'REMOTE_ID_TX']) {
        assert.strictEqual(input(cmd, 'en').checked, false);
        assert.strictEqual(input(cmd, 'en').disabled, true, cmd);
        assert.match(notice(cmd), /can’t run while WiFi is enabled/);
    }
    assert.strictEqual(input('REMOTE_ID', 'status').textContent, 'idle (0x00)');
    assert.strictEqual(input('REMOTE_ID_TX', 'status').textContent, 'idle (0x0000)');
});

test('Remote ID transmit status shows the shared blocked bits only when transmit is blocked', () => {
    const { SETTINGS_RID } = require('../settings.js');
    assert.strictEqual(SETTINGS_RID.statusText('0x1048', true), 'paused: low ESP32 memory, paused for WiFi/Ethernet (no PSRAM) (0x1048)');
    assert.strictEqual(SETTINGS_RID.statusText('0x0404', true), 'WiFi Beacon transmitting (0x0404)');
    assert.strictEqual(SETTINGS_RID.statusText('0x48', false), 'paused: low ESP32 memory, paused for WiFi/Ethernet (no PSRAM) (0x48)');
});

test('Remote ID from firmware without ALLOWED_TRANSPORTS is not locked', async () => {
    const t = makeTransport(() => [DUMP]);
    const engine = makeEngine(t);
    await engine.refresh();
    assert.strictEqual(input('REMOTE_ID', 'en').disabled, false);
    assert.ok(Object.values(ridBits('REMOTE_ID')).every(b => !b.disabled));
    assert.strictEqual(notice('REMOTE_ID'), '');
});

test('Remote ID query lines from older firmware (hex) carry the allowed transports', async () => {
    const t = makeTransport((cmd) => {
        if (cmd === 'AT+SETTINGS?JSON') throw new Error('ERROR');
        if (cmd === 'AT+REMOTE_ID?') return ['REMOTE_ID=1,0x04(TRANSPORTS),0x04(ESP32_STATUS),0x04(ALLOWED_TRANSPORTS)'];
        if (cmd === 'AT+REMOTE_ID_TX?') {
            return ['REMOTE_ID_TX=0,0x07(TRANSPORTS),(device serial)(UAS_ID),1(ID_TYPE),2(UA_TYPE),(none)(OPERATOR_ID),0x0000(ESP32_STATUS),0x04(ALLOWED_TRANSPORTS)'];
        }
        throw new Error('ERROR');
    });
    const engine = makeEngine(t);
    await engine.refresh();
    assert.strictEqual(input('REMOTE_ID', 'status').textContent, 'WiFi Beacon receiving (0x04)');
    assert.deepStrictEqual(ridBits('REMOTE_ID')[2], { checked: false, disabled: true });
    assert.deepStrictEqual(ridBits('REMOTE_ID_TX')[1], { checked: true, disabled: false });
    assert.strictEqual(input('REMOTE_ID_TX', 'uas_id').value, '');
});

test('Remote ID query lines with names', async () => {
    const sent = [];
    const t = makeTransport((cmd) => {
        sent.push(cmd);
        if (cmd === 'AT+SETTINGS?JSON') throw new Error('ERROR');
        if (cmd === 'AT+REMOTE_ID?') {
            return ['REMOTE_ID=1,BT4+BT5_LR+WIFI_BEACON(TRANSPORTS),BT_SCANNING+BT5_LR_SCANNING+BLOCKED_NETWORK(ESP32_STATUS),BT4+BT5_LR(ALLOWED_TRANSPORTS)'];
        }
        if (cmd === 'AT+REMOTE_ID_TX?') {
            return ['REMOTE_ID_TX=0,NONE(TRANSPORTS),(device serial)(UAS_ID),1(ID_TYPE),2(UA_TYPE),(none)(OPERATOR_ID),TX_BLOCKED+BLOCKED_RAM(ESP32_STATUS),BT4+BT5_LR(ALLOWED_TRANSPORTS)'];
        }
        return ['OK'];
    });
    const engine = makeEngine(t);
    await engine.refresh();
    assert.deepStrictEqual(ridBits('REMOTE_ID'), {
        1: { checked: true, disabled: false }, 2: { checked: true, disabled: false }, 4: { checked: true, disabled: false },
    });
    assert.strictEqual(input('REMOTE_ID', 'status').textContent,
        'Bluetooth scanning, Long Range, paused for WiFi/Ethernet (no PSRAM) (0x0B)');
    assert.match(notice('REMOTE_ID'), /only the Bluetooth transports/);
    assert.deepStrictEqual(ridBits('REMOTE_ID_TX'), {
        1: { checked: false, disabled: false }, 2: { checked: false, disabled: false }, 4: { checked: false, disabled: true },
    });
    assert.strictEqual(input('REMOTE_ID_TX', 'status').textContent, 'not enough ESP32 memory (0x1010)');
});

test('Remote ID transport and status names match RemoteIDGuard', () => {
    const fs = require('node:fs');
    const path = require('node:path');
    const { SETTINGS_RID_TRANSPORTS, SETTINGS_RID_STATUS_NAMES, SETTINGS_RID } = require('../settings.js');
    const hh = fs.readFileSync(path.join(__dirname, '../../../../../../common/coprocessor/remote_id_guard.hh'), 'utf8');
    const bits = Object.fromEntries([...hh.matchAll(/(kStatus\w+) = 1 << (\d+)/g)].map(m => [m[1], 1 << Number(m[2])]));
    const statusNames = Object.fromEntries(
        [...hh.matchAll(/\{(kStatus\w+), "(\w+)"\}/g)].map(m => [m[2], bits[m[1]]]));
    assert.deepStrictEqual(SETTINGS_RID_STATUS_NAMES, statusNames);
    const transportNames = [...hh.matchAll(/\{1 << (\d), "(\w+)"\}/g)].map(m => ({ bit: 1 << Number(m[1]), name: m[2] }));
    assert.deepStrictEqual(SETTINGS_RID_TRANSPORTS.map(t => ({ bit: t.bit, name: t.name })), transportNames);
    assert.strictEqual(SETTINGS_RID.transportBits('ALL'), 7);
    assert.strictEqual(SETTINGS_RID.transportBits('NONE'), 0);
    assert.ok(Number.isNaN(SETTINGS_RID.transportBits('BT6')));
    assert.strictEqual(SETTINGS_RID.transportNames(3), 'BT4+BT5_LR');
    assert.strictEqual(SETTINGS_RID.transportNames(7), 'BT4+BT5_LR+WIFI_BEACON');
    assert.strictEqual(SETTINGS_RID.transportNames(0), 'NONE');
});

test('Remote ID saves send transport names', async () => {
    const sent = [];
    const t = makeTransport((cmd) => {
        sent.push(cmd);
        if (cmd === 'AT+SETTINGS?JSON') return [ridDump('[1,7,"0x07",7]', '[0,7,"",1,2,"","0x0000",7]')];
        return ['OK'];
    });
    const engine = makeEngine(t);
    await engine.refresh();
    const entry = SETTINGS_SCHEMA_1090.find(e => e.cmd === 'REMOTE_ID');
    input('REMOTE_ID', 'transports').querySelectorAll('input').find(cb => String(cb.dataset.bit) === '4').checked = false;
    engine._onFieldChanged(entry);
    const tx = SETTINGS_SCHEMA_1090.find(e => e.cmd === 'REMOTE_ID_TX');
    assert.deepStrictEqual(entry.build(engine.entryValues(entry)), ['AT+REMOTE_ID=1,BT4+BT5_LR']);
    assert.deepStrictEqual(tx.build({ en: false, transports: 0, uas_id: '', id_type: '1', ua_type: '2', operator_id: '' }),
        ['AT+REMOTE_ID_TX=0,NONE,-,1,2,-']);
});
