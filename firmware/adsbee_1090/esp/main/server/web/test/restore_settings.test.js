// Tests for Download Settings and Restore Settings on the 1090's web page and in the 1090 console.
// Runs in CI (web_ui_test job).
// Run: node --test firmware/adsbee_1090/esp/main/server/web/test/restore_settings.test.js
'use strict';
const test = require('node:test');
const assert = require('node:assert');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const REPO = path.join(__dirname, '../../../../../../..');
const BLOCK = /\/\/ BEGIN SETTINGS_FILE[\s\S]*?\/\/ END SETTINGS_FILE/;
const PAGE = fs.readFileSync(path.join(__dirname, '../adsbee.js'), 'utf8');
const CONSOLE = fs.readFileSync(path.join(REPO, 'software/adsbee_1090_console/adsbee_1090_console.html'), 'utf8');

// Timeouts pass at once: when nothing else is left to do, the clock jumps to the next timer.
let now = 0;
const timers = [];
const setTimer = (done, ms = 0) => { timers.push({ at: now + ms, done }); };
async function run(promise) {
    let over = false;
    const end = () => { over = true; };
    promise.then(end, end);
    while (!over) {
        await new Promise(setImmediate);
        if (over || !timers.length) continue;
        timers.sort((a, b) => a.at - b.at);
        const { at, done } = timers.shift();
        now = Math.max(now, at);
        done();
    }
    timers.length = 0;
    return promise;
}
const block = vm.runInNewContext(`${BLOCK.exec(PAGE)[0]}
    ({ restoredCommand, parseReply, readSettings, parseSettingsFile, restoreSettingsText, restoreSummary, networkQuestion });`,
{ Date: { now: () => now }, setTimeout: setTimer, Error, Promise, Map, Set });
const { restoredCommand, parseSettingsFile, restoreSummary, networkQuestion } = block;
const readSettings = (adsbee) => run(block.readSettings(adsbee));
const restoreSettingsText = (...args) => run(block.restoreSettingsText(...args));
const same = (actual, expected) => assert.deepStrictEqual(JSON.parse(JSON.stringify(actual)), expected);

const SETTINGS = ['AT+BAUD_RATE=COMMS_UART,115200', 'AT+FEED=0,feed.example.com,30004,1,BEAST', 'AT+FEED=1,-,0,0,NONE',
    'AT+WATCHDOG=8', 'AT+WIFI_STA=1,OK corral,caf\u00e9 ERROR ', 'AT+HOSTNAME=attic'];
const DUMP = SETTINGS.map(line => line + '\r\n').join('') + 'OK\r\n';
const SAVE = 'AT+SETTINGS=SAVE';

/** A receiver on USB, behind the page's ADSBeeAT: answer(command, times sent) gives the pieces of its reply. */
function receiver(answer) {
    const sent = [];
    return {
        sent,
        messageQueue: [],
        isOpen: () => true,
        overNetwork: false,
        async connect() { },
        async disconnect() { },
        async sendCmd(text) {
            assert.ok(text.endsWith('\r\n'));
            const command = text.slice(0, -2);
            if (command === 'AT+UPTIME?') {
                this.messageQueue.push(`UPTIME=${Math.floor(now / 1000) + 100}\r\n`);
                return;
            }
            sent.push(command);
            this.messageQueue.push(...answer(command, sent.filter(c => c === command).length));
        },
    };
}

test('the console has the page\'s code, and both use it', () => {
    assert.strictEqual(BLOCK.exec(CONSOLE)[0], BLOCK.exec(PAGE)[0],
        'Re-copy the SETTINGS_FILE block from adsbee.js into software/adsbee_1090_console/adsbee_1090_console.html');
    for (const src of [PAGE, CONSOLE]) {
        assert.match(src, /await readSettings\(adsbee\)/);
        assert.match(src, /await restoreSettingsText\(adsbee, await file\.text\(\)/);
        assert.match(src, /decode\(event\.data, \{ stream: true \}\)/);
        assert.match(src, /id="settingsFileStatus"|getElementById\('settingsFileStatus'\)/);
    }
    assert.match(fs.readFileSync(path.join(__dirname, '../index.html'), 'utf8'), /id="settingsFileStatus"/);
});

test('a dump cut anywhere gives every setting', async () => {
    const whole = SETTINGS.join('\n') + '\n';
    for (let a = 0; a <= DUMP.length; a++) {
        const pieces = [DUMP.slice(0, a), DUMP.slice(a, a + 7), DUMP.slice(a + 7)];
        assert.strictEqual(await readSettings(receiver(() => pieces)), whole, `cut at ${a}`);
    }
    for (const size of [1, 2, 3, 512]) {
        const pieces = DUMP.match(new RegExp(`[\\s\\S]{1,${size}}`, 'g'));
        assert.strictEqual(await readSettings(receiver(() => pieces)), whole, `pieces of ${size}`);
    }
});

test('log lines and an echo are not settings', async () => {
    const noisy = `AT+SETTINGS?DUMP\r\n[INFO] AT command\r\nERROR: a log line\r\n${DUMP}`;
    assert.strictEqual(await readSettings(receiver(() => [noisy])), SETTINGS.join('\n') + '\n');
});

test('an incomplete dump is never returned', async () => {
    for (let end = 0; end < DUMP.length; end++) {
        await assert.rejects(readSettings(receiver(() => [DUMP.slice(0, end)])), /did not answer/, `ends at ${end}`);
    }
    await assert.rejects(readSettings(receiver(() => ['ERROR Invalid argument DUMP.\r\n'])), /Invalid argument DUMP/);
    await assert.rejects(readSettings(receiver(() => ['OK\r\n'])), /got lost/);
    // The middle got lost.
    const hole = DUMP.replace('.com,30004,1,BEAST\r\n', '');
    await assert.rejects(readSettings(receiver(() => [hole])), /got lost/);
    assert.strictEqual(await readSettings(receiver((_, n) => [n === 1 ? hole : DUMP])), SETTINGS.join('\n') + '\n');
});

const CHANGE_NONE = { cut: [], change: null, saved: true };

test('a restore sends every line and saves at the end', async () => {
    const adsbee = receiver(() => ['+X: changed\r', '\nO', 'K\r\n']);
    const progress = [];
    const result = await restoreSettingsText(adsbee, SETTINGS.join('\n') + '\n', (done, total) => progress.push([done, total]));
    same(adsbee.sent, [...SETTINGS, SAVE]);
    same(progress, [1, 2, 3, 4, 5, 6].map(done => [done, 6]));
    same(result, { ...CHANGE_NONE, done: 6, refused: [] });
    same(restoreSummary(result), { text: '6 settings restored and saved.', failed: false });
});

test('a refused line gets a second try, is listed without its values, and does not stop the rest', async () => {
    const adsbee = receiver((command, n) => {
        if (command.startsWith('AT+FEED=0') && n === 1) return ['ERROR Not enough RAM\r\n'];
        if (command.startsWith('AT+WIFI_STA')) return ['ERROR Too', ' long.\r\n'];
        if (command.startsWith('AT+NEW')) return ['CppAT::ParseMessage: Unable to match AT command NEW.\r\n'];
        if (command.startsWith('AT+TL')) return ['Error converting argument 0.', '\r\n'];  // CPP_AT_TRY_ARG2NUM.
        return ['OK\r\n'];
    });
    const result = await restoreSettingsText(adsbee, [...SETTINGS, 'AT+NEW=1', 'AT+TL_OFFSET=abc', 'hello'].join('\n'));
    const rest = ['AT+NEW=1', 'AT+TL_OFFSET=abc'];
    same(adsbee.sent, [...SETTINGS.slice(0, 4), ...rest, SETTINGS[4], SETTINGS[5], SAVE, SETTINGS[1], ...rest, SETTINGS[4], SAVE]);
    same(result, { ...CHANGE_NONE, done: 5, refused: ['a line that is not a setting',
        'AT+NEW: Unable to match AT command NEW', 'AT+TL_OFFSET: value 1 is not a valid number', 'AT+WIFI_STA: Too long'] });
    const { text, failed } = restoreSummary(result);
    assert.ok(failed);
    assert.match(text, /^5 settings restored and saved\. 4 refused: /);
    assert.doesNotMatch(text, /corral|caf|abc/);
});

test('a lost answer is asked for again; without one nothing is saved', async () => {
    const once = receiver((command, n) => (command === SETTINGS[2] && n === 1 ? [] : ['OK\r\n']));
    same(await restoreSettingsText(once, SETTINGS.join('\n')), { ...CHANGE_NONE, done: 6, refused: [] });
    same(once.sent, [...SETTINGS.slice(0, 3), ...SETTINGS.slice(2), SAVE]);
    const gone = receiver((command) => (command === SETTINGS[2] ? [] : ['OK\r\n']));
    await assert.rejects(restoreSettingsText(gone, SETTINGS.join('\n')), /did not answer after 2 of 6 settings\. Nothing was saved/);
    assert.ok(!gone.sent.includes(SAVE));
    const refusing = receiver(() => ['ERROR no\r\n']);
    await assert.rejects(restoreSettingsText(refusing, 'AT+A=1\n'), /refused every line \(AT\+A: no\)/);
    assert.ok(!refusing.sent.includes(SAVE));
    await assert.rejects(restoreSettingsText(refusing, '\n'), /no settings/);
});

test('a save that fails is not reported as saved', async () => {
    for (const answer of [['ERROR Error while writing to EEPROM.\r\n'], []]) {
        const adsbee = receiver((command) => (command === SAVE ? answer : ['OK\r\n']));
        await assert.rejects(restoreSettingsText(adsbee, SETTINGS.join('\n')), /in use, but .* did not confirm saving/);
    }
});

// Commands that pass the settings on to the ESP32 (SyncToCoprocessors() in comms_at.cc).
const SYNCS = /^AT\+(AUTO_UPDATE|BLE_OUTPUT|LED_ENABLE|FEED|FEED_ENABLE|REMOTE_ID|MQTT|SWARM|LOG_LEVEL|ASTERIX_SAC_SIC|NTP_SERVER|FILTER_ALTITUDE_FT|FILTER_DISTANCE_NM|PROTOCOL_OUT|RX_ENABLE|RX_POSITION|SUBG_MODE)=|^AT\+SETTINGS=SAVE$/;
const NETWORK = /^AT\+(ETHERNET|WIFI_AP|WIFI_STA|WIFI_STA_NETWORK|HOSTNAME|IP_MODE|ETHERNET_IP|WIFI_STA_IP)=/;
const key = (command) => /^AT\+(?:(?:FEED|WIFI_STA_NETWORK|PROTOCOL_OUT|ETHERNET_IP|WIFI_STA_IP)=[^,]*|\w+)/.exec(command)[0]
    + (/,,,,,/.test(command) ? ' transport' : '');

/**
 * A receiver over the network, as the firmware does it: a network setting is only stored, and the next command that
 * syncs restarts the ESP32 with it. The answer to that command is lost; the RP2040 carries it out.
 * closes: the browser notices the lost connection. moves: the receiver can't be reached with new network settings.
 * refuse(command): its error. lose(command, times sent): true: the connection is lost at this command; 'reboot': the whole receiver restarts.
 */
function networkUnit(settings, { closes = false, moves = false, refuse = () => null, lose = () => false } = {}) {
    const load = (commands) => new Map(commands.map(command => [key(command), command]));
    const networkOf = (ram) => JSON.stringify([...ram.values()].filter(command => NETWORK.test(command)).sort());
    let ram = load(settings), booted = now - 500000, esp32Up = 0;
    const flash = { now: [...ram.values()] };
    let esp32Network = networkOf(ram), open = false, dead = true, gone = false;
    const unit = {
        sent: [],
        restarts: 0,
        flash,
        inUse: () => [...ram.values()],
        messageQueue: [],
        overNetwork: true,
        isOpen: () => open,
        async connect() {
            await new Promise(done => setTimer(done, 20));
            if (gone || now < esp32Up) return new Promise(() => { });  // Nothing answers: it hangs.
            open = true;
            dead = false;
        },
        async disconnect() { open = false; dead = true; },
        async sendCmd(text) {
            assert.ok(open, 'sent on a closed connection');
            const command = text.slice(0, -2);
            if (dead) return;
            const answer = (reply) => { if (!dead) unit.messageQueue.push(reply); };
            const restartESP32 = () => {
                esp32Network = networkOf(ram);
                esp32Up = now + 12000;
                dead = true;
                if (closes) open = false;
            };
            if (command === 'AT+UPTIME?') return answer(`UPTIME=${Math.floor((now - booted) / 1000)}\r\n`);
            if (command === 'AT+HOSTNAME?') return answer(`HOSTNAME=${(ram.get('AT+HOSTNAME') || '=ADSBee1090-0').split('=')[1]}\r\n`);
            if (command === 'AT+SETTINGS?DUMP') return answer(unit.inUse().join('\r\n') + '\r\nOK\r\n');
            unit.sent.push(command);
            const lost = lose(command, unit.sent.filter(c => c === command).length);
            if (lost === 'reboot') {
                ram = load(flash.now);
                booted = now;
                restartESP32();
                return;
            }
            if (refuse(command)) return answer(`ERROR ${refuse(command)}\r\n`);
            if (command !== SAVE) ram.set(key(command), command);
            if (lost) restartESP32();
            if (SYNCS.test(command) && networkOf(ram) !== esp32Network) {
                unit.restarts++;
                gone = moves;
                restartESP32();
            }
            if (command === SAVE) flash.now = unit.inUse();
            answer('OK\r\n');
        },
    };
    open = true;
    dead = false;
    return unit;
}

// The order of 0.10.0-rc6's first builds and older ones: network settings in the middle, lines that sync after them.
const OLD_ORDER = ['AT+BAUD_RATE=COMMS_UART,115200', 'AT+ETHERNET=0', 'AT+FEED=0,feed.example.com,30004,1,BEAST', 'AT+LED_ENABLE=1',
    'AT+HOSTNAME=attic', 'AT+LOG_LEVEL=WARNINGS', 'AT+TL_OFFSET=600', 'AT+WIFI_AP=1,Bee,yummyflowers,6', 'AT+WIFI_STA=1,Hangar,secretpw',
    'AT+WIFI_STA_NETWORK=2,Tower,secretpw', 'AT+REMOTE_ID=1,BT4', 'AT+IP_MODE=DUAL', 'AT+AUTO_UPDATE=0', 'AT+FEED=0,,,,,TCP',
    'AT+ETHERNET_IP=IPV4,DHCP', 'AT+WIFI_STA_IP=IPV4,DHCP', 'AT+BLE_OUTPUT=OFF'];
const NEW_ORDER = [...OLD_ORDER.filter(line => !NETWORK.test(line)), ...OLD_ORDER.filter(line => NETWORK.test(line))];
const FIRST_NETWORK = NEW_ORDER.findIndex(line => NETWORK.test(line));
const changed = (lines, from, to) => lines.map(line => line.replace(from, to));
const sorted = (lines) => [...lines].sort();

test('nothing that syncs comes after a changed network setting, but the save', async () => {
    const changes = [['attic', 'barn'], ['Bee,', 'Wasp,'], ['Hangar', 'Office'], ['Tower', 'Shed'], ['ETHERNET=0', 'ETHERNET=1'],
        ['DUAL', 'IPV4'], ['STA_IP=IPV4,DHCP', 'STA_IP=IPV4,10.0.0.9,255.255.255.0,10.0.0.1']];
    for (const [from, to] of changes) {
        for (const order of [OLD_ORDER, NEW_ORDER]) {
            for (const closes of [false, true]) {
                const file = changed(changed(order, from, to), '600', '610');
                const unit = networkUnit(OLD_ORDER, { closes });
                const asked = [];
                const result = await restoreSettingsText(unit, file.join('\n'), () => { }, (change) => asked.push(change));
                const wanted = changed(changed(NEW_ORDER, from, to), '600', '610');
                same(unit.sent, [...wanted.slice(0, FIRST_NETWORK), SAVE, ...wanted.slice(FIRST_NETWORK), SAVE, SAVE]);
                assert.strictEqual(unit.restarts, 1);
                same(sorted(unit.flash.now), sorted(file));
                same([result.done, result.refused, result.saved], [file.length, [], true]);
                same(asked.map(({ names }) => names), [[wanted.find((line, i) => line !== NEW_ORDER[i] && NETWORK.test(line)).split('=')[0]]]);
                const { text, failed } = restoreSummary(result);
                assert.match(text, /^17 settings restored and saved\. The receiver is now reached /);
                assert.ok(!failed);
                if (to === 'barn') assert.match(text, /http:\/\/barn\.local\//);
            }
        }
    }
});

test('without a change of the network it is one save, no question and no restart', async () => {
    const unit = networkUnit(OLD_ORDER);
    const file = changed(OLD_ORDER, '600', '610');
    const result = await restoreSettingsText(unit, file.join('\n'), () => { }, () => assert.fail('asked'));
    same(unit.sent, [...changed(NEW_ORDER, '600', '610'), SAVE]);
    assert.strictEqual(unit.restarts, 0);
    same(sorted(unit.flash.now), sorted(file));
    same(restoreSummary(result), { text: '17 settings restored and saved.', failed: false });
});

test('a connection lost at any line is made again, and only that line is sent twice', async () => {
    for (const to of ['attic', 'barn']) {
        const file = changed(OLD_ORDER, 'attic', to), wanted = changed(NEW_ORDER, 'attic', to);
        const steps = to === 'attic' ? [...wanted, SAVE]
            : [...wanted.slice(0, FIRST_NETWORK), SAVE, ...wanted.slice(FIRST_NETWORK), SAVE];
        for (let at = 0; at < steps.length; at++) {
            for (const closes of [false, true]) {
                let count = 0;
                const unit = networkUnit(OLD_ORDER, { closes, lose: () => count++ === at });
                const connecting = [];
                const result = await restoreSettingsText(unit, file.join('\n'), (done, total, again) => { if (again) connecting.push(done); });
                same([result.done, result.saved], [17, true]);
                same(sorted(unit.flash.now), sorted(file));
                assert.ok(connecting.length >= 1);
                // The last save restarts the ESP32, unless that has restarted with the new name already.
                const savedTwice = to === 'barn' && at < steps.indexOf('AT+HOSTNAME=barn');
                const expected = steps.flatMap((step, i) => (i === at || (savedTwice && i === steps.length - 1) ? [step, step] : [step]));
                same(unit.sent, expected, `lost at ${at}`);
            }
        }
        // At every single line.
        const unit = networkUnit(OLD_ORDER, { lose: (_, n) => n === 1 });
        const result = await restoreSettingsText(unit, file.join('\n'));
        same([result.done, result.saved], [17, true]);
        same(sorted(unit.flash.now), sorted(file));
    }
});

test('a receiver that restarts as a whole gets what it lost again', async () => {
    const file = changed(changed(OLD_ORDER, 'attic', 'barn'), '600', '610');
    for (let at = 0; at < file.length + 2; at++) {
        let count = 0;
        const unit = networkUnit(changed(OLD_ORDER, 'BLE_OUTPUT=OFF', 'BLE_OUTPUT=GDL90'), { lose: () => (count++ === at ? 'reboot' : false) });
        const result = await restoreSettingsText(unit, file.join('\n'));
        same([result.done, result.saved], [17, true]);
        same(sorted(unit.flash.now), sorted(file), `restart at ${at}`);
    }
    const unit = networkUnit(OLD_ORDER, { lose: (command) => command.startsWith('AT+TL_OFFSET') && 'reboot' });
    await assert.rejects(restoreSettingsText(unit, file.join('\n')), /keeps restarting after \d+ of 17 settings\. Nothing was saved/);
    same(unit.flash.now, OLD_ORDER);
});

test('a receiver that moves to another network: asked before, the rest is saved, and nothing is claimed', async () => {
    const file = changed(changed(OLD_ORDER, 'Hangar,secretpw', 'Office,otherpw1'), '600', '610');
    const no = networkUnit(OLD_ORDER, { moves: true });
    const cancelled = await restoreSettingsText(no, file.join('\n'), () => { }, () => false);
    same(no.sent, []);
    same(restoreSummary(cancelled), { text: 'Nothing was changed.', failed: false });

    const unit = networkUnit(OLD_ORDER, { moves: true });
    let question = '';
    const result = await restoreSettingsText(unit, file.join('\n'), () => { }, (change) => { question = networkQuestion(change); return true; });
    assert.match(question, /AT\+WIFI_STA\.\n/);
    assert.match(question, /in the Wi-Fi network "Office": http:\/\/attic\.local\/\n- in its own Wi-Fi network "Bee": http:\/\/192\.168\.4\.1\/\n/);
    assert.strictEqual(result.saved, false);
    const { text, failed } = restoreSummary(result);
    assert.ok(failed);
    assert.match(text, /^17 settings sent\. .*network settings \(AT\+WIFI_STA\) could not be checked, the others are saved\. Look for the receiver .*"Office": http/);
    assert.doesNotMatch(text + question, /otherpw|restored and saved/);
    // The save before the network settings held the others, and was answered.
    same(unit.sent.slice(0, FIRST_NETWORK + 1), [...changed(NEW_ORDER, '600', '610').slice(0, FIRST_NETWORK), SAVE]);
});

test('where the receiver is found', async () => {
    const where = async (settings, file) => {
        let found;
        await restoreSettingsText(networkUnit(settings), file.join('\n'), () => { }, (change) => { found = change.where; return false; });
        return found && [...found];
    };
    const off = ['AT+ETHERNET=0', 'AT+WIFI_AP=0,Bee,yummyflowers,6', 'AT+WIFI_STA=0,,'];
    same(await where(OLD_ORDER, off), ['only by USB, its Wi-Fi and Ethernet are off']);
    same(await where(off, ['AT+ETHERNET=1', 'AT+ETHERNET_IP=IPV4,10.0.0.9,255.255.255.0']),
        ['by Ethernet: http://ADSBee1090-0.local/ or http://10.0.0.9/']);
});

test('a refused network line does not change where the receiver is', async () => {
    const file = changed(changed(OLD_ORDER, 'Bee,yummyflowers', 'Wasp,short'), 'attic', 'barn');
    const unit = networkUnit(OLD_ORDER, { refuse: (command) => (/,short,/.test(command) ? 'WiFi AP password must be 8-63 characters.' : null) });
    const { text } = restoreSummary(await restoreSettingsText(unit, file.join('\n')));
    assert.match(text, /^16 settings restored and saved\. 1 refused: AT\+WIFI_AP: .*barn\.local.*"Bee"/);
    assert.doesNotMatch(text, /Wasp/);
    same(sorted(unit.flash.now), sorted(changed(OLD_ORDER, 'attic', 'barn')));
});

test('over the network, a line that turns the network off is left out', async () => {
    const file = ['AT+ESP32_ENABLE=0', 'AT+TL_OFFSET=610'];
    const unit = networkUnit(OLD_ORDER);
    const result = await restoreSettingsText(unit, file.join('\n'));
    same(unit.sent, ['AT+TL_OFFSET=610', SAVE]);
    same(result.refused, ['AT+ESP32_ENABLE: left out, it turns off the network this page uses']);
    const usb = receiver(() => ['OK\r\n']);
    await restoreSettingsText(usb, file.join('\n'));
    same(usb.sent, [...file, SAVE]);
});

test('files older pages saved: cut lines are skipped and named, whole ones restored', async () => {
    // What the old page did: keep the pieces that start with AT+, join them with LF.
    for (let size = SETTINGS[0].length + 2; size < DUMP.length; size++) {
        const file = DUMP.match(new RegExp(`[\\s\\S]{1,${size}}`, 'g')).filter(piece => piece.startsWith('AT+')).join('\n');
        const { commands, cut } = parseSettingsFile(file);
        for (const command of commands) assert.ok(SETTINGS.includes(command), `pieces of ${size}: ${command}`);
        assert.ok(commands.length > 0 && cut.every(name => /^AT\+?\w*$/.test(name) || name === 'a line that is not a setting'));
    }
    const file = 'AT+WATCHDOG=8\r\nAT+TL_OFFSET=60\nAT+LED_ENABLE=1\r\nOK\r\n';
    const adsbee = receiver(() => ['OK\r\n']);
    const result = await restoreSettingsText(adsbee, file);
    same(adsbee.sent, ['AT+WATCHDOG=8', 'AT+LED_ENABLE=1', SAVE]);
    same(result, { ...CHANGE_NONE, done: 2, refused: [], cut: ['AT+TL_OFFSET'] });
    assert.match(restoreSummary(result).text, /incomplete.*AT\+TL_OFFSET skipped/);
});

test('a card that is gone is forgotten', () => {
    for (const src of [PAGE, CONSOLE]) {
        const [method] = /updateFeedCards\(data\) \{[\s\S]*?\n {4}\}\n/.exec(src);
        const cards = [];
        class MetricCard {
            constructor(container, label) { this.label = label; this.destroyed = 0; cards.push(this); }
            update() { }
            destroy() { if (this.destroyed++) throw new Error('removeChild: not a child'); }
        }
        const page = vm.runInNewContext(`({ cards: { feed: {} }, feedSlotMap: {}, updateFeedReceiverIds() { }, ${method} })`,
            { MetricCard, document: { getElementById: () => ({}) } });
        for (const data of [{ a: 1 }, { 'mqtt#0': 1 }, { 'mqtt#0': 1 }, { a: 1 }]) page.updateFeedCards(data);
        same(Object.keys(page.cards.feed), ['a']);
        same(cards.map(card => [card.label, card.destroyed]), [['a', 1], ['mqtt#0', 1], ['a', 0]]);
    }
});

test('watchdog timeouts from older firmware become the nearest valid one', () => {
    for (const [stored, sent] of [[0, 0], [1, 7], [6, 7], [7, 7], [8, 8], [9, 8], [10, 8], [4295, 8], [4294967295, 8]]) {
        assert.strictEqual(restoredCommand(`AT+WATCHDOG=${stored}`), `AT+WATCHDOG=${sent}`);
        assert.strictEqual(restoredCommand(`AT+WATCHDOG=${stored}\r`), `AT+WATCHDOG=${sent}`);
    }
});

test('other lines are sent as they are', () => {
    for (const line of ['AT+WATCHDOG?', 'AT+WATCHDOG=TEST', 'AT+TL_OFFSET=600', 'AT+WIFI_STA=1,AT+WATCHDOG=10,pw', 'AT+HOSTNAME=bee\r']) {
        assert.strictEqual(restoredCommand(line), line);
    }
});
