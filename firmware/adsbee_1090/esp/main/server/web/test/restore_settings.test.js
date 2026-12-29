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
let now = 0;  // Timeouts pass at once: every wait moves this clock.
const { restoredCommand, parseReply, readSettings, parseSettingsFile, restoreSettingsText, restoreSummary } =
    vm.runInNewContext(`${BLOCK.exec(PAGE)[0]}
        ({ restoredCommand, parseReply, readSettings, parseSettingsFile, restoreSettingsText, restoreSummary });`,
    { Date: { now: () => now }, setTimeout: (done, ms) => { now += ms; setImmediate(done); }, Error, Promise });
const same = (actual, expected) => assert.deepStrictEqual(JSON.parse(JSON.stringify(actual)), expected);

const SETTINGS = ['AT+BAUD_RATE=COMMS_UART,115200', 'AT+FEED=0,feed.example.com,30004,1,BEAST', 'AT+FEED=1,-,0,0,NONE',
    'AT+HOSTNAME=attic', 'AT+WIFI_STA=1,OK corral,caf\u00e9 ERROR ', 'AT+WATCHDOG=8'];
const DUMP = SETTINGS.map(line => line + '\r\n').join('') + 'OK\r\n';

/** A receiver behind the page's ADSBeeAT: answer(command, times sent) gives the pieces of its reply. */
function receiver(answer) {
    const sent = [];
    return {
        sent,
        messageQueue: [],
        async sendCmd(text) {
            assert.ok(text.endsWith('\r\n'));
            const command = text.slice(0, -2);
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

test('a restore sends every line and saves at the end', async () => {
    const adsbee = receiver(() => ['+X: changed\r', '\nO', 'K\r\n']);
    const progress = [];
    const result = await restoreSettingsText(adsbee, SETTINGS.join('\n') + '\n', (done) => progress.push(done));
    same(adsbee.sent, [...SETTINGS, 'AT+SETTINGS=SAVE']);
    same(progress, [1, 2, 3, 4, 5, 6]);
    same(result, { done: 6, refused: [], cut: [] });
    same(restoreSummary(result), { text: '6 settings restored and saved.', failed: false });
});

test('a refused line gets a second try, is listed without its values, and does not stop the rest', async () => {
    const adsbee = receiver((command, n) => {
        if (command.startsWith('AT+FEED=0') && n === 1) return ['ERROR Not enough RAM\r\n'];
        if (command.startsWith('AT+WIFI_STA')) return ['ERROR Too', ' long.\r\n'];
        if (command.startsWith('AT+NEW')) return ['CppAT::ParseMessage: Unable to match AT command NEW.\r\n'];
        return ['OK\r\n'];
    });
    const result = await restoreSettingsText(adsbee, [...SETTINGS, 'AT+NEW=1', 'hello'].join('\n'));
    same(adsbee.sent, [...SETTINGS, 'AT+NEW=1', SETTINGS[1], SETTINGS[4], 'AT+NEW=1', 'AT+SETTINGS=SAVE']);
    same(result, { done: 5, cut: [], refused: ['a line that is not a setting', 'AT+WIFI_STA: Too long.',
        'AT+NEW: Unable to match AT command NEW.'] });
    const { text, failed } = restoreSummary(result);
    assert.ok(failed);
    assert.match(text, /^5 settings restored and saved\. 3 refused: /);
    assert.doesNotMatch(text, /corral|caf/);
});

test('a lost answer is asked for again; without one nothing is saved', async () => {
    const once = receiver((command, n) => (command === SETTINGS[2] && n === 1 ? [] : ['OK\r\n']));
    same(await restoreSettingsText(once, SETTINGS.join('\n')), { done: 6, refused: [], cut: [] });
    const gone = receiver((command) => (command === SETTINGS[2] ? [] : ['OK\r\n']));
    await assert.rejects(restoreSettingsText(gone, SETTINGS.join('\n')), /did not answer after 2 of 6 settings\. Nothing was saved/);
    assert.ok(!gone.sent.includes('AT+SETTINGS=SAVE'));
    const refusing = receiver(() => ['ERROR no\r\n']);
    await assert.rejects(restoreSettingsText(refusing, 'AT+A=1\n'), /refused every line \(AT\+A: no\)/);
    assert.ok(!refusing.sent.includes('AT+SETTINGS=SAVE'));
    await assert.rejects(restoreSettingsText(refusing, '\n'), /no settings/);
});

test('a save that fails is not reported as saved', async () => {
    for (const answer of [['ERROR Error while writing to EEPROM.\r\n'], []]) {
        const adsbee = receiver((command) => (command === 'AT+SETTINGS=SAVE' ? answer : ['OK\r\n']));
        await assert.rejects(restoreSettingsText(adsbee, SETTINGS.join('\n')), /in use, but .* did not confirm saving/);
    }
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
    same(adsbee.sent, ['AT+WATCHDOG=8', 'AT+LED_ENABLE=1', 'AT+SETTINGS=SAVE']);
    same(result, { done: 2, refused: [], cut: ['AT+TL_OFFSET'] });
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
