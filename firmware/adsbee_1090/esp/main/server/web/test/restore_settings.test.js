// Tests for restoring a settings file on the 1090's web page and in the 1090 console: lines this firmware would refuse.
// Runs in CI (web_ui_test job).
// Run: node --test firmware/adsbee_1090/esp/main/server/web/test/restore_settings.test.js
'use strict';
const test = require('node:test');
const assert = require('node:assert');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const REPO = path.join(__dirname, '../../../../../../..');
const BLOCK = /\/\/ BEGIN RESTORED_COMMAND[\s\S]*?\/\/ END RESTORED_COMMAND/;
const PAGE = fs.readFileSync(path.join(__dirname, '../adsbee.js'), 'utf8');
const CONSOLE = fs.readFileSync(path.join(REPO, 'software/adsbee_1090_console/adsbee_1090_console.html'), 'utf8');
const restoredCommand = vm.runInNewContext(`${BLOCK.exec(PAGE)[0]}\nrestoredCommand;`);

test('the console has the page\'s code, and both use it', () => {
    assert.strictEqual(BLOCK.exec(CONSOLE)[0], BLOCK.exec(PAGE)[0],
        'Re-copy the RESTORED_COMMAND block from adsbee.js into software/adsbee_1090_console/adsbee_1090_console.html');
    for (const src of [PAGE, CONSOLE]) assert.match(src, /sendCmd\(restoredCommand\(command\) \+ '\\r\\n'/);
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
