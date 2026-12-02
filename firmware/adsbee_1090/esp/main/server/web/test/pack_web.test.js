// The build's pack_web.py: index.html with its stylesheet and scripts inline, gzipped the same way every time.
const test = require('node:test');
const assert = require('node:assert');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const zlib = require('node:zlib');
const { execFileSync } = require('node:child_process');

const WEB = path.join(__dirname, '..');
const read = (name) => fs.readFileSync(path.join(WEB, name), 'utf8');

function pack(name) {
    const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'pack_web-'));
    try {
        const out = path.join(dir, 'out.gz');
        execFileSync('python3', [path.join(WEB, '../pack_web.py'), path.join(WEB, name), out]);
        return fs.readFileSync(out);
    } finally {
        fs.rmSync(dir, { recursive: true });
    }
}

test('index.html is packed with every local stylesheet and script inline', () => {
    const page = zlib.gunzipSync(pack('index.html')).toString('utf8');
    assert.ok(!/<link rel="stylesheet"|<script src=/.test(page), 'a file is still loaded by URL');
    for (const name of ['style.css', 'ota_updater.js', 'firmware_release.js', 'adsbee.js', 'settings.js']) {
        assert.ok(read('index.html').includes(`"${name}"`), `${name} is not in index.html`);
        assert.ok(page.includes(read(name)), `${name} is not inline`);
    }
    // The inlined page parses into the same elements: one more <style>, the same number of scripts.
    const count = (text, tag) => text.split(`</${tag}>`).length - 1;
    assert.strictEqual(count(page, 'script'), count(read('index.html'), 'script'));
    assert.strictEqual(count(page, 'style'), count(read('index.html'), 'style') + 1);
});

test('other files are gzipped unchanged, with no time or name in the header', () => {
    const gz = pack('fisb.js');
    assert.strictEqual(zlib.gunzipSync(gz).toString('utf8'), read('fisb.js'));
    assert.deepStrictEqual([...gz.subarray(3, 8)], [0, 0, 0, 0, 0]);
    assert.ok(gz.equals(pack('fisb.js')));
});
