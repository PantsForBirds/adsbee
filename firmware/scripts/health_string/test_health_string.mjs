// The ADSBee 1421 Web Console reads every string as health_string.py does. Run: node --test test_health_string.mjs
import assert from 'node:assert';
import { execFileSync } from 'node:child_process';
import { readFileSync } from 'node:fs';
import { test } from 'node:test';

const path = (file) => new URL(file, import.meta.url).pathname;
const html = readFileSync(path('../../../software/adsbee_1421_console/adsbee_1421_console.html'), 'utf8');
const script = html.match(/BEGIN health string[^]*?<script>([^]*?)<\/script>/)[1];
const module = { exports: {} };
new Function('module', script)(module);
const { report } = module.exports;

const python = (lines) => execFileSync('python3', ['-B', path('health_string.py')], { input: lines.join('\n') })
    .toString().split('\n\n').filter(Boolean);

test('the console and the Python script say the same', () => {
    const strings = readFileSync(path('vectors.txt'), 'utf8').trim().split('\n').map((line) => 'HS=' + line.split(' ')[1]);
    assert.ok(strings.length >= 50);
    const damaged = strings.flatMap((s) => [s.slice(0, -1), s.replace('HS=1', 'HS=2'), s.replace('HS=1', 'HS=0'),
        s.toLowerCase(), s + 'a', s.slice(0, 9) + (s[9] === 'A' ? 'B' : 'A') + s.slice(10)]);
    const all = [...strings, ...damaged];
    const expected = python(all);
    assert.strictEqual(expected.length, all.length);
    all.forEach((s, i) => assert.strictEqual(report(s), expected[i], s));
});
