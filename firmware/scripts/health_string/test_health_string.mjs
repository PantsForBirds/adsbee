// Both Web Consoles read every string as health_string.py does. Run: node --test test_health_string.mjs
import assert from 'node:assert';
import { execFileSync } from 'node:child_process';
import { readFileSync } from 'node:fs';
import { test } from 'node:test';

const path = (file) => new URL(file, import.meta.url).pathname;
const block = (name) => readFileSync(path(`../../../software/${name}/${name}.html`), 'utf8')
    .match(/BEGIN health string[^]*?<script>([^]*?)<\/script>/)[1];
const script = block('adsbee_1090_console');
const module = { exports: {} };
new Function('module', script)(module);
const { report } = module.exports;

const python = (lines) => execFileSync('python3', ['-B', path('health_string.py')], { input: lines.join('\n') })
    .toString().split('\n\n').filter(Boolean);

test('both consoles carry the same decoder', () => {
    assert.strictEqual(block('adsbee_1421_console'), script);
});

test('the consoles and the Python script say the same', () => {
    const vectors = (file) => readFileSync(path(file), 'utf8').trim().split('\n').map((line) => 'HS=' + line.split(' ')[1]);
    const strings = [...vectors('vectors.txt'), ...vectors('vectors_1090.txt')];
    assert.ok(strings.length >= 100);
    const damaged = strings.flatMap((s) => [s.slice(0, -1), ...['0', '2', 'B', 'Z', 'a', '_'].map((c) => 'HS=' + c + s.slice(4)),
        s.toLowerCase(), s + 'a', s.slice(0, 9) + (s[9] === 'A' ? 'B' : 'A') + s.slice(10)]);
    const all = [...strings, ...damaged];
    const expected = python(all);
    assert.strictEqual(expected.length, all.length);
    all.forEach((s, i) => assert.strictEqual(report(s), expected[i], s));
});
