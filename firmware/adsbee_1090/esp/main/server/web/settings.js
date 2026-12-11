// Settings GUI for the ADSBee web pages.
//
// The engine between the BEGIN/END SHARED SETTINGS ENGINE markers is shared with the
// ADSBee 1421 console (software/adsbee_1421_console/adsbee_1421_console.html), where it
// is vendored verbatim between matching markers. Edit it here, then re-copy the block.
//
// Everything below the shared block is 1090-specific: the settings schema, the console
// websocket transport, and the tab glue.

// ══════════ BEGIN SHARED SETTINGS ENGINE ══════════

// Schema-driven settings form. Each schema entry describes one AT command:
//
//   {
//     cmd: 'WIFI_STA',              // AT+<cmd> (no '+' appears in responses: "WIFI_STA=...")
//     label: 'WiFi Station',
//     group: 'Network',             // form section; sections appear in first-use order
//     help: 'Join an existing WiFi network.',
//     tip: 'Details shown on hover.',   // optional; the help line gets a dotted underline
//     disconnects: true,            // warn before saving; saved last; SAVE timeout tolerated
//     experimental: true,           // badge the entry: the feature is not yet stable
//     query: { expect: /^WIFI_STA=/, quietMs: 350, timeoutMs: 3000 },  // all optional
//     fields: [ { id, label, type, ... } ],
//     parse(lines) { ... },         // optional; default: positional split of first matching line
//     parseJson(raw) { ... },       // optional; maps this entry's value from the bulk
//                                   // AT+SETTINGS?JSON dump; default: positional array
//                                   // mapped onto fields (writeOnly fields excluded)
//     build(values, dirtyIds) {...},// optional; default: 'AT+<cmd>=' + all args joined by ','
//     async afterWrite(values) {...}// optional; awaited right after this entry's commands
//                                   // succeed, before AT+SETTINGS=SAVE (e.g. the 1421
//                                   // reopens its serial port after a baud change)
//   }
//
// Field types:
//   bool     checkbox, canonical true/false, written as 1/0
//   int      number input; optional min/max
//   float    number input; optional min/max
//   string   text input; optional maxLen
//   password password input; writeOnly: true means the device never returns the real
//            value, so it is only dirty (and only written) when the user types one
//   enum     select; options: ['A','B'] or [{value, label}]
//   bitmask  checkbox group; options: [{bit, label}]; canonical number
//   hex      text input for hex values (no 0x prefix); optional maxVal
//   display  read-only informational value populated by parse(); never written
// Fields may declare visibleIf(values) to show/hide based on sibling values,
// note: '...' for a hint line under the input, and validate(value, values) returning an
// error message (or '') for checks beyond the type's own; values holds the entry's field
// values. lockOffIf(deviceValues) (bool) and lockOffBits(deviceValues) (bitmask) stop the
// user from turning a setting or option on while still allowing it to be turned off;
// entries may declare notice(deviceValues), a line under the help text explaining such a
// lock.
//
// To expose a new AT command in the GUI, add one entry to the product's schema array.

// Strips a single trailing "(ANNOTATION)" from a query response arg, e.g.
// "115200(COMMS_UART)" -> "115200". Values that are themselves parenthesized
// ("(device serial)") survive one strip only if an annotation follows them.
function atStripAnnotation(arg) {
    return arg.replace(/\([^()]*\)\s*$/, '').trim();
}

// Splits the text after the first '=' on commas. AT args cannot contain commas
// (there is no quoting), so a plain split is exact.
function atSplitArgs(line) {
    const eq = line.indexOf('=');
    return (eq < 0 ? line : line.slice(eq + 1)).split(',').map(s => s.trim());
}

class SettingsEngine {
    // config: { schema, transport, formEl, statusEl, saveBtn, refreshBtn, bulkQuery }
    // transport contract: sendCommand(cmd, {expect, terminator: 'ok'|'quiet', quietMs,
    // timeoutMs}) -> Promise<string[] of trimmed body lines>; rejects on a whole-line
    // 'ERROR ...' response or timeout.
    // bulkQuery (optional): { command: 'AT+SETTINGS?JSON', expect: /^SETTINGS=/,
    // timeoutMs, attempts } reads every setting in one round trip, keyed by AT command.
    // A lost or cut-short dump is retried. Firmware that answers ERROR, and entries
    // missing from the dump, fall back to one query per entry.
    constructor(config) {
        this.schema = config.schema;
        this.transport = config.transport;
        this.bulkQuery = config.bulkQuery || null;
        this.formEl = config.formEl;
        this.statusEl = config.statusEl;
        this.saveBtn = config.saveBtn;
        this.refreshBtn = config.refreshBtn;
        this.deviceValues = {};   // cmd -> {fieldId: canonical value} from the last read
        this.readOk = {};         // cmd -> bool; entries that failed to read stay disabled
        this.busy = false;
        this.rendered = false;
        this.gen = 0;             // bumped by abort(); in-flight refresh/save loops bail when stale
        this.saveBtn.addEventListener('click', () => this.save());
        this.refreshBtn.addEventListener('click', () => {
            if (this.dirtyEntries().length > 0 &&
                !confirm('Discard unsaved changes and re-read settings from the device?')) {
                return;
            }
            this.refresh();
        });
    }

    // ── Rendering ──

    render() {
        if (this.rendered) return;
        this.rendered = true;
        const groups = new Map();
        for (const entry of this.schema) {
            if (!groups.has(entry.group)) {
                const groupEl = document.createElement('div');
                groupEl.className = 'settings-group';
                const title = document.createElement('div');
                title.className = 'settings-group-title';
                title.textContent = entry.group;
                groupEl.appendChild(title);
                this.formEl.appendChild(groupEl);
                groups.set(entry.group, groupEl);
            }
            groups.get(entry.group).appendChild(this._renderEntry(entry));
        }
        this._updateDirtyUI();
    }

    _renderEntry(entry) {
        const el = document.createElement('div');
        el.className = 'settings-entry';
        el.id = `settings-entry-${entry.cmd}`;

        const header = document.createElement('div');
        header.className = 'settings-entry-header';
        const label = document.createElement('span');
        label.className = 'settings-entry-label';
        label.textContent = entry.label;
        header.appendChild(label);
        if (entry.disconnects) {
            const badge = document.createElement('span');
            badge.className = 'settings-danger';
            badge.textContent = 'may drop connection';
            header.appendChild(badge);
        }
        if (entry.experimental) {
            const badge = document.createElement('span');
            badge.className = 'settings-experimental';
            badge.textContent = 'experimental';
            header.appendChild(badge);
        }
        const status = document.createElement('span');
        status.className = 'settings-entry-status';
        status.id = `settings-status-${entry.cmd}`;
        header.appendChild(status);
        el.appendChild(header);

        if (entry.help) {
            const help = document.createElement('div');
            help.className = 'settings-help';
            help.textContent = entry.help;
            if (entry.tip) {
                help.title = entry.tip;
                help.style.cursor = 'help';
                help.style.textDecoration = 'underline dotted';
            }
            el.appendChild(help);
        }

        if (entry.notice) {
            const notice = document.createElement('div');
            notice.className = 'settings-note';
            notice.id = `settings-notice-${entry.cmd}`;
            el.appendChild(notice);
        }

        for (const field of entry.fields) {
            el.appendChild(this._renderField(entry, field));
        }
        return el;
    }

    _renderField(entry, field) {
        const row = document.createElement('div');
        row.className = 'settings-field';
        row.id = `settings-field-${entry.cmd}-${field.id}`;
        const label = document.createElement('label');
        label.textContent = field.label;
        row.appendChild(label);

        const inputId = SettingsEngine.inputId(entry, field);
        let input;
        switch (field.type) {
            case 'bool':
                input = document.createElement('input');
                input.type = 'checkbox';
                row.classList.add('settings-field-inline');
                break;
            case 'int':
            case 'float':
                input = document.createElement('input');
                input.type = 'number';
                if (field.min !== undefined) input.min = field.min;
                if (field.max !== undefined) input.max = field.max;
                input.step = field.step !== undefined ? field.step : (field.type === 'float' ? 'any' : '1');
                break;
            case 'enum': {
                input = document.createElement('select');
                for (const opt of field.options) {
                    const o = document.createElement('option');
                    o.value = typeof opt === 'object' ? opt.value : opt;
                    o.textContent = typeof opt === 'object' ? opt.label : opt;
                    input.appendChild(o);
                }
                break;
            }
            case 'bitmask': {
                input = document.createElement('div');
                input.className = 'settings-bitmask';
                for (const opt of field.options) {
                    const optLabel = document.createElement('label');
                    const cb = document.createElement('input');
                    cb.type = 'checkbox';
                    cb.dataset.bit = opt.bit;
                    optLabel.appendChild(cb);
                    optLabel.appendChild(document.createTextNode(' ' + opt.label));
                    input.appendChild(optLabel);
                }
                break;
            }
            case 'display':
                input = document.createElement('span');
                input.className = 'settings-display';
                input.textContent = '—';
                break;
            case 'password':
                input = document.createElement('input');
                input.type = 'password';
                if (field.placeholder) input.placeholder = field.placeholder;
                if (field.maxLen) input.maxLength = field.maxLen;
                break;
            default:  // string, hex
                input = document.createElement('input');
                input.type = 'text';
                if (field.placeholder) input.placeholder = field.placeholder;
                if (field.maxLen) input.maxLength = field.maxLen;
                break;
        }
        input.id = inputId;
        if (field.type !== 'display') {
            input.addEventListener('input', () => this._onFieldChanged(entry));
            input.addEventListener('change', () => this._onFieldChanged(entry));
        }
        row.appendChild(input);

        if (field.note) {
            const note = document.createElement('div');
            note.className = 'settings-note';
            note.textContent = field.note;
            row.appendChild(note);
        }
        const err = document.createElement('div');
        err.className = 'settings-error';
        err.id = `settings-error-${entry.cmd}-${field.id}`;
        row.appendChild(err);
        return row;
    }

    static inputId(entry, field) { return `settings-input-${entry.cmd}-${field.id}`; }

    _input(entry, field) { return document.getElementById(SettingsEngine.inputId(entry, field)); }

    _onFieldChanged(entry) {
        this._updateVisibility(entry);
        this._applyLocks(entry);
        this._updateDirtyUI();
    }

    // Disables options the device says can't be turned on (see lockOffIf / lockOffBits);
    // ones that are on stay enabled so they can be turned off.
    _applyLocks(entry) {
        const device = this.deviceValues[entry.cmd];
        if (!device || !this.readOk[entry.cmd]) return;
        for (const field of entry.fields) {
            const input = this._input(entry, field);
            if (field.type === 'bool' && field.lockOffIf) {
                input.disabled = !input.checked && !!field.lockOffIf(device);
            } else if (field.type === 'bitmask' && field.lockOffBits) {
                const bits = field.lockOffBits(device);
                for (const cb of input.querySelectorAll('input[type="checkbox"]')) {
                    cb.disabled = !cb.checked && (bits & parseInt(cb.dataset.bit, 10)) !== 0;
                }
            }
        }
        const notice = document.getElementById(`settings-notice-${entry.cmd}`);
        if (notice) notice.textContent = (entry.notice && entry.notice(device)) || '';
    }

    // ── Values ──

    // Reads the canonical value of one field from the DOM. Returns undefined for
    // display fields and for blank numeric inputs.
    _readField(entry, field) {
        const input = this._input(entry, field);
        switch (field.type) {
            case 'bool': return input.checked;
            case 'int': return input.value === '' ? undefined : parseInt(input.value, 10);
            case 'float': return input.value === '' ? undefined : parseFloat(input.value);
            case 'bitmask': {
                let mask = 0;
                for (const cb of input.querySelectorAll('input[type="checkbox"]')) {
                    if (cb.checked) mask |= parseInt(cb.dataset.bit, 10);
                }
                return mask;
            }
            case 'display': return undefined;
            case 'hex': return input.value.trim().replace(/^0x/i, '').toUpperCase();
            default: return input.value;
        }
    }

    _writeField(entry, field, value) {
        const input = this._input(entry, field);
        switch (field.type) {
            case 'bool': input.checked = !!value; break;
            case 'bitmask':
                for (const cb of input.querySelectorAll('input[type="checkbox"]')) {
                    cb.checked = (value & parseInt(cb.dataset.bit, 10)) !== 0;
                }
                break;
            case 'display': input.textContent = value === undefined ? '—' : String(value); break;
            default: input.value = value === undefined ? '' : String(value); break;
        }
    }

    entryValues(entry) {
        const values = {};
        for (const field of entry.fields) {
            if (field.type === 'display') continue;
            values[field.id] = this._readField(entry, field);
        }
        return values;
    }

    _fieldIsDirty(entry, field) {
        if (field.type === 'display') return false;
        const current = this._readField(entry, field);
        if (field.writeOnly) return current !== '' && current !== undefined;
        const device = (this.deviceValues[entry.cmd] || {})[field.id];
        if (device === undefined) return false;  // never read; nothing to compare against
        return current !== device;
    }

    entryDirtyFields(entry) {
        const dirty = new Set();
        for (const field of entry.fields) {
            if (this._fieldIsDirty(entry, field)) dirty.add(field.id);
        }
        return dirty;
    }

    dirtyEntries() {
        return this.schema.filter(e => this.readOk[e.cmd] && this.entryDirtyFields(e).size > 0);
    }

    _updateVisibility(entry) {
        if (!entry.fields.some(f => f.visibleIf)) return;
        const values = this.entryValues(entry);
        for (const field of entry.fields) {
            if (!field.visibleIf) continue;
            const row = document.getElementById(`settings-field-${entry.cmd}-${field.id}`);
            row.style.display = field.visibleIf(values) ? '' : 'none';
        }
    }

    _updateDirtyUI() {
        let dirtyCount = 0;
        for (const entry of this.schema) {
            const dirty = this.readOk[entry.cmd] ? this.entryDirtyFields(entry) : new Set();
            dirtyCount += dirty.size > 0 ? 1 : 0;
            for (const field of entry.fields) {
                const row = document.getElementById(`settings-field-${entry.cmd}-${field.id}`);
                if (row) row.classList.toggle('dirty', dirty.has(field.id));
            }
        }
        this.saveBtn.disabled = this.busy || dirtyCount === 0;
        this.saveBtn.textContent = dirtyCount > 0 ? `Save (${dirtyCount})` : 'Save';
        this.refreshBtn.disabled = this.busy;
    }

    _setEntryEnabled(entry, enabled) {
        for (const field of entry.fields) {
            const input = this._input(entry, field);
            if (!input || field.type === 'display') continue;
            if (field.type === 'bitmask') {
                for (const cb of input.querySelectorAll('input')) cb.disabled = !enabled;
            } else {
                input.disabled = !enabled;
            }
        }
    }

    _entryStatus(entry, text, isError) {
        const el = document.getElementById(`settings-status-${entry.cmd}`);
        el.textContent = text;
        el.classList.toggle('error', !!isError);
    }

    _status(text) { this.statusEl.textContent = text; }

    // ── Default parse/build ──

    // Positional parse: first line matching the query regex, args mapped onto fields in
    // declared order. writeOnly fields consume a position but their value is discarded.
    _defaultParse(entry, lines) {
        if (lines.length === 0) return null;
        const args = atSplitArgs(lines[0]).map(atStripAnnotation);
        const values = {};
        entry.fields.forEach((field, i) => {
            if (i >= args.length) return;
            if (field.writeOnly) return;
            values[field.id] = this._coerce(field, args[i]);
        });
        return values;
    }

    _coerce(field, str) {
        switch (field.type) {
            case 'bool': return str === '1';
            case 'int': return parseInt(str, 10);
            case 'float': return parseFloat(str);
            case 'bitmask': return parseInt(str, /^0x/i.test(str) ? 16 : 10);
            case 'hex': return str.replace(/^0x/i, '').toUpperCase();
            default: return str;
        }
    }

    // Maps one command's value from the bulk JSON dump (an array in field order,
    // writeOnly fields excluded; a scalar counts as a one-element array) onto canonical
    // field values.
    _defaultParseJson(entry, raw) {
        const args = Array.isArray(raw) ? raw : [raw];
        const fields = entry.fields.filter(f => !f.writeOnly);
        const values = {};
        fields.forEach((field, i) => {
            if (i < args.length) values[field.id] = this._coerceJson(field, args[i]);
        });
        return values;
    }

    // JSON values arrive typed (numbers, booleans) unlike line-parse strings.
    _coerceJson(field, v) {
        switch (field.type) {
            case 'bool': return v === true || v === 1 || v === '1';
            case 'int':
            case 'float': return typeof v === 'number' ? v : parseFloat(v);
            case 'bitmask': return typeof v === 'number' ? v : parseInt(v, /^0x/i.test(v) ? 16 : 10);
            case 'hex': return String(v).replace(/^0x/i, '').toUpperCase();
            case 'display': return v;
            default: return String(v);
        }
    }

    _formatArg(field, value) {
        if (field.type === 'bool') return value ? '1' : '0';
        if (value === undefined) return '';
        return String(value);
    }

    _defaultBuild(entry, values) {
        const parts = entry.fields
            .filter(f => f.type !== 'display')
            .map(f => this._formatArg(f, values[f.id]));
        // Trailing writeOnly fields left blank (e.g. an untouched password) are omitted so
        // the device keeps its stored value instead of receiving an empty arg.
        const fields = entry.fields.filter(f => f.type !== 'display');
        while (parts.length > 0 && fields[parts.length - 1].writeOnly && parts[parts.length - 1] === '') {
            parts.pop();
        }
        return [`AT+${entry.cmd}=${parts.join(',')}`];
    }

    // ── Validation ──

    // Returns true if all dirty fields of the entry hold sendable values; marks
    // per-field inline errors otherwise.
    _validateEntry(entry, dirty) {
        let ok = true;
        for (const field of entry.fields) {
            const errEl = document.getElementById(`settings-error-${entry.cmd}-${field.id}`);
            errEl.textContent = '';
            if (!dirty.has(field.id)) continue;
            const value = this._readField(entry, field);
            let msg = '';
            if ((field.type === 'int' || field.type === 'float')) {
                if (value === undefined || Number.isNaN(value)) msg = 'Enter a number.';
                else if (field.min !== undefined && value < field.min) msg = `Minimum is ${field.min}.`;
                else if (field.max !== undefined && value > field.max) msg = `Maximum is ${field.max}.`;
            } else if (typeof value === 'string') {
                if (/[,\r\n]/.test(value)) msg = 'Commas and line breaks are not allowed.';
                else if (field.maxLen && value.length > field.maxLen) msg = `Maximum ${field.maxLen} characters.`;
                else if (field.type === 'hex' && value !== '' && !/^[0-9A-F]+$/.test(value)) msg = 'Enter a hex value.';
            }
            if (!msg && field.validate) msg = field.validate(value, this.entryValues(entry)) || '';
            if (msg) { errEl.textContent = msg; ok = false; }
        }
        return ok;
    }

    // ── Refresh ──

    // Stops the in-flight refresh/save loop after its current command completes, e.g.
    // when the settings tab is left mid-read.
    abort() { this.gen++; }

    async refresh() {
        if (this.busy) return;
        this.busy = true;
        const gen = ++this.gen;
        this._updateDirtyUI();
        try {
            let covered = null;
            if (this.bulkQuery) {
                const bulk = await this._refreshFromBulk(gen);
                if (gen !== this.gen) return;
                if (bulk.error) {
                    // The dump never arrived intact. Querying ~20 commands one by one over the
                    // same lossy link fails the same way and takes far longer, so stop here.
                    for (const entry of this.schema) this._markReadFailed(entry, bulk.error);
                    this._status(`Could not read settings: ${bulk.error} Press Refresh to try again.`);
                    return;
                }
                covered = bulk.covered;  // null: firmware without the dump, query everything
            }
            const remaining = this.schema.filter(e => !covered || !covered.has(e.cmd));
            let index = 0;
            for (const entry of remaining) {
                index++;
                this._status(`Reading ${index}/${remaining.length}…`);
                await this._refreshEntry(entry);
                if (gen !== this.gen) return;
            }
            const failed = this.schema.filter(e => !this.readOk[e.cmd]).length;
            this._status(failed === 0 ? 'Settings loaded.' : `Settings loaded (${failed} failed to read).`);
        } finally {
            this.busy = false;
            this._updateDirtyUI();
        }
    }

    // Reads every setting in one round trip via the bulk JSON dump. Returns
    // { covered: Set of cmds populated } on success, { covered: null } when the firmware
    // answers ERROR (it predates AT+SETTINGS?JSON), or { error } when no attempt produced
    // a complete dump.
    async _refreshFromBulk(gen) {
        const attempts = this.bulkQuery.attempts ?? 3;
        let error = 'no response.';
        for (let attempt = 1; attempt <= attempts; attempt++) {
            if (gen !== this.gen) return { error: 'aborted.' };
            this._status(attempt === 1 ? 'Reading settings…' : `Reading settings (attempt ${attempt}/${attempts})…`);
            let lines;
            try {
                lines = await this.transport.sendCommand(this.bulkQuery.command, {
                    expect: this.bulkQuery.expect,
                    terminator: 'ok',
                    timeoutMs: this.bulkQuery.timeoutMs ?? 3000,
                });
            } catch (e) {
                if (/^ERROR/.test(e.message)) return { covered: null };
                error = e.message;
                continue;
            }
            const json = SettingsEngine.parseBulkLines(lines, this.bulkQuery.expect);
            if (!json) {
                error = 'the settings dump arrived incomplete.';
                continue;
            }
            const covered = new Set();
            for (const entry of this.schema) {
                const raw = json[entry.cmd];
                if (raw === undefined) continue;
                const values = entry.parseJson ? entry.parseJson(raw) : this._defaultParseJson(entry, raw);
                if (!values) continue;
                this._applyEntryValues(entry, values);
                covered.add(entry.cmd);
            }
            return { covered };
        }
        return { error };
    }

    // Returns the JSON object from the first dump line that parses, or null. A line cut
    // short or broken up by interleaved log output fails to parse and is skipped.
    static parseBulkLines(lines, expect) {
        for (const line of lines) {
            if (!expect.test(line)) continue;
            try {
                const json = JSON.parse(line.slice(line.indexOf('=') + 1));
                if (json && typeof json === 'object' && !Array.isArray(json)) return json;
            } catch (e) { /* try the next line */ }
        }
        return null;
    }

    _markReadFailed(entry, message) {
        this.readOk[entry.cmd] = false;
        this._setEntryEnabled(entry, false);
        this._entryStatus(entry, `read failed: ${message}`, true);
    }

    async _refreshEntry(entry) {
        this._entryStatus(entry, '…');
        const query = entry.query || {};
        try {
            const lines = await this.transport.sendCommand(`AT+${entry.cmd}?`, {
                expect: query.expect || new RegExp(`^${entry.cmd}=`),
                terminator: 'quiet',
                quietMs: query.quietMs ?? 350,
                timeoutMs: query.timeoutMs ?? 3000,
            });
            const values = entry.parse ? entry.parse(lines) : this._defaultParse(entry, lines);
            if (!values) throw new Error('No response.');
            this._applyEntryValues(entry, values);
        } catch (e) {
            this._markReadFailed(entry, e.message);
        }
    }

    _applyEntryValues(entry, values) {
        this.deviceValues[entry.cmd] = values;
        for (const field of entry.fields) {
            if (field.writeOnly) { this._writeField(entry, field, ''); continue; }
            this._writeField(entry, field, values[field.id]);
        }
        this.readOk[entry.cmd] = true;
        this._setEntryEnabled(entry, true);
        this._applyLocks(entry);
        this._updateVisibility(entry);
        this._entryStatus(entry, '');
        this._validateEntry(entry, new Set());  // clear stale inline errors
    }

    // ── Save ──

    async save() {
        if (this.busy) return;
        const dirty = this.dirtyEntries();
        if (dirty.length === 0) return;

        // Validate everything up front so a typo doesn't leave a half-applied batch.
        let valid = true;
        for (const entry of dirty) {
            if (!this._validateEntry(entry, this.entryDirtyFields(entry))) valid = false;
        }
        if (!valid) { this._status('Fix the highlighted fields before saving.'); return; }

        const disconnecting = dirty.filter(e => e.disconnects);
        if (disconnecting.length > 0) {
            const names = disconnecting.map(e => e.label).join(', ');
            if (!confirm(`Saving these settings may drop this connection: ${names}.\n\nContinue?`)) return;
        }

        this.busy = true;
        const gen = ++this.gen;
        this._updateDirtyUI();
        let succeeded = 0, failed = 0;
        try {
            // Connection-dropping entries go last so everything else lands first.
            const ordered = [...dirty.filter(e => !e.disconnects), ...disconnecting];
            for (const entry of ordered) {
                if (gen !== this.gen) return;
                this._entryStatus(entry, 'saving…');
                const values = this.entryValues(entry);
                const dirtyIds = this.entryDirtyFields(entry);
                const commands = entry.build ? entry.build(values, dirtyIds)
                                             : this._defaultBuild(entry, values);
                try {
                    for (const cmd of commands) {
                        await this.transport.sendCommand(cmd, { terminator: 'ok', timeoutMs: 5000 });
                    }
                    if (entry.afterWrite) await entry.afterWrite(values);
                    this._entryStatus(entry, 'saved');
                    succeeded++;
                } catch (e) {
                    this._entryStatus(entry, e.message, true);
                    failed++;
                }
            }

            if (succeeded > 0) {
                this._status('Persisting to flash…');
                try {
                    await this.transport.sendCommand('AT+SETTINGS=SAVE', { terminator: 'ok', timeoutMs: 15000 });
                    this._status(failed === 0 ? `Saved ${succeeded} setting${succeeded === 1 ? '' : 's'}.`
                                              : `${succeeded} saved, ${failed} failed — see errors above.`);
                } catch (e) {
                    if (disconnecting.length > 0) {
                        this._status('Settings sent; the connection may have dropped while saving. ' +
                                     'Reconnect and Refresh to verify.');
                    } else {
                        this._status(`Settings applied but AT+SETTINGS=SAVE failed: ${e.message}`);
                    }
                }
            } else {
                this._status('No settings were saved — see errors above.');
            }
        } finally {
            this.busy = false;
        }
        if (gen !== this.gen) return;
        // Re-read everything through the dump so the form shows what the device now holds.
        // If that read fails, keep the save outcome in front of the read error.
        const saveStatus = this.statusEl.textContent;
        await this.refresh();
        if (this.schema.some(e => !this.readOk[e.cmd])) {
            this._status(`${saveStatus} ${this.statusEl.textContent}`);
        }
    }
}

// Constants and schema-entry factories for AT commands shared by both products.

const SETTINGS_PROTOCOLS = ['NONE', 'RAW', 'BEAST', 'BEAST_NO_UAT', 'BEAST_NO_UAT_UPLINK', 'CSBEE',
    'MAVLINK1', 'MAVLINK2', 'GDL90', 'AIRCRAFT_JSON', 'GDL90_NO_UAT_UPLINK', 'AIRCRAFT_JSON_UAT_UPLINK', 'ASTERIX'];
const SETTINGS_LOG_LEVELS = ['SILENT', 'ERRORS', 'WARNINGS', 'INFO'];

// RX_POSITION is identical on both products; the entry is built by a factory so each
// product's schema can reuse it verbatim.
function makeRxPositionEntry() {
    return {
        cmd: 'RX_POSITION', label: 'Receiver Position', group: 'Position',
        help: 'Where the receiver is located, used for range calculations and position decoding.',
        query: { expect: /^(Receiver Position:|Source:|Latitude:|Longitude:|GNSS Altitude:|Barometric Altitude:|Heading:|Speed:|ICAO:)/ },
        fields: [
            {
                id: 'source', label: 'Source', type: 'enum',
                options: [
                    { value: 'NONE', label: 'None' },
                    { value: 'FIXED', label: 'Fixed (enter below)' },
                    { value: 'GNSS', label: 'GNSS receiver' },
                    { value: 'LOWEST', label: 'Lowest tracked aircraft' },
                    { value: 'ICAO', label: 'Aircraft with ICAO address' },
                ],
            },
            { id: 'avail', label: 'Position Status', type: 'display' },
            { id: 'lat', label: 'Latitude (deg)', type: 'float', min: -90, max: 90, visibleIf: v => v.source === 'FIXED' },
            { id: 'lon', label: 'Longitude (deg)', type: 'float', min: -180, max: 180, visibleIf: v => v.source === 'FIXED' },
            { id: 'gnss_alt', label: 'GNSS Altitude (ft)', type: 'int', visibleIf: v => v.source === 'FIXED' },
            { id: 'baro_alt', label: 'Barometric Altitude (ft)', type: 'int', visibleIf: v => v.source === 'FIXED' },
            { id: 'heading', label: 'Heading (deg)', type: 'float', min: 0, max: 359.9, visibleIf: v => v.source === 'FIXED' },
            { id: 'speed', label: 'Speed (kts)', type: 'int', min: 0, visibleIf: v => v.source === 'FIXED' },
            { id: 'icao', label: 'ICAO Address (hex)', type: 'hex', maxLen: 6, visibleIf: v => v.source === 'ICAO' },
        ],
        parse(lines) {
            const values = {};
            for (const l of lines) {
                let m;
                if ((m = l.match(/^Source:\s*(\w+)\s*\[([^\]]*)\]/))) {
                    values.source = m[1];
                    values.avail = m[2];
                } else if ((m = l.match(/^Latitude:\s*(-?[\d.]+)/))) values.lat = parseFloat(m[1]);
                else if ((m = l.match(/^Longitude:\s*(-?[\d.]+)/))) values.lon = parseFloat(m[1]);
                else if ((m = l.match(/^GNSS Altitude:\s*(-?\d+)/))) values.gnss_alt = parseInt(m[1], 10);
                else if ((m = l.match(/^Barometric Altitude:\s*(-?\d+)/))) values.baro_alt = parseInt(m[1], 10);
                else if ((m = l.match(/^Heading:\s*(-?[\d.]+)/))) values.heading = parseFloat(m[1]);
                else if ((m = l.match(/^Speed:\s*(-?\d+)/))) values.speed = parseInt(m[1], 10);
                else if ((m = l.match(/^ICAO:\s*0x([0-9A-Fa-f]+)/))) values.icao = m[1].toUpperCase();
            }
            return values.source === undefined ? null : values;
        },
        build(v) {
            if (v.source === 'FIXED') {
                return [`AT+RX_POSITION=FIXED,${v.lat},${v.lon},${v.gnss_alt},${v.baro_alt},${v.heading},${v.speed}`];
            }
            if (v.source === 'ICAO') return [`AT+RX_POSITION=ICAO,${v.icao}`];
            return [`AT+RX_POSITION=${v.source}`];
        },
    };
}

// MAVLINK_ID is identical on both products.
function makeMavlinkIdEntry() {
    return {
        cmd: 'MAVLINK_ID', label: 'MAVLink IDs', group: 'Reporting',
        help: 'System and component IDs used when reporting via MAVLink protocols.',
        query: { expect: /^(System|Component) ID:/ },
        fields: [
            { id: 'sys', label: 'System ID', type: 'int', min: 1, max: 255 },
            { id: 'comp', label: 'Component ID', type: 'int', min: 1, max: 255 },
        ],
        parse(lines) {
            const values = {};
            for (const l of lines) {
                let m;
                if ((m = l.match(/^System ID:\s*(\d+)/))) values.sys = parseInt(m[1], 10);
                else if ((m = l.match(/^Component ID:\s*(\d+)/))) values.comp = parseInt(m[1], 10);
            }
            return values.sys === undefined ? null : values;
        },
        build(v) { return [`AT+MAVLINK_ID=${v.sys},${v.comp}`]; },
    };
}

// FILTER_DISTANCE_NM is identical on both products.
function makeFilterDistanceEntry() {
    return {
        cmd: 'FILTER_DISTANCE_NM', label: 'Distance Filter', group: 'Reporting',
        help: 'Hide far aircraft from aircraft reports. Raw packets are unfiltered.',
        tip: 'Filtered: aircraft list and map, aircraft JSON, GDL90, MAVLink, CSBee. Unfiltered: Raw, Beast, MLAT and their feeds. Needs a receiver position; aircraft without a position are kept.',
        fields: [
            { id: 'en', label: 'Enabled', type: 'bool' },
            { id: 'nm', label: 'Distance (nm)', type: 'float', min: 0.1, max: 10000, step: 0.1 },
        ],
    };
}

// FILTER_ALTITUDE_FT is identical on both products.
function makeFilterAltitudeEntry() {
    return {
        cmd: 'FILTER_ALTITUDE_FT', label: 'Altitude Filter', group: 'Reporting',
        help: 'Hide aircraft outside an altitude band from aircraft reports. Raw packets are unfiltered.',
        tip: 'Filtered: aircraft list and map, aircraft JSON, GDL90, MAVLink, CSBee. Unfiltered: Raw, Beast, MLAT and their feeds. Uses barometric altitude, else GNSS; aircraft without altitude are kept. Within A of the receiver needs a receiver position.',
        fields: [
            {
                id: 'mode', label: 'Mode', type: 'enum',
                options: [
                    { value: 'OFF', label: 'Off' },
                    { value: 'ABOVE', label: 'At or above A' },
                    { value: 'BELOW', label: 'At or below A' },
                    { value: 'BETWEEN', label: 'Between A and B' },
                    { value: 'NEAR_RX', label: 'Within A above or below the receiver' },
                ],
            },
            { id: 'a', label: 'A (ft)', type: 'int', min: -2000, max: 100000, visibleIf: v => v.mode !== 'OFF' },
            { id: 'b', label: 'B (ft)', type: 'int', min: -2000, max: 100000, visibleIf: v => v.mode === 'BETWEEN' },
        ],
    };
}

// ASTERIX_SAC_SIC is identical on both products.
function makeAsterixSacSicEntry() {
    return {
        cmd: 'ASTERIX_SAC_SIC', label: 'ASTERIX Data Source', group: 'Reporting',
        help: 'System Area Code and System Identification Code sent in every ASTERIX record.',
        query: { expect: /^ASTERIX_SAC_SIC=/ },
        fields: [
            { id: 'sac', label: 'SAC', type: 'int', min: 0, max: 255 },
            { id: 'sic', label: 'SIC', type: 'int', min: 0, max: 255 },
        ],
    };
}

// RX_ENABLE is identical on both products.
function makeRxEnableEntry() {
    return {
        cmd: 'RX_ENABLE', label: 'Receivers', group: 'Radio',
        query: { expect: /^(1090|SubG) Receiver:/ },
        fields: [
            { id: 'r1090', label: '1090 MHz receiver enabled', type: 'bool' },
            { id: 'subg', label: 'Sub-GHz receiver enabled', type: 'bool' },
        ],
        parse(lines) {
            const values = {};
            for (const l of lines) {
                let m;
                if ((m = l.match(/^1090 Receiver:\s*(\w+)/))) values.r1090 = m[1] === 'ENABLED';
                else if ((m = l.match(/^SubG Receiver:\s*(\w+)/))) values.subg = m[1] === 'ENABLED';
            }
            return values.r1090 === undefined ? null : values;
        },
        // Leading empty arg skips the all-receivers override argument.
        build(v) { return [`AT+RX_ENABLE=,${v.r1090 ? 1 : 0},${v.subg ? 1 : 0}`]; },
    };
}

// ══════════ END SHARED SETTINGS ENGINE ══════════

// ─── ADSBee 1090 settings schema ─────────────────────────────────────────────
// Query/write formats mirror the AT callbacks in
// firmware/adsbee_1090/pico/application/comms/at/comms_at.cc — parse() functions are
// pinned to those printf strings.

const SETTINGS_RID_TRANSPORTS = [
    { bit: 1, label: 'Bluetooth 4 (legacy)', name: 'BT4' },
    { bit: 2, label: 'Bluetooth 5 Long Range', name: 'BT5_LR' },
    { bit: 4, label: 'WiFi Beacon', name: 'WIFI_BEACON' },
];

// AT status words, as in RemoteIDGuard::kStatusNames.
const SETTINGS_RID_STATUS_NAMES = {
    BT_SCANNING: 0x1, BT5_LR_SCANNING: 0x2, WIFI_BEACON_SCANNING: 0x4, BLOCKED_NETWORK: 0x8, BLOCKED_RAM: 0x10,
    NOT_IN_BUILD: 0x20, PAUSED_LOW_HEAP: 0x40, TX_BT4: 0x100, TX_BT5_LR: 0x200, TX_WIFI_BEACON: 0x400,
    TX_NO_POSITION: 0x800, TX_BLOCKED: 0x1000, TX_POSITION_SOURCE_NOT_ALLOWED: 0x2000,
};

// Remote ID helpers for the schema below. Status bits: RemoteIDGuard::Status in
// firmware/common/coprocessor/remote_id_guard.hh.
const SETTINGS_RID = {
    // Bits from names joined with '+' (BT4+BT5_LR, NONE), older firmware's 0xXX, or a JSON
    // number. NaN if unreadable.
    parseBits(raw, names) {
        if (typeof raw === 'number') return raw;
        const s = String(raw ?? '').trim();
        if (/^(0x)?[0-9a-f]+$/i.test(s)) return parseInt(s, 16);
        if (s === 'NONE') return 0;
        if (s === 'ALL') return 7;
        let bits = 0;
        for (const name of s.split('+')) {
            if (!(name in names)) return NaN;
            bits |= names[name];
        }
        return bits;
    },
    transportBits(raw) {
        return SETTINGS_RID.parseBits(raw, Object.fromEntries(SETTINGS_RID_TRANSPORTS.map(t => [t.name, t.bit])));
    },
    // Transport names for AT+REMOTE_ID / AT+REMOTE_ID_TX, which take no numbers.
    transportNames(bits) {
        const names = SETTINGS_RID_TRANSPORTS.filter(t => bits & t.bit).map(t => t.name);
        return names.length ? names.join('+') : 'NONE';
    },
    // Transports the device can run with its network interfaces; firmware without the
    // ALLOWED_TRANSPORTS field allows all.
    allowed(v) {
        const a = SETTINGS_RID.transportBits(v.allowed);
        return Number.isNaN(a) ? 7 : a;
    },
    notice(v) {
        const a = SETTINGS_RID.allowed(v);
        if (a === 7) return '';
        return a === 0
            ? 'This ESP32 has no PSRAM: Remote ID can\u2019t run while WiFi is enabled, so the web server keeps enough memory.'
            : 'This ESP32 has no PSRAM: while Ethernet is enabled only the Bluetooth transports can run, so the web server keeps enough memory.';
    },
    statusText(raw, tx) {
        let st = SETTINGS_RID.parseBits(raw, SETTINGS_RID_STATUS_NAMES);
        if (Number.isNaN(st)) return raw;
        // Words show as the hex value, like older firmware.
        if (!/^0x/i.test(raw)) raw = '0x' + st.toString(16).toUpperCase().padStart(tx ? 4 : 2, '0');
        // The low byte is receive state; its blocked bits apply to transmit only with kStatusTxBlocked.
        if (tx) st &= (st & 0x1000) ? 0xFF78 : 0xFF00;
        const parts = [];
        const add = (bit, text) => { if (st & bit) parts.push(text); };
        if (tx) {
            add(0x100, 'Bluetooth 4 advertising');
            add(0x200, 'Bluetooth 5 Long Range advertising');
            add(0x400, 'WiFi Beacon transmitting');
            add(0x800, 'no position');
        } else {
            add(0x1, 'Bluetooth scanning');
            add(0x2, 'Long Range');
            add(0x4, 'WiFi Beacon receiving');
        }
        add(0x40, 'paused: low ESP32 memory');
        add(0x8, 'paused for WiFi/Ethernet (no PSRAM)');
        add(0x20, 'Bluetooth not in this firmware');
        add(0x10, 'not enough ESP32 memory');
        return `${parts.length ? parts.join(', ') : 'idle'} (${raw})`;
    },
    enField() { return { id: 'en', label: 'Enabled', type: 'bool', lockOffIf: v => SETTINGS_RID.allowed(v) === 0 }; },
    transportsField() {
        return {
            id: 'transports', label: 'Transports', type: 'bitmask', options: SETTINGS_RID_TRANSPORTS,
            lockOffBits: v => 7 & ~SETTINGS_RID.allowed(v),
        };
    },
    allowedField() { return { id: 'allowed', label: 'Allowed Transports', type: 'display', visibleIf: () => false }; },
};

// IPv6 text form to 16 bytes, or null: hex groups, one '::', an optional dotted quad at the end. No zone or prefix.
function parseIPv6(str) {
    if (typeof str !== 'string' || !/^[0-9A-Fa-f:.]+$/.test(str)) return null;
    let head = str, tail = '';
    const gap = str.indexOf('::');
    if (gap >= 0) {
        if (str.indexOf('::', gap + 1) >= 0) return null;
        head = str.slice(0, gap);
        tail = str.slice(gap + 2);
    }
    const groups = (part) => {
        if (part === '') return [];
        const out = [];
        const items = part.split(':');
        for (let i = 0; i < items.length; i++) {
            const item = items[i];
            if (i === items.length - 1 && item.includes('.')) {
                const q = item.match(/^(\d{1,3})\.(\d{1,3})\.(\d{1,3})\.(\d{1,3})$/);
                if (!q || q.slice(1).some(o => +o > 255)) return null;
                out.push((+q[1] << 8) | +q[2], (+q[3] << 8) | +q[4]);
            } else {
                if (!/^[0-9A-Fa-f]{1,4}$/.test(item)) return null;
                out.push(parseInt(item, 16));
            }
        }
        return out;
    };
    const h = groups(head), t = groups(tail);
    if (!h || !t) return null;
    if (gap < 0 ? h.length !== 8 : h.length + t.length > 7) return null;
    if (gap >= 0 && head.includes('.')) return null;
    const all = gap < 0 ? h : [...h, ...new Array(8 - h.length - t.length).fill(0), ...t];
    const bytes = [];
    all.forEach(g => bytes.push(g >> 8, g & 0xFF));
    return bytes;
}

// The device's checks for static IPv6 (AT+ETHERNET_IP=IPV6,...), so typos show before anything is written.
const IPV6 = {
    isGlobalOrULA: b => (b[0] & 0xE0) === 0x20 || (b[0] & 0xFE) === 0xFC,
    isLinkLocal: b => b[0] === 0xFE && (b[1] & 0xC0) === 0x80,
    prefixMatch(a, b, len) {
        for (let bit = 0; bit < len; bit++) {
            const m = 0x80 >> (bit % 8);
            if ((a[bit >> 3] & m) !== (b[bit >> 3] & m)) return false;
        }
        return true;
    },
    hostZero(a, len) {
        for (let bit = len; bit < 128; bit++) if (a[bit >> 3] & (0x80 >> (bit % 8))) return false;
        return true;
    },
};

// AT+ETHERNET_IP and AT+WIFI_STA_IP: one line per address family.
//   IPV4,DHCP | IPV4,<ip>,<netmask>,<gateway>,<dns1>,<dns2>
//   IPV6,AUTO | IPV6,<addr>/<prefix>,<gateway>,<dns1>,<dns2>
// The GUI splits the IPv6 address and prefix length into two fields. The device checks everything again; these
// checks catch typos before anything is written. Only the families that changed are written.
function makeStaticIPEntry(cmd, label, help) {
    const quad = /^(25[0-5]|2[0-4]\d|1?\d?\d)(\.(25[0-5]|2[0-4]\d|1?\d?\d)){3}$/;
    const v4Static = v => v.mode === 'STATIC';
    const v6Static = v => v.mode6 === 'STATIC';
    const ids4 = ['ip', 'netmask', 'gateway', 'dns1', 'dns2'];
    const ids6 = ['mode6', 'ip6', 'prefix6', 'gateway6', 'dns6_1', 'dns6_2'];
    const empty4 = { mode: 'DHCP', ip: '', netmask: '', gateway: '', dns1: '', dns2: '' };
    const empty6 = { mode6: 'AUTO', ip6: '', prefix6: '', gateway6: '', dns6_1: '', dns6_2: '' };
    const from4 = (args) => {
        if (!args.length || String(args[0]).trim().toUpperCase() === 'DHCP') return { ...empty4 };
        const values = { mode: 'STATIC' };
        ids4.forEach((id, i) => { values[id] = args[i] || ''; });
        return values;
    };
    const from6 = (args) => {
        if (!args.length || String(args[0]).trim().toUpperCase() === 'AUTO') return { ...empty6 };
        const [addr = '', gateway6 = '', dns6_1 = '', dns6_2 = ''] = args;
        const slash = addr.indexOf('/');
        return {
            mode6: 'STATIC', ip6: slash >= 0 ? addr.slice(0, slash) : addr, prefix6: slash >= 0 ? addr.slice(slash + 1) : '',
            gateway6, dns6_1, dns6_2,
        };
    };
    const addr4 = (id, fieldLabel, required) => ({
        id, label: fieldLabel, type: 'string', maxLen: 15, visibleIf: v4Static,
        note: required ? undefined : 'Leave blank for none.',
        validate: (v, values) => {
            if (!v4Static(values) || (v === '' && !required)) return '';
            if (v === '') return 'Required for a static address.';
            return quad.test(v) ? '' : 'Enter an address like 192.168.1.50.';
        },
    });
    const prefixOf = values => (/^\d{1,3}$/.test(values.prefix6 || '') ? +values.prefix6 : NaN);
    const anycast = (b, len) => len < 127 && IPV6.hostZero(b, len);
    return {
        cmd, label, group: 'Network', disconnects: true, help,
        fields: [
            { id: 'mode', label: 'IPv4', type: 'enum', options: [{ value: 'DHCP', label: 'DHCP' }, { value: 'STATIC', label: 'Static' }] },
            addr4('ip', 'IPv4 Address', true),
            {
                ...addr4('netmask', 'Netmask', true), note: 'e.g. 255.255.255.0 or 24.',
                validate: (v, values) => {
                    if (!v4Static(values)) return '';
                    if (v === '') return 'Required for a static address.';
                    const m = v.match(/^\/?(\d{1,2})$/);
                    if (m) return +m[1] >= 1 && +m[1] <= 30 ? '' : 'Use a prefix length from 1 to 30.';
                    return quad.test(v) ? '' : 'Enter a netmask like 255.255.255.0 or 24.';
                },
            },
            addr4('gateway', 'IPv4 Gateway', false),
            addr4('dns1', 'IPv4 DNS Server 1', false),
            addr4('dns2', 'IPv4 DNS Server 2', false),
            { id: 'mode6', label: 'IPv6', type: 'enum', options: [{ value: 'AUTO', label: 'Auto (SLAAC)' }, { value: 'STATIC', label: 'Static' }] },
            {
                id: 'ip6', label: 'IPv6 Address', type: 'string', maxLen: 45, visibleIf: v6Static,
                validate: (v, values) => {
                    if (!v6Static(values)) return '';
                    if (v === '') return 'Required for a static address.';
                    const b = parseIPv6(v);
                    if (!b) return 'Enter an address like 2001:db8::50.';
                    if (!IPV6.isGlobalOrULA(b)) return 'Use a global (2000::/3) or unique local (fc00::/7) address.';
                    const len = prefixOf(values);
                    if (len >= 1 && len <= 128 && anycast(b, len)) return 'All host bits are zero: pick another address.';
                    return '';
                },
            },
            {
                id: 'prefix6', label: 'Prefix Length', type: 'string', maxLen: 3, visibleIf: v6Static, note: 'Usually 64.',
                validate: (v, values) => {
                    if (!v6Static(values)) return '';
                    const len = prefixOf(values);
                    return len >= 1 && len <= 128 ? '' : 'Use a prefix length from 1 to 128.';
                },
            },
            {
                id: 'gateway6', label: 'IPv6 Gateway', type: 'string', maxLen: 45, visibleIf: v6Static,
                note: 'Link-local (fe80::...) or on the prefix. Leave blank to use routers on the network.',
                validate: (v, values) => {
                    if (!v6Static(values) || v === '') return '';
                    const g = parseIPv6(v);
                    if (!g) return 'Enter an address like fe80::1.';
                    if (IPV6.isLinkLocal(g)) return '';
                    const ip = parseIPv6(values.ip6), len = prefixOf(values);
                    if (!ip || !(len >= 1 && len <= 128)) return '';  // The address's own error shows.
                    if (!IPV6.isGlobalOrULA(g) || !IPV6.prefixMatch(g, ip, len) || anycast(g, len)) {
                        return 'Must be link-local or a host on the address\'s prefix.';
                    }
                    return g.every((x, i) => x === ip[i]) ? 'Must differ from the IPv6 address.' : '';
                },
            },
            ...['dns6_1', 'dns6_2'].map((id, i) => ({
                id, label: `IPv6 DNS Server ${i + 1}`, type: 'string', maxLen: 45, visibleIf: v6Static, note: 'Leave blank for none.',
                validate: (v, values) => {
                    if (!v6Static(values) || v === '') return '';
                    const b = parseIPv6(v);
                    if (!b) return 'Enter an address like 2001:4860:4860::8888.';
                    const loopback = b.slice(0, 15).every(x => x === 0) && b[15] === 1;
                    return b[0] === 0xFF || loopback || b.every(x => x === 0) ? 'Use a unicast address.' : '';
                },
            })),
        ],
        // AT+<cmd>? answers <cmd>=IPV4,... and <cmd>=IPV6,... (note lines don't match the query's expect).
        parse(lines) {
            let v4 = null, v6 = null;
            for (const line of lines) {
                const m = line.match(new RegExp(`^${cmd}=(IPV[46]),(.*)$`, 'i'));
                if (!m) continue;
                const args = m[2].trim().split(',');
                if (m[1].toUpperCase() === 'IPV4') v4 = from4(args);
                else v6 = from6(args);
            }
            if (!v4 && !v6) return null;
            return { ...(v4 || empty4), ...(v6 || empty6) };
        },
        // AT+SETTINGS?JSON: [<IPv4 mode>,ip,netmask,gateway,dns1,dns2,<IPv6 mode>,addr/prefix,gateway,dns1,dns2].
        parseJson(raw) {
            const a = Array.isArray(raw) ? raw.map(String) : [];
            const v4 = a[0] === 'STATIC' ? from4(a.slice(1, 6)) : { ...empty4 };
            const v6 = a[6] === 'STATIC' ? from6(a.slice(7, 11)) : { ...empty6 };
            return { ...v4, ...v6 };
        },
        build(v, dirtyIds) {
            const changed = ids => !dirtyIds || ids.some(id => dirtyIds.has(id));
            const out = [];
            if (changed(['mode', ...ids4])) {
                if (v.mode !== 'STATIC') out.push(`AT+${cmd}=IPV4,DHCP`);
                else {
                    const args = ids4.map(id => v[id] || '');
                    while (args.length > 2 && args[args.length - 1] === '') args.pop();
                    out.push(`AT+${cmd}=IPV4,${args.join(',')}`);
                }
            }
            if (changed(ids6)) {
                if (v.mode6 !== 'STATIC') out.push(`AT+${cmd}=IPV6,AUTO`);
                else {
                    const args = [`${v.ip6}/${v.prefix6}`, v.gateway6 || '', v.dns6_1 || '', v.dns6_2 || ''];
                    while (args.length > 1 && args[args.length - 1] === '') args.pop();
                    out.push(`AT+${cmd}=IPV6,${args.join(',')}`);
                }
            }
            return out;
        },
    };
}

const SETTINGS_SCHEMA_1090 = [
    // ── Network ──
    {
        cmd: 'HOSTNAME', label: 'Hostname', group: 'Network',
        help: 'mDNS hostname used to reach this page (http://<hostname>.local).',
        fields: [{ id: 'hostname', label: 'Hostname', type: 'string', maxLen: 32 }],
    },
    {
        cmd: 'WIFI_AP', label: 'WiFi Access Point', group: 'Network', disconnects: true,
        help: 'WiFi network hosted by the ADSBee.',
        fields: [
            { id: 'en', label: 'Enabled', type: 'bool' },
            { id: 'ssid', label: 'SSID', type: 'string', maxLen: 31 },
            {
                id: 'pwd', label: 'Password', type: 'password', maxLen: 63, note: '8-63 characters.',
                validate: v => (v.length >= 8 ? '' : 'Minimum 8 characters.'),
            },
            { id: 'channel', label: 'Channel', type: 'int', min: 1, max: 11 },
        ],
    },
    {
        cmd: 'WIFI_STA', label: 'WiFi Station', group: 'Network', disconnects: true,
        help: 'Existing WiFi network the ADSBee joins.',
        fields: [
            { id: 'en', label: 'Enabled', type: 'bool' },
            { id: 'ssid', label: 'SSID', type: 'string', maxLen: 31 },
            {
                id: 'pwd', label: 'Password', type: 'password', writeOnly: true, maxLen: 63,
                placeholder: '(unchanged)', note: 'Leave blank to keep the stored password.',
                validate: v => (v === '' || v.length >= 8 || v.length === 5 || v.length === 13
                    ? '' : 'Use 8-63 characters, or a 5 or 13 character WEP key.'),
            },
        ],
    },
    {
        cmd: 'WIFI_STA_NETWORK', label: 'More WiFi Networks', group: 'Network', disconnects: true,
        help: 'Extra networks for WiFi Station. The ADSBee joins the strongest stored network in range.',
        query: { expect: /^WIFI_STA_NETWORK=[23],/ },
        fields: [2, 3].flatMap(n => [
            { id: `ssid${n}`, label: `Network ${n} SSID`, type: 'string', maxLen: 31, note: 'Leave blank for none.' },
            {
                id: `pwd${n}`, label: `Network ${n} Password`, type: 'password', writeOnly: true, maxLen: 63,
                placeholder: '(unchanged)',
                validate: v => (v === '' || v.length >= 8 || v.length === 5 || v.length === 13
                    ? '' : 'Use 8-63 characters, or a 5 or 13 character WEP key.'),
            },
        ]),
        parse(lines) {
            const values = {};
            for (const l of lines) {
                const m = l.match(/^WIFI_STA_NETWORK=([23]),([^,]*)/);
                if (m) values[`ssid${m[1]}`] = m[2];
            }
            return values.ssid2 === undefined ? null : values;
        },
        build(v, dirty) {
            return [2, 3].filter(n => dirty.has(`ssid${n}`) || dirty.has(`pwd${n}`)).map(n => {
                if (v[`ssid${n}`] === '') return `AT+WIFI_STA_NETWORK=${n}`;
                return `AT+WIFI_STA_NETWORK=${n},${v[`ssid${n}`]}${v[`pwd${n}`] ? ',' + v[`pwd${n}`] : ''}`;
            });
        },
    },
    makeStaticIPEntry('WIFI_STA_IP', 'WiFi Station IP',
        'DHCP or static IPv4, and Auto (link-local and SLAAC) or static IPv6, on whichever network WiFi Station joins. IPv4 is not used with IP Mode IPV6, IPv6 not with IPV4.'),
    {
        cmd: 'ETHERNET', label: 'Ethernet', group: 'Network', disconnects: true,
        fields: [{ id: 'en', label: 'Enabled', type: 'bool' }],
    },
    makeStaticIPEntry('ETHERNET_IP', 'Ethernet IP',
        'DHCP or static IPv4, and Auto (link-local and SLAAC) or static IPv6; link-local stays. IPv4 is not used with IP Mode IPV6, IPv6 not with IPV4.'),
    {
        cmd: 'IP_MODE', label: 'IP Mode', group: 'Network', disconnects: true,
        help: 'IP versions on Ethernet and WiFi Station. DUAL adds IPv6 (link-local plus SLAAC or static) to IPv4; IPV6 turns IPv4 off. The WiFi Access Point is always IPv4.',
        fields: [{ id: 'mode', label: 'Mode', type: 'enum', options: ['IPV4', 'DUAL', 'IPV6'] }],
    },
    // ── Radio ──
    makeRxEnableEntry(),
    {
        cmd: 'BIAS_TEE_ENABLE', label: 'Bias Tees', group: 'Radio',
        help: 'DC power on the antenna ports for active antennas.',
        fields: [
            { id: 'bt_1090', label: '1090 MHz bias tee enabled', type: 'bool' },
            { id: 'bt_subg', label: 'Sub-GHz bias tee enabled', type: 'bool' },
        ],
    },
    {
        cmd: 'SUBG_ENABLE', label: 'Sub-GHz Radio', group: 'Radio',
        fields: [{
            id: 'state', label: 'State', type: 'enum',
            options: [
                { value: '0', label: 'Disabled' },
                { value: '1', label: 'Enabled' },
                { value: 'EXTERNAL', label: 'External' },
            ],
        }],
    },
    {
        cmd: 'SUBG_MODE', label: 'Sub-GHz Mode', group: 'Radio',
        help: 'Protocol the sub-GHz radio receives. ADS-L senders alternate between 868.2 and 868.4 MHz, so one '
            + 'channel hears about half of their messages.',
        fields: [{
            id: 'mode', label: 'Mode', type: 'enum',
            options: [
                { value: 'UAT_RX', label: 'UAT (978 MHz)' },
                { value: 'ADSL_RX_868_2', label: 'ADS-L (868.2 MHz)' },
                { value: 'ADSL_RX_868_4', label: 'ADS-L (868.4 MHz)' },
            ],
        }],
    },
    {
        cmd: 'TL_OFFSET', label: 'Trigger Level Offset', group: 'Radio',
        help: 'Offset above the noise floor for 1090 MHz demodulation, in millivolts.',
        fields: [
            { id: 'offset_mv', label: 'Offset (mV)', type: 'int', min: 0 },
            { id: 'dbm', label: 'Equivalent Power', type: 'display' },
        ],
        parse(lines) {
            const m = lines[0] && lines[0].match(/^TL_OFFSET=(\d+)mV\s*\((-?\d+) dBm\)/);
            return m ? { offset_mv: parseInt(m[1], 10), dbm: `${m[2]} dBm` } : null;
        },
        build(v) { return [`AT+TL_OFFSET=${v.offset_mv}`]; },
    },
    // ── Reporting ──
    {
        cmd: 'PROTOCOL_OUT', label: 'Output Protocols', group: 'Reporting',
        help: 'Reporting protocol emitted on each serial interface. Warning: A GNSS receiver installed on GNSS_UART will receive protocols being reported on GNSS_UART.',
        fields: [
            { id: 'CONSOLE', label: 'Console', type: 'enum', options: SETTINGS_PROTOCOLS },
            { id: 'COMMS_UART', label: 'Comms UART', type: 'enum', options: SETTINGS_PROTOCOLS },
            { id: 'GNSS_UART', label: 'GNSS UART', type: 'enum', options: SETTINGS_PROTOCOLS },
        ],
        parse(lines) {
            const values = {};
            for (const l of lines) {
                const m = l.match(/^PROTOCOL_OUT=(\w+),(\S+)/);
                if (m) values[m[1]] = m[2];
            }
            return values.CONSOLE === undefined ? null : values;
        },
        build(v, dirty) { return [...dirty].map(iface => `AT+PROTOCOL_OUT=${iface},${v[iface]}`); },
    },
    makeMavlinkIdEntry(),
    makeFilterAltitudeEntry(),
    makeFilterDistanceEntry(),
    makeAsterixSacSicEntry(),
    {
        cmd: 'GDL90_TARGET', label: 'GDL90 WiFi Target', group: 'Reporting',
        help: 'Send GDL90 over the ADSBee WiFi access point to one connected EFB, or to all connected devices.',
        fields: [{
            id: 'ip', label: 'EFB IPv4 address', type: 'string', maxLen: 15,
            note: 'Leave blank to send to all connected devices.',
            validate: v => v === '' || /^(25[0-5]|2[0-4]\d|1?\d?\d)(\.(25[0-5]|2[0-4]\d|1?\d?\d)){3}$/.test(v)
                ? '' : 'Enter an address like 192.168.4.2.',
        }],
        parse(lines) {
            const m = lines[0] && lines[0].match(/^GDL90_TARGET=(\S+)$/);
            return m ? this.parseJson([m[1]]) : null;
        },
        parseJson(raw) { return { ip: raw[0] === 'BROADCAST' ? '' : raw[0] }; },
        build(v) { return [`AT+GDL90_TARGET=${v.ip || 'BROADCAST'}`]; },
    },
    {
        cmd: 'GDL90_INTERVAL', label: 'GDL90 WiFi Interval', group: 'Reporting',
        help: 'Interval for WiFi heartbeat, ownship and traffic reports. UAT uplinks and Bluetooth are unchanged.',
        tip: 'Long intervals may cause an EFB to disconnect and make traffic positions less timely.',
        fields: [{
            id: 'seconds', label: 'Interval (seconds)', type: 'float', min: 0.1, max: 3, step: 0.1,
            validate: v => Math.abs(v * 10 - Math.round(v * 10)) < 1e-8 ? '' : 'Use 0.1 second steps.',
        }],
        parse(lines) {
            const m = lines[0] && lines[0].match(/^GDL90_INTERVAL=(\d+)$/);
            return m ? this.parseJson([Number(m[1])]) : null;
        },
        parseJson(raw) { return { seconds: Number(raw[0]) / 1000 }; },
        build(v) { return [`AT+GDL90_INTERVAL=${Math.round(v.seconds * 1000)}`]; },
    },
    {
        cmd: 'NTP_SERVER', label: 'NTP Server', group: 'Reporting',
        help: 'Time server for ASTERIX output when GNSS has no time. Used only while an output uses ASTERIX.',
        fields: [{ id: 'host', label: 'Host', type: 'string', maxLen: 63 }],
    },
    {
        cmd: 'BLE_OUTPUT', label: 'Bluetooth Output', group: 'Reporting',
        help: 'Stream to one Bluetooth LE client. GDL90: the WiFi GDL90 (traffic, ownship, FIS-B), e.g. for AvareX or XCSoar on Android. FLARM_NMEA: FLARM sentences for gliding apps (XCSoar, LK8000, SeeYou Navigator, Enroute); traffic needs Position Source GNSS or ICAO.',
        tip: 'Off by default. Advertised as "ADSBee 1090 XXXX" with the Nordic UART and HM-10 serial services. Without PSRAM it needs the WiFi access point, WiFi station and Remote ID over Bluetooth off.',
        fields: [
            { id: 'mode', label: 'Mode', type: 'enum', options: ['OFF', 'GDL90', 'FLARM_NMEA'] },
            { id: 'status', label: 'Status', type: 'display' },
        ],
    },
    // ── Position ──
    makeRxPositionEntry(),
    {
        cmd: 'GNSS', label: 'GNSS Receiver', group: 'Position',
        fields: [
            { id: 'en', label: 'Enabled', type: 'bool' },
            { id: 'type', label: 'Receiver Type', type: 'enum', options: ['NONE', 'GENERIC', 'UBX_MIA'] },
            { id: 'notify', label: 'Print fix notifications', type: 'bool' },
        ],
    },
    {
        cmd: 'BAROMETER', label: 'Baro sensor', group: 'Barometer',
        help: 'Optional BMP280/BME280 (0x76) or BMP581 (0x46/0x47) pressure and temperature sensor on GPIO 48 (SDA) '
            + 'and GPIO 47 (SCL). '
            + 'Enabling it reserves those pins and prevents W5500 Ethernet from starting; changing the enable state '
            + 'reboots the ESP32 when Ethernet is configured.',
        query: { expect: /^BAROMETER=/ },
        fields: [
            { id: 'enabled', label: 'Sensor enabled', type: 'bool' },
            { id: 'reference_hpa', label: 'Standard-pressure reference (hPa)', type: 'float', min: 800, max: 1100, step: 0.01 },
            { id: 'live', label: 'Live readout', type: 'display' },
        ],
        parse(lines) {
            const m = lines[0] && lines[0].match(/^BAROMETER=(\d+),(\d+(?:\.\d+)?)/);
            return m ? { enabled: m[1] === '1', reference_hpa: parseFloat(m[2]), live: 'Waiting for live sensor data' } : null;
        },
        build(v) { return [`AT+BAROMETER=${v.enabled ? 1 : 0},${v.reference_hpa}`]; },
    },
    // ── Remote ID ──
    {
        cmd: 'REMOTE_ID', label: 'Remote ID Receive', group: 'Remote ID', experimental: true,
        help: 'Receive Broadcast Remote ID (drone ID) messages. Not yet a stable part of the system \u2014 these settings and their behavior may change in future firmware.',
        notice: SETTINGS_RID.notice,
        fields: [
            SETTINGS_RID.enField(),
            SETTINGS_RID.transportsField(),
            { id: 'status', label: 'ESP32 Status', type: 'display' },
            SETTINGS_RID.allowedField(),
        ],
        // REMOTE_ID=<en>,BT4+BT5_LR(TRANSPORTS),BT_SCANNING(ESP32_STATUS),BT4+BT5_LR(ALLOWED_TRANSPORTS);
        // older firmware prints 0xXX for each.
        parse(lines) {
            if (!lines[0]) return null;
            const args = atSplitArgs(lines[0]).map(atStripAnnotation);
            return this.parseJson([args[0], SETTINGS_RID.transportBits(args[1]), args[2], args[3]]);
        },
        parseJson(raw) {
            return {
                en: raw[0] === 1 || raw[0] === '1' || raw[0] === true,
                transports: typeof raw[1] === 'number' ? raw[1] : parseInt(raw[1], 10),
                status: SETTINGS_RID.statusText(raw[2], false),
                allowed: raw[3],
            };
        },
        build(v) { return [`AT+REMOTE_ID=${v.en ? 1 : 0},${SETTINGS_RID.transportNames(v.transports)}`]; },
    },
    {
        cmd: 'REMOTE_ID_TX', label: 'Remote ID Transmit', group: 'Remote ID', experimental: true,
        help: 'Transmit Broadcast Remote ID from this device. Only the Fixed and GNSS receiver position sources are transmitted, since they describe this device; the aircraft-derived sources carry a received aircraft\u2019s position, so an unknown position is broadcast instead. Not yet a stable part of the system \u2014 these settings and their behavior may change in future firmware.',
        notice: SETTINGS_RID.notice,
        fields: [
            SETTINGS_RID.enField(),
            SETTINGS_RID.transportsField(),
            {
                id: 'uas_id', label: 'UAS ID', type: 'string', maxLen: 20,
                placeholder: '(device serial)', note: 'Leave blank to use this device\'s serial number.',
            },
            {
                id: 'id_type', label: 'ID Type', type: 'enum',
                options: [
                    { value: '1', label: 'Serial Number' },
                    { value: '2', label: 'CAA Registration' },
                    { value: '3', label: 'UTM UUID' },
                    { value: '4', label: 'Session ID' },
                ],
            },
            {
                id: 'ua_type', label: 'UA Type', type: 'enum',
                options: [
                    { value: '1', label: 'Aeroplane' },
                    { value: '2', label: 'Helicopter / Multirotor' },
                    { value: '3', label: 'Gyroplane' },
                    { value: '4', label: 'Hybrid Lift' },
                    { value: '5', label: 'Ornithopter' },
                    { value: '6', label: 'Glider' },
                    { value: '7', label: 'Kite' },
                    { value: '8', label: 'Free Balloon' },
                    { value: '9', label: 'Captive Balloon' },
                    { value: '10', label: 'Airship' },
                    { value: '11', label: 'Parachute' },
                    { value: '12', label: 'Rocket' },
                    { value: '13', label: 'Tethered Powered Aircraft' },
                    { value: '14', label: 'Ground Obstacle' },
                    { value: '15', label: 'Other' },
                ],
            },
            { id: 'operator_id', label: 'Operator ID', type: 'string', maxLen: 20, placeholder: '(none)' },
            { id: 'status', label: 'ESP32 Status', type: 'display' },
            SETTINGS_RID.allowedField(),
        ],
        parse(lines) {
            // REMOTE_ID_TX=<en>,<transports>(TRANSPORTS),<uas>(UAS_ID),<n>(ID_TYPE),<n>(UA_TYPE),<op>(OPERATOR_ID),<status>(ESP32_STATUS),<transports>(ALLOWED_TRANSPORTS)
            if (!lines[0]) return null;
            const args = atSplitArgs(lines[0]).map(atStripAnnotation);
            if (args.length < 7) return null;
            const clearSentinel = (s, sentinel) => (s === sentinel ? '' : s);
            return {
                en: args[0] === '1',
                transports: SETTINGS_RID.transportBits(args[1]),
                uas_id: clearSentinel(args[2], '(device serial)'),
                id_type: args[3],
                ua_type: args[4],
                operator_id: clearSentinel(args[5], '(none)'),
                status: SETTINGS_RID.statusText(args[6], true),
                allowed: args[7],
            };
        },
        // [en, transports, uas_id, id_type, ua_type, operator_id, "0xXXXX", allowed]
        parseJson(raw) {
            return {
                en: raw[0] === 1 || raw[0] === '1' || raw[0] === true,
                transports: typeof raw[1] === 'number' ? raw[1] : parseInt(raw[1], 10),
                uas_id: String(raw[2] ?? ''),
                id_type: String(raw[3]),
                ua_type: String(raw[4]),
                operator_id: String(raw[5] ?? ''),
                status: SETTINGS_RID.statusText(raw[6], true),
                allowed: raw[7],
            };
        },
        // '-' clears a blank ID so the device falls back to its default.
        build(v) {
            return [`AT+REMOTE_ID_TX=${v.en ? 1 : 0},${SETTINGS_RID.transportNames(v.transports)},${v.uas_id || '-'},${v.id_type},${v.ua_type},${v.operator_id || '-'}`];
        },
    },
    // ── Serial ──
    {
        cmd: 'BAUD_RATE', label: 'UART Baud Rates', group: 'Serial',
        fields: [
            { id: 'COMMS_UART', label: 'Comms UART (baud)', type: 'int', min: 1200, max: 1000000 },
            { id: 'GNSS_UART', label: 'GNSS UART (baud)', type: 'int', min: 4800, max: 921600 },
        ],
        build(v, dirty) { return [...dirty].map(iface => `AT+BAUD_RATE=${iface},${v[iface]}`); },
    },
    // ── System ──
    {
        cmd: 'LOG_LEVEL', label: 'Console Log Level', group: 'System',
        fields: [{ id: 'level', label: 'Log Level', type: 'enum', options: SETTINGS_LOG_LEVELS }],
    },
    {
        cmd: 'LED_ENABLE', label: 'Status LEDs', group: 'System',
        fields: [{ id: 'en', label: 'Enabled', type: 'bool' }],
    },
    {
        cmd: 'FEED_ENABLE', label: 'Network Feeds', group: 'System',
        help: 'Master switch for all outbound network feeds. Disabling stops every feed without changing which feeds are marked active.',
        fields: [{ id: 'en', label: 'Enabled', type: 'bool' }],
    },
    {
        cmd: 'AUTO_UPDATE', label: 'Automatic Updates', group: 'System',
        help: 'Install firmware recommended by adsbee.aero.',
        tip: 'Off by default. Needs internet over WiFi station or Ethernet. Sends the unique ID, part code, OTA keys and firmware versions to adsbee.aero.',
        fields: [{ id: 'en', label: 'Enabled', type: 'bool' }],
    },
    {
        cmd: 'SWARM', label: 'Swarm Reports', group: 'System',
        help: '\u21E1 Hourly range map and stats to a swarm server.',
        tip: 'Off by default. Needs internet over WiFi station or Ethernet. Sends the unique ID, MAC address, firmware versions, receiver position, range per direction and altitude, and message and aircraft counts. OTA keys go to adsbee.aero only. Range needs a Fixed or GNSS receiver position. With Automatic Updates on, installs the firmware the swarm account stages.',
        fields: [
            { id: 'en', label: 'Enabled', type: 'bool' },
            {
                id: 'server', label: 'Server', type: 'string', maxLen: 63, placeholder: 'https://adsbee.aero',
                validate: v => (/^https?:\/\/\S+$/.test(v) ? '' : 'Start with https:// or http://.'),
            },
            {
                id: 'token', label: 'Token', type: 'password', writeOnly: true, maxLen: 63,
                placeholder: '(unchanged)', note: 'From the swarm account page.',
                validate: v => (/^[A-Za-z0-9._-]*$/.test(v) ? '' : 'Letters, digits, - _ and . only.'),
            },
            { id: 'stored', label: 'Stored Token', type: 'display' },
        ],
        // SWARM=<en>(ENABLED),<server>(SERVER),<masked token>(TOKEN)
        parse(lines) {
            if (!lines[0]) return null;
            const args = atSplitArgs(lines[0]).map(atStripAnnotation);
            return this.parseJson(args);
        },
        parseJson(raw) {
            return {
                en: raw[0] === 1 || raw[0] === '1' || raw[0] === true,
                server: String(raw[1] ?? ''),
                stored: raw[2] ? `\u2713 \u2026${String(raw[2]).slice(-4)}` : '\u2014',
            };
        },
    },
    {
        cmd: 'WATCHDOG', label: 'Watchdog', group: 'System',
        help: 'Reboot automatically if the firmware locks up. 0 disables the watchdog.',
        fields: [{ id: 'timeout', label: 'Timeout (seconds)', type: 'int', min: 0, max: 65535 }],
    },
    {
        cmd: 'ESP32_ENABLE', label: 'ESP32 (Network Processor)', group: 'System', disconnects: true,
        help: 'Disabling the ESP32 takes down WiFi, Ethernet, and this web page.',
        fields: [{ id: 'en', label: 'Enabled', type: 'bool' }],
    },
];

// ─── 1090 transport: dedicated console websocket ─────────────────────────────
// Queries are silent-success (body lines, no OK), so completion is detected with a
// quiet timer, mirroring the 1421 console's AtQueue. Uses its own /console connection
// (like ADSBeeAT) so capture state never collides with the terminal's socket; the
// terminal socket is paused while the Settings tab is active, so the broadcast echo of
// settings traffic never reaches the visible terminal.
class Settings1090Transport {
    constructor(url) {
        this.url = url;
        this.ws = null;
        this.chain = Promise.resolve();
        this.current = null;
        this.lineBuf = '';
    }

    connect() {
        if (this.ws && this.ws.readyState === WebSocket.OPEN) return Promise.resolve();
        return new Promise((resolve, reject) => {
            const ws = new WebSocket(this.url);
            this.ws = ws;
            ws.addEventListener('open', () => resolve());
            ws.addEventListener('message', (event) => {
                if (typeof event.data === 'string') {
                    this._onText(event.data);
                } else if (event.data instanceof Blob) {
                    const reader = new FileReader();
                    reader.onload = () => this._onText(reader.result);
                    reader.readAsText(event.data);
                } else if (event.data instanceof ArrayBuffer) {
                    this._onText(new TextDecoder().decode(event.data));
                }
            });
            ws.addEventListener('close', () => {
                if (this.ws === ws) this.ws = null;
                reject(new Error('Console connection closed.'));
                if (this.current) this.current.finish(new Error('Console connection closed.'));
            });
            ws.addEventListener('error', () => { /* close fires afterwards */ });
        });
    }

    disconnect() {
        if (this.current) this.current.finish(new Error('Settings tab closed.'));
        if (this.ws) {
            this.ws.close(1000, 'Settings tab closed');
            this.ws = null;
        }
        this.lineBuf = '';
    }

    // Same contract as AtQueue.send() on the 1421: serialized, one command in flight.
    sendCommand(cmd, opts = {}) {
        const job = {
            cmd,
            expect: opts.expect || null,
            terminator: opts.terminator || 'ok',
            quietMs: opts.quietMs ?? 350,
            timeoutMs: opts.timeoutMs ?? 5000,
        };
        const p = this.chain.then(() => this._run(job));
        this.chain = p.then(() => { }, () => { });
        return p;
    }

    async _run(job) {
        await this.connect();
        return new Promise((resolve, reject) => {
            const state = { job, lines: [], quietTimer: null, timeoutTimer: null };
            state.finish = (err) => {
                if (this.current !== state) return;
                clearTimeout(state.timeoutTimer);
                clearTimeout(state.quietTimer);
                this.current = null;
                if (err) reject(err); else resolve(state.lines);
            };
            state.armQuiet = () => {
                clearTimeout(state.quietTimer);
                state.quietTimer = setTimeout(() => state.finish(), job.quietMs);
            };
            this.current = state;
            state.timeoutTimer = setTimeout(
                () => state.finish(new Error(`Timeout waiting for response to ${job.cmd}.`)), job.timeoutMs);
            if (job.terminator === 'quiet') state.armQuiet();
            this.ws.send(job.cmd + '\r\n');
        });
    }

    _onText(text) {
        this.lineBuf += text;
        let nl;
        while ((nl = this.lineBuf.search(/[\r\n]/)) >= 0) {
            const line = this.lineBuf.slice(0, nl).trim();
            this.lineBuf = this.lineBuf.slice(nl + 1);
            if (line !== '') this._onLine(line);
        }
    }

    _onLine(line) {
        const state = this.current;
        if (!state) return;
        const job = state.job;
        if (line === 'OK') { state.finish(); return; }
        if (line.startsWith('ERROR')) { state.finish(new Error(line)); return; }
        if (job.expect && job.expect.test(line)) {
            state.lines.push(line);
            if (job.terminator === 'quiet') state.armQuiet();
        }
        // Anything else is broadcast chatter (log lines, other clients) — ignored.
    }
}

// ─── Settings tab glue ───────────────────────────────────────────────────────
const settingsTab = {
    engine: null,
    transport: null,

    enter() {
        if (!this.engine) {
            this.transport = new Settings1090Transport(WS_CONFIG.console_ws_url);
            this.engine = new SettingsEngine({
                schema: SETTINGS_SCHEMA_1090,
                transport: this.transport,
                bulkQuery: { command: 'AT+SETTINGS?JSON', expect: /^SETTINGS=/ },
                formEl: document.getElementById('settings-form'),
                statusEl: document.getElementById('settings-status'),
                saveBtn: document.getElementById('settings-save-btn'),
                refreshBtn: document.getElementById('settings-refresh-btn'),
            });
            this.engine.render();
        }
        this.engine.refresh().catch(e => console.error('Settings refresh error:', e));
    },

    leave() {
        if (this.engine) this.engine.abort();
        if (this.transport) this.transport.disconnect();
    },
};

// Host-side tests (test/settings.test.js) load this file under Node.
if (typeof module !== 'undefined' && module.exports) {
    module.exports = { SettingsEngine, Settings1090Transport, SETTINGS_SCHEMA_1090, SETTINGS_RID, SETTINGS_RID_TRANSPORTS, SETTINGS_RID_STATUS_NAMES, parseIPv6 };
}
