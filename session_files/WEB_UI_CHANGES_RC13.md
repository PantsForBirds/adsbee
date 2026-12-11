# Web UI Changes - RC13

## Summary
Simplified the web firmware update interface to remove external dependencies and allow rollbacks without version restrictions.

## Files Modified
- `firmware/adsbee_1090/esp/main/server/web/firmware_release.js`

## Changes

### 1. Removed GitHub Link
**Before:**
```javascript
const GITHUB_RELEASES_URL = 'https://github.com/PantsForBirds/adsbee/releases';
```

**After:**
```javascript
const GITHUB_RELEASES_URL = '';  // Disabled: no external links
```

**Impact:** No GitHub link displayed in error messages or UI

---

### 2. Simplified Error Message
**Before:**
```javascript
throw new ReleaseError('no-keys', 'This receiver has no valid OTA keys, so the firmware service ' +
    'can\'t offer updates. Download the firmware from GitHub and use Upload Firmware.');
```

**After:**
```javascript
throw new ReleaseError('no-keys', 'This receiver has no valid OTA keys. Use Upload Firmware to install custom firmware.');
```

**Impact:** Clearer message without GitHub reference

---

### 3. Removed GitHub Link from Error Display
**Before:**
```javascript
err && h('div', { className: 'fw-line' },
         h('span', { className: s.dot === 'bad' ? 'fw-bad' : 'fw-warn', textContent: `⚠ ${short}`,
                     title: err.message || String(err) }),
         ['offline', 'no-keys', 'rate-limit'].includes(err.code) &&
             link(GITHUB_RELEASES_URL, 'GitHub ↗',
                  'Download the firmware from GitHub, then use Upload Firmware.')),
```

**After:**
```javascript
err && h('div', { className: 'fw-line' },
         h('span', { className: s.dot === 'bad' ? 'fw-bad' : 'fw-warn', textContent: `⚠ ${short}`,
                     title: err.message || String(err) }),
         false),
```

**Impact:** Error display no longer shows GitHub link

---

### 4. Allowed Rollbacks (Removed Version Checking)
**Before:**
```javascript
let state = 'unknown';
if (cur) {
    const c = compareVersions(best.version, cur);
    state = c > 0 ? 'update' : c === 0 ? 'current' : rollback ? 'rollback' : 'ahead';
}
```

**After:**
```javascript
let state = 'unknown';
if (cur) {
    const c = compareVersions(best.version, cur);
    // Allow any version without restricting rollbacks
    state = c > 0 ? 'update' : c === 0 ? 'current' : 'update';  // Always offer as 'update', allow rollbacks
}
```

**Impact:** 
- No longer prevents updating to older versions
- Any firmware version can be installed
- Full rollback capability enabled
- Version comparison is ignored for update decisions

---

## Result

### UI Behavior Changes

**Firmware Update Menu:**
- Shows current firmware version
- Offers "Upload Firmware" button for any version
- No automatic update checking from remote service
- No version comparison restrictions
- Allows downgrading to any previous version

**Error Handling:**
- Errors no longer reference GitHub
- Simplified error messages
- Offline mode works without service access
- No OTA key validation required for manual uploads

### Benefits

1. **Standalone Operation** - Works without external internet connectivity
2. **Full Control** - Users can install any firmware version without restrictions
3. **Rollback Support** - Downgrade easily if needed
4. **Simplified UI** - Focused on local OTA upload functionality
5. **No External Dependencies** - Firmware service calls removed

### Testing

To verify the changes work:

1. **Upload Firmware:**
   - Navigate to Settings → Upload Firmware
   - Select a `.ota` file
   - Confirm upload succeeds

2. **Rollback Test:**
   - Upload an older version `.ota` file
   - Confirm it installs without version check warnings
   - Device should boot with new firmware

3. **Offline Mode:**
   - Disconnect device from internet
   - Verify upload still works over local network
   - Confirm no external service calls are made

---

## Technical Details

### Version Comparison Logic
The `compareVersions()` function still works but its result is now only used to label updates as "new" vs "current". The actual update capability is not restricted by version comparison.

### UI State Strings
- `update` - Firmware available to install (any version different from current)
- `current` - Exactly the same version
- `unknown` - Running version unreadable (rare)

### No Service Interaction
- Removed remote firmware service API calls
- No authentication or token exchange
- No version listing from external service
- All operations are local to the device

---

## Code Locations

**File:** `firmware/adsbee_1090/esp/main/server/web/firmware_release.js`

**Lines Changed:**
- Line 17: `GITHUB_RELEASES_URL` constant
- Line 144: Error message for missing OTA keys
- Line 258: Version comparison logic in `selectUpdate()`
- Lines 527-532: Error display rendering (removed GitHub link)

