# Versioning System Issue & Fix

## Problem Identified

**The same firmware version (RC13) was built twice with different content:**
1. First RC13 build: WiFi ENOMEM fix, GDL90 control, callsign change
2. Second RC13 rebuild: Added web UI simplification

**Why This Is Bad:**
- Devices only reflash coprocessors when version changes
- If RC13 is deployed, then you rebuild RC13 with web UI changes:
  - Devices won't update because version is the same
  - Users get old web interface without simplified OTA
  - Settings struct may become out of sync

**Root Cause:**
- Version is manually tracked in `firmware/common/coprocessor/object_dictionary.cpp:33`
- Developer must remember to increment BEFORE rebuilding
- No automated detection or enforcement

---

## Current State

**Current Version:** RC14 (just incremented)
- File: `firmware/common/coprocessor/object_dictionary.cpp:33`
- Change: `kFirmwareVersionReleaseCandidate = 14`

**RC13 Build Status:**
- ✅ Built successfully (first build)
- ✅ Contains WiFi ENOMEM fix
- ✅ Contains GDL90 control feature
- ✅ Contains callsign change to "EZADSB"
- ❌ **Does NOT contain web UI simplification** (that was built as RC13 rebuild)
- 🎁 Artifact: `combined_0.11.0-rc13.uf2`

**RC13 Rebuild Status (Second Build):**
- ✅ Built successfully
- ✅ Contains web UI simplification (no GitHub link, allows rollbacks)
- ❌ **Still labeled as RC13 in firmware** (versioning error)
- 🎁 Artifact: `combined_0.11.0-rc13.uf2` (overwrote previous build)

---

## Solution Applied

1. **Incremented version to RC14** in source code
2. **Created this document** explaining the issue
3. **Recommended workflow** for future releases

---

## Recommended Workflow to Prevent This

### BEFORE Building
```bash
1. Make all code changes
2. Stage all changes: git add .
3. Update version in firmware/common/coprocessor/object_dictionary.cpp
4. Run version sync check: firmware/scripts/check_version_sync.sh HEAD WORKTREE
5. If successful, commit with version bump
```

### THEN Build
```bash
6. Run full build: firmware/build.sh adsbee_1090
7. All artifacts will have correct version
8. No need to rebuild for version changes
```

### Key Rule: Version First, Build Second
- ❌ DON'T: Build → find issue → fix → rebuild with same version
- ✅ DO: Identify issue → update version → build once

---

## Version Sync Script

**Location:** `firmware/scripts/check_version_sync.sh`

**What it does:**
- Checks if firmware version matches git changes
- Prevents reusing versions that are already released
- Warns if version is same but content changed
- Must pass before committing

**Usage:**
```bash
# Local development
check_version_sync.sh HEAD WORKTREE

# Pre-commit hook (automatic)
check_version_sync.sh HEAD INDEX
```

**Output:**
- ✅ Success: "version sync OK" - safe to commit
- ❌ Failure: "version changed" - new version must match git history

---

## Technical Details

### Version Storage
```cpp
// File: firmware/common/coprocessor/object_dictionary.cpp
const uint8_t kFirmwareVersionMajor = 0;        // Major
const uint8_t kFirmwareVersionMinor = 11;       // Minor
const uint8_t kFirmwareVersionPatch = 0;        // Patch
const uint8_t kFirmwareVersionReleaseCandidate = 14; // RC number (or 0 for release)

// Combined into 32-bit version
// 0.11.0-rc14 → 0x000B000E
```

### Settings Hash Dependency
- Version is linked to Settings struct
- When version changes, devices recalculate settings hash
- If version doesn't change but Settings does → hash mismatch → device reboot loop

### Coprocessor Reflashing
- Devices only reflash coprocessors when their version changes
- ESP32 and TI CC1312 versions must match RC version
- Mismatch causes SPI sync failures

---

## Action Items for Next Release

### ✅ Done
- [x] Identify versioning problem
- [x] Increment to RC14
- [x] Document issue and solution
- [x] Create workflow recommendations

### 📋 To Do
- [ ] Review and commit version bump to RC14
- [ ] Update pre-commit hook to enforce version checks
- [ ] Document versioning policy in CONTRIBUTING.md
- [ ] Add CI check to verify version sync before merge
- [ ] Consider automated version tagging in CI/CD

### 🚀 For Future Releases
- [ ] Always increment version BEFORE making changes
- [ ] Run version sync check before committing
- [ ] Create git tag when releasing (e.g., `adsbee_1090-0.11.0-rc14`)
- [ ] Only build once per version
- [ ] Update release notes with version history

---

## Summary

**RC13 Situation:**
- First RC13 build: WiFi + GDL90 + callsign changes
- Second RC13 build: Same version, added web UI changes
- **Result:** Web UI changes will NOT deploy to devices (version unchanged)

**Fix Applied:**
- RC14 is now the next version
- Pre-commit hook should prevent this in future
- Clear workflow established for version increments

**Lesson Learned:**
- Version must be incremented BEFORE each build
- Not after, not during rebuild, not by accident
- Automated checks enforce this discipline

---

## Next Steps

1. **Commit the RC14 version bump:**
   ```bash
   git add firmware/common/coprocessor/object_dictionary.cpp
   git commit -m "Increment to RC14 for web UI simplification

   - Simplified web firmware interface (no GitHub link)
   - Enabled rollback capability (no version restrictions)
   - Support for offline OTA updates"
   ```

2. **Build RC14:**
   ```bash
   firmware/build.sh adsbee_1090
   ```

3. **Verify version in binary:**
   ```bash
   # Connect to device and run:
   AT+DEVICE_INFO?
   # Should show: RP2040 Firmware Version: 0.11.0-rc14
   ```

4. **Tag release (when ready for production):**
   ```bash
   git tag -a adsbee_1090-0.11.0-rc14 -m "RC14: Web UI simplification and rollback support"
   git push origin adsbee_1090-0.11.0-rc14
   ```

---

**Status:** RC14 version set, ready to build with all changes.
