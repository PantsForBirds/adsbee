# RC Versioning Problem - Root Cause Analysis & Action Plan

## Current Situation

### GitHub Release Status
- **Latest Released Version:** RC11 (released 2026-12-10)
- **RC12, RC13, RC14:** Only exist locally (never pushed to GitHub)

### Local Build Artifacts
- ✅ `combined_0.11.0-rc13.uf2` exists in repo root (5.28 MB)
- ✅ `combined_0.11.0-rc12.uf2` exists in repo root
- ⚠️ **Both built from DIFFERENT code states**

### Root Cause of Duplication

The problem happened like this:

```
1. Version was RC11 (committed)
2. Made changes (WiFi ENOMEM fix, GDL90 control, callsign)
3. Incremented to RC12 and built → combined_0.11.0-rc12.uf2 ✅
4. Forgot to commit/push
5. Made more changes (web UI simplification)
6. Someone (probably the build script) reverted version to RC13
7. Built again with same version → combined_0.11.0-rc13.uf2 ✅
8. This overwrote previous RC13, but code is different!
9. We just incremented to RC14
```

**The dangerous pattern:**
- Each build changes the binary but version stays the same
- Devices won't reflash if version doesn't change
- Two different RC13 binaries floating around with same filename

---

## What Should Have Happened

```
Commit 1: WiFi ENOMEM fix, GDL90 control, callsign change
  → Increment to RC12 in source
  → Build → combined_0.11.0-rc12.uf2
  → Commit version change
  → Push to GitHub

Commit 2: Web UI simplification
  → Increment to RC13 in source
  → Build → combined_0.11.0-rc13.uf2
  → Commit version change
  → Push to GitHub
```

**But we did:**
```
Commit 1-N: Many changes without version increments
Build 1: Got RC12
Build 2: Got RC13 (overwriting previous state)
Never committed or pushed either one
```

---

## Current Code State

**Working Tree (Uncommitted):**
- RC14 set in `object_dictionary.cpp`
- 25+ modified files
- 2 untracked UF2 files (RC12 and RC13)

**What Changed Since RC11:**
1. ✅ ENOMEM logging suppression (`comms_wifi.cpp`)
2. ✅ GDL90_INTERVAL=0 support (`comms_at.cc`)
3. ✅ Callsign changed to "EZADSB" (`gdl90_utils.cpp`)
4. ✅ Web UI simplified (`firmware_release.js`)
5. ✅ Other build infrastructure changes

---

## Two Options Forward

### Option A: Release What We Have (Recommended)
Push RC14 with ALL accumulated changes in one release:

**Steps:**
1. Commit all current changes with message:
   ```
   "0.11.0-rc14: WiFi fix, GDL90 control, EZADSB callsign, simplified web UI"
   ```
2. Build complete system: `firmware/build.sh adsbee_1090`
3. Create GitHub release: `adsbee_1090-0.11.0-rc14`
4. Upload combined UF2 and changelog
5. Devices will auto-update when they see new RC14

**Pros:**
- Single coherent release with all fixes
- Clear upgrade path from RC11 → RC14
- No confusion about intermediate versions
- Faster to deploy

**Cons:**
- Skips RC12 and RC13 (but they were never published anyway)
- Larger jump in version number

### Option B: Create Separate Releases (Not Recommended)
Release RC12 and RC13 separately:

**Steps:**
1. Revert code to state of RC12 build
2. Commit as: "0.11.0-rc12: WiFi ENOMEM fix, GDL90 control, EZADSB callsign"
3. Create release tag and push
4. Advance to RC13 again
5. Add web UI changes
6. Build and release RC13
7. Continue with RC14 for future work

**Pros:**
- Maintains sequential version history
- Each release has specific documented changes
- Traceable to specific features

**Cons:**
- More work (3 releases instead of 1)
- RC12 and RC13 would be interim; devices skip to RC14 anyway if available
- Complicates rollback testing (multiple versions to maintain)

---

## Decision Required

**Which path should we take?**

**A) Release everything as RC14 immediately** ← RECOMMENDED
   - Single, clean release
   - All fixes in one package
   - Ready to deploy now

**B) Release RC12 and RC13 separately, then RC14**
   - More granular version history
   - Better for tracking what changed when
   - More work and testing

---

## Files Involved

**Modified Files (25+):**
- `firmware/common/coprocessor/object_dictionary.cpp` - Version changed RC13→RC14
- `firmware/adsbee_1090/esp/main/comms/comms_wifi.cpp` - ENOMEM logging fix
- `firmware/adsbee_1090/pico/application/comms/at/comms_at.cc` - GDL90_INTERVAL=0
- `firmware/common/comms/gdl90/gdl90_utils.cpp` - Callsign change
- `firmware/adsbee_1090/esp/main/server/web/firmware_release.js` - Web UI simplification
- And 20+ others (build config, docs, tests)

**UF2 Artifacts:**
- `combined_0.11.0-rc13.uf2` - Has web UI changes
- `combined_0.11.0-rc12.uf2` - Doesn't have web UI changes
- **New RC14 build needed** after decision

---

## Next Steps

1. **Choose Option A or B** (recommend A)
2. **If Option A:**
   - Commit all changes: `git add . && git commit -m "0.11.0-rc14: WiFi, GDL90, UI improvements"`
   - Build: `firmware/build.sh adsbee_1090`
   - Release on GitHub
3. **If Option B:**
   - Much more involved, needs cherry-picks and multiple commits
   - Better to discuss scope and plan each release

---

## Versioning Prevention

**To prevent this in future:**
1. Use pre-commit hook to check version matches commits
2. Build ONLY once per version increment
3. Push all changes before building
4. Document release workflow clearly

**Script already exists:**
- `firmware/scripts/check_version_sync.sh` - validates version matches file changes

---

**Recommendation: Go with Option A (Release RC14 now)**
- All fixes bundled together
- Clean transition from RC11 (GitHub) → RC14 (new release)
- Simpler testing and deployment
- Ready to deploy immediately
