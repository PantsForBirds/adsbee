# Getting Started in WSL2
## Installation
1. Install idfx following [these instructions](https://github.com/abobija/idfx).
2. Install ESP-IDF in WSL2 following [this script](https://gist.github.com/abobija/2f11d1b2c7cb079bec4df6e2348d969f).

## Helpful commands
* `idf.py set-target esp32s3`
* `idf.py menuconfig`
* `idf.py build`
* `idfx flash COM2`
* `idfx monitor COM2`

## Killing a rogue OpenOCD app (in case debugger won't let you bind to a port because it's already in use)

### Kill with PID:
`lsof -n -i | grep ":6666"` (or whatever the port is).
`kill <pid>` with pid set to the process number for OpenOCD.

### Kill with Process Name:
`pkill openocd`

## One image for both ESP32-S3 modules (PSRAM / no PSRAM)
The ESP32 firmware in `combined.uf2` runs on both modules used on ADSBee 1090 hardware:

| Module | Flash | PSRAM | Hardware |
|--------|-------|-------|----------|
| ESP32-S3-MINI-1U-N8   | 8 MB | none | ADSBee 1090U through rev G, Winglet rev A, other 1090 boards |
| ESP32-S3-MINI-1U-N4R2 | 4 MB | 2 MB quad | ADSBee 1090U rev H and later, Winglet rev B and later |

* **Flash:** built for 4 MB with `partitions_remote_id.csv`. The nvs / phy_init / factory offsets (0x9000 / 0xF000 /
  0x10000) never change, so settings survive updates.
* **PSRAM:** enabled with `CONFIG_SPIRAM_IGNORE_NOTFOUND`, so modules without PSRAM boot normally. Only use options
  that fall back to internal RAM. Never enable `BT_NIMBLE_MEM_ALLOC_MODE_EXTERNAL` or
  `SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY` / `..._NOINIT_...`: they crash without PSRAM.
* **What lives in PSRAM** (when the module has it; the same code uses internal RAM without it):
  * `malloc()` / `new` of more than `CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL` (1 KB): the NimBLE host's pools (`DEFAULT`
    alloc mode = malloc), web server and Remote ID buffers. Smaller blocks stay internal for speed.
  * WiFi and lwIP buffers (`CONFIG_SPIRAM_TRY_ALLOCATE_WIFI_LWIP`), mbedTLS (`CONFIG_MBEDTLS_CUSTOM_MEM_ALLOC`,
    `main/psram_alloc.cpp`).
  * Big app buffers through `main/psram_alloc.hh`: the aircraft dictionary (41 KB) and the raw packet queues of
    `ADSBeeServer` and `CommsManager` (`AllocStatic()`), the IP WAN composite array queue, the WiFi AP message queue
    and the network console stream buffer (`QueueCreate()`, `StreamBufferCreate()`). Without PSRAM the
    `AllocStatic()` buffers take slices of a static arena (`main/psram_alloc.cpp`, same bytes as plain static
    arrays); with PSRAM the arena (61 KB) is added to the internal heap at boot. Add a new `AllocStatic()` user to
    the arena's size list, or the boot log warns.
  * Never in PSRAM (it is reached through the cache, which is off during flash writes): DMA buffers, anything an
    IRAM interrupt touches (SPI handshake, MLAT sync capture), FreeRTOS objects used from interrupts, and the stacks
    of tasks that write flash (NVS: WiFi config, Bluetooth bonds). Task stacks stay internal.
  * The Bluetooth controller (~31 KB) and the WiFi DMA buffers are internal on every module, and ESP-IDF keeps
    `CONFIG_SPIRAM_MALLOC_RESERVE_INTERNAL` (48 KB) for DMA / internal-only allocations when PSRAM is present.
* **ROM flash driver with a fixed cache flush** (`CONFIG_SPI_FLASH_ROM_IMPL` on, `main/rom_flash_cache_fix.c`). The
  ESP32-S3 ROM's `memspi_host_flush_cache()` / `spi_flash_check_and_flush_cache()` also invalidate the PSRAM page with
  the written flash page's number: a write to NVS (flash page 0) dropped dirty lines of PSRAM page 0 (the PSRAM heap
  header, VFS tables), and an -N4R2 module whose NVS still needed writing at boot (a new board: NVS format, first RF
  calibration) panicked ~1 s into every boot. `rom_flash_cache_fix.c` links IDF's versions in their place (+0.3 KB
  IRAM). Turning the ROM driver off fixes it too but costs ~8 KB of internal RAM, which blocks Remote ID with WiFi on
  rev H (BLE needs 70 KB free) and cuts a rev G's heap from 67 to 59 KB.
* **Remote ID:** with PSRAM it runs alongside WiFi and Ethernet. Without PSRAM it can't run while WiFi is on, and
  only its Bluetooth transports run while Ethernet is on (Bluetooth plus the WiFi beacon receiver leave too little RAM
  for the web server).
  `AT+REMOTE_ID` / `AT+REMOTE_ID_TX` reject other transports, and saved ones pause at boot. `AT+DEVICE_INFO?` shows
  `ESP32 PSRAM: ...` and the ESP32 heap. On a board built with the -N4R2 (`ESP32ModuleHasPSRAM()` in
  `pico/application/peripherals/esp32/esp32_module.hh`, from the part code) a missing PSRAM prints
  `ESP32 PSRAM: NONE (EXPECTED ON THIS BOARD)`, and the RP2040 logs an error at boot.
* **Remote ID AT:** transports are names joined with `+` (`BT4`, `BT5_LR`, `WIFI_BEACON`), or `ALL` / `NONE`, e.g.
  `AT+REMOTE_ID=1,BT4+BT5_LR` (numbers are refused). Queries print names and the ESP32 status as words
  (`RemoteIDGuard::kStatusNames`), e.g.
  `REMOTE_ID=1,BT4+BT5_LR(TRANSPORTS),BT_SCANNING+BT5_LR_SCANNING(ESP32_STATUS),BT4+BT5_LR(ALLOWED_TRANSPORTS)`.
  `AT+SETTINGS?JSON` keeps the numbers.
* **Heap reserve:** Remote ID pauses while ESP32 free heap is below `RemoteIDGuard::kReserveFreeBytes`
  (`firmware/common/coprocessor/remote_id_guard.hh`) and retries after a growing hold-off.
* **Bluetooth RAM:** NimBLE is an observer + broadcaster with trimmed pools (8 HCI event buffers, 1 ACL buffer, 3
  MSYS_2 blocks, no periodic advertising/sync, 3 controller activities (enough for receive and both transmit sets), 3.5 KB host
  stack). Bluetooth costs about
  31 KB in the controller and 13 KB in the host while running and frees it all when stopped. Measure before raising
  any of these.
* **Bluetooth controller in flash:** `CONFIG_BT_CTRL_RUN_IN_FLASH_ONLY` links the controller from flash instead of
  IRAM. That pays for advertising (`CONFIG_BT_CTRL_BLE_ADV`, needed for Remote ID transmit, ~4.5 KB in IRAM) and
  still leaves ~8.5 KB more heap on every unit, at ~120 KB of flash. Bluetooth pauses while the flash cache is off
  (flash writes), which Remote ID tolerates.
* **Web server RAM:** each viewer pins the data queued on its sockets until the browser acknowledges it. lwIP's send
  buffer is 4 KB per socket with quarter-MSS oversize, Live Map frames are 1 KB, a Live Map report starts between
  two metrics messages so both bursts don't queue at once, and 3 HTTP sessions serve a page load in turn. Measure
  the heap with 3 viewers before raising any of these.
* **Code:** gate RAM-hungry features on `HardwareCapabilities` (`main/hardware_capabilities.*`). Heap guards measure
  internal RAM only. Put new large buffers that only tasks use in PSRAM with `PSRAMAlloc` (`main/psram_alloc.hh`).
* `sdkconfig.debug` layers on top (coredump partition at 0x3C0000).
