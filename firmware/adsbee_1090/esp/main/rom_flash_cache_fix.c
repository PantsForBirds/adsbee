// Replaces the ESP32-S3 ROM's spi_flash_check_and_flush_cache() while CONFIG_SPI_FLASH_ROM_IMPL is on (t-2540).
//
// After every flash erase/program, esp_flash calls the host driver's flush_cache, memspi_host_flush_cache(), which
// calls spi_flash_check_and_flush_cache() to invalidate cache lines that map the changed flash. With
// CONFIG_SPI_FLASH_ROM_IMPL both come from ROM: the driver table esp_flash_default_host (memspi_host_driver.c, built
// from IDF source) binds memspi_host_flush_cache by name, and esp32s3.rom.ld only PROVIDEs the ROM addresses, so the
// definitions below win. On an ESP32-S3 with PSRAM the ROM copy also invalidates the PSRAM page with
// the same page number: a write to NVS (flash page 0) dropped dirty lines of PSRAM page 0 (vaddr 0x3C1A0000+, the PSRAM
// heap header and VFS tables), and a 1090U rev H (-N4R2) with a blank NVS panicked ~1 s into every boot.
//
// This is the IDF behavior: only pages mapped to FLASH are invalidated. Must stay in IRAM (runs inside flash ops).
//
// Upstream: ESP-IDF fixed this in e400b5d6d6 ("fix(spi_flash): stop the ROM flush from invalidating PSRAM pages"),
// on master only so far (not in v5.4.5, v5.5.7, v6.0.3 or v6.1.1; we build with 5.4.4). With CONFIG_SPIRAM, IDF then
// builds its own memspi_host_flush_cache() and spi_flash_check_and_flush_cache() even with ROM_IMPL on. Once our IDF
// has it, delete this file and its "-u" link line in main/CMakeLists.txt (IDF then defines both). To check:
//   grep -n "CONFIG_SPI_FLASH_ROM_IMPL || CONFIG_SPIRAM" $IDF_PATH/components/spi_flash/memspi_host_driver.c
#include "sdkconfig.h"

#if CONFIG_SPI_FLASH_ROM_IMPL

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_attr.h"
#include "esp_private/esp_cache_private.h"
#include "esp_rom_spiflash.h"
#include "hal/cache_hal.h"
#include "hal/mmu_hal.h"
#include "hal/spi_flash_ll.h"
#include "memspi_host_driver.h"
#include "spi_flash_mmap.h"

IRAM_ATTR bool spi_flash_check_and_flush_cache(size_t start_addr, size_t length) {
    bool ret = false;
    uint32_t page_start_addr = start_addr & ~(SPI_FLASH_MMU_PAGE_SIZE - 1);
    length += (start_addr - page_start_addr);
    length = (length + SPI_FLASH_MMU_PAGE_SIZE - 1) & ~(SPI_FLASH_MMU_PAGE_SIZE - 1);
    for (uint32_t addr = page_start_addr; addr < page_start_addr + length; addr += SPI_FLASH_MMU_PAGE_SIZE) {
        if (addr >= g_rom_flashchip.chip_size) {
            return ret;  // Invalid address.
        }
        // mmu_hal_paddr_to_vaddr() only matches MMU entries whose target is FLASH0, never a PSRAM page.
        const mmu_vaddr_t types[] = {MMU_VADDR_DATA, MMU_VADDR_INSTRUCTION};
        for (int i = 0; i < 2; i++) {
            uint32_t vaddr = 0;
            if (mmu_hal_paddr_to_vaddr(0, addr, MMU_TARGET_FLASH0, types[i], &vaddr) && vaddr != 0) {
                esp_cache_sync_ops_enter_critical_section();
                cache_hal_invalidate_addr(vaddr, SPI_FLASH_MMU_PAGE_SIZE);
                esp_cache_sync_ops_exit_critical_section();
                ret = true;
            }
        }
    }
    return ret;
}

// IDF's memspi_host_flush_cache(): flush only for the main flash (SPI1), with the function above instead of ROM's.
IRAM_ATTR esp_err_t memspi_host_flush_cache(spi_flash_host_inst_t* host, uint32_t addr, uint32_t size) {
    if ((void*)((memspi_host_inst_t*)host)->spi == (void*)spi_flash_ll_get_hw(SPI1_HOST)) {
        spi_flash_check_and_flush_cache(addr, size);
    }
    return ESP_OK;
}

#endif  // CONFIG_SPI_FLASH_ROM_IMPL
