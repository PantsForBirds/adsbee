// ESP32-S3 + PSRAM + CONFIG_SPI_FLASH_ROM_IMPL (t-0532): after a flash write/erase, invalidate only the
// cache pages that map the written flash range, as ESP-IDF's own driver does (spi_flash/flash_mmap.c
// spi_flash_check_and_flush_cache), instead of the ROM's memspi_host_flush_cache. Linked with
// -Wl,--wrap=memspi_host_flush_cache: IDF's host driver table (memspi_host_driver.h) refers to it by symbol.
//
// Why (worker-1, S3 ROM disassembly; t-0532 bisect on board 1): the ROM's spi_flash_check_and_flush_cache looks up the
// cache address of the written flash page by comparing only the MMU entry's page number, ignoring its PSRAM and invalid
// bits. The NVS partition is in flash page 0, which also matches PSRAM page 0 when PSRAM is mapped, so every NVS
// write/erase invalidated the first 64 KB of PSRAM in the data cache WITHOUT writing it back: dirty PSRAM data was lost
// (heap headers, FreeRTOS queues, stdio), and stale values came back (0xaaaaaaaa is the PSRAM memtest's last pattern).
// Every ADSBee Winglet has PSRAM; the shipped ADSBee 1090U (no PSRAM) only matched an invalid entry, harmlessly. ESP-IDF's
// own driver (CONFIG_SPI_FLASH_ROM_IMPL=n) does it right but costs ~8.4 KB of internal RAM; this hook costs ~150 B.
#include <cstdint>

#include "esp_attr.h"
#include "esp_err.h"
#include "esp_mmu_map.h"
#include "esp_private/esp_cache_private.h"
#include "hal/cache_hal.h"
#include "hal/mmu_hal.h"
#include "hal/mmu_types.h"
#include "hal/spi_flash_ll.h"
#include "memspi_host_driver.h"
#include "sdkconfig.h"

#if CONFIG_SPI_FLASH_ROM_IMPL && CONFIG_IDF_TARGET_ESP32S3
extern "C" {
esp_err_t IRAM_ATTR __wrap_memspi_host_flush_cache(spi_flash_host_inst_t* host, uint32_t addr, uint32_t size) {
    if ((void*)((memspi_host_inst_t*)host)->spi != (void*)spi_flash_ll_get_hw(SPI1_HOST)) return ESP_OK;
    const uint32_t page = CONFIG_MMU_PAGE_SIZE;
    const uint32_t start = addr & ~(page - 1);
    const uint32_t end = (addr + size + page - 1) & ~(page - 1);
    for (uint32_t a = start; a < end; a += page) {
        mmu_mem_caps_t caps = (mmu_mem_caps_t)0;
        if (esp_mmu_paddr_find_caps(a, &caps) != ESP_OK) continue;  // not mapped: nothing cached
        uint32_t vaddr = 0;
        mmu_hal_paddr_to_vaddr(0, a, MMU_TARGET_FLASH0,
                               (caps & MMU_MEM_CAP_EXEC) ? MMU_VADDR_INSTRUCTION : MMU_VADDR_DATA, &vaddr);
        if (vaddr) {
            esp_cache_sync_ops_enter_critical_section();
            cache_hal_invalidate_addr(vaddr, page);
            esp_cache_sync_ops_exit_critical_section();
        }
    }
    return ESP_OK;
}
}
#endif
