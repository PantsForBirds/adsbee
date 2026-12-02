// ESP32-S3 with PSRAM and CONFIG_SPI_FLASH_ROM_IMPL: after a flash write or erase, invalidate the cache only where the
// written flash pages are really mapped (t-0532, t-0542).
//
// The chip ROM's memspi_host_flush_cache -> spi_flash_check_and_flush_cache -> spi_flash_phys2cache looks the written
// flash page up in the MMU table comparing only the low 14 bits of each entry: the PSRAM bit (15) and the invalid bit
// (14) are ignored, so PSRAM page N matches flash page N. NVS (0x9000) and phy_init (0xF000) are in flash page 0, so
// on a board with PSRAM every NVS write or erase invalidated the first 64 KB of PSRAM in the data cache without writing
// it back: dirty PSRAM data was lost and stale values came back (0xaaaaaaaa is the boot PSRAM memtest's pattern).
// Boards without PSRAM only matched an invalid entry, which caches nothing.
//
// Same lookup with the full entry compared: on the S3 a valid flash entry is exactly the page number (SOC_MMU_VALID and
// SOC_MMU_ACCESS_FLASH are 0), and entry i maps 64 KB at DBUS 0x3C000000 and IBUS 0x42000000 + i * 64 KB. Both are
// invalidated with the ROM's Cache_Invalidate_Addr, which is what ESP-IDF's cache_hal_invalidate_addr calls on the S3.
// Runs inside the flash operation (caches suspended, other core stalled), so it is IRAM and calls only ROM code.
// Linked with -Wl,--wrap=memspi_host_flush_cache (CMakeLists.txt): ESP-IDF's SPI1 host driver table names it.
#include <cstdint>

#include "esp_attr.h"
#include "esp_err.h"
#include "sdkconfig.h"

#if CONFIG_SPI_FLASH_ROM_IMPL && CONFIG_IDF_TARGET_ESP32S3
#include "esp32s3/rom/cache.h"
#include "hal/spi_flash_ll.h"
#include "memspi_host_driver.h"
#include "soc/ext_mem_defs.h"
#include "soc/soc.h"

extern "C" esp_err_t IRAM_ATTR __wrap_memspi_host_flush_cache(spi_flash_host_inst_t* host, uint32_t addr, uint32_t size) {
    // Like the ROM: only the main flash (SPI1) is behind the cache.
    if (size == 0 || (void*)((memspi_host_inst_t*)host)->spi != (void*)spi_flash_ll_get_hw(SPI1_HOST)) return ESP_OK;
    const volatile uint32_t* mmu = reinterpret_cast<const volatile uint32_t*>(DR_REG_MMU_TABLE);
    for (uint32_t page = addr >> 16; page <= (addr + size - 1) >> 16; page++) {
        for (uint32_t i = 0; i < SOC_MMU_ENTRY_NUM; i++) {
            if (mmu[i] == page) {
                Cache_Invalidate_Addr(SOC_MMU_DBUS_VADDR_BASE | (i << 16), 0x10000);
                Cache_Invalidate_Addr(SOC_MMU_IBUS_VADDR_BASE | (i << 16), 0x10000);
            }
        }
    }
    return ESP_OK;
}
#endif
