#pragma once

#include <cstddef>
#include <cstdint>

struct spi_inst_t {
    uint32_t cr0, cpsr;
};

enum spi_cpol_t { SPI_CPOL_0, SPI_CPOL_1 };
enum spi_cpha_t { SPI_CPHA_0, SPI_CPHA_1 };
enum spi_order_t { SPI_LSB_FIRST, SPI_MSB_FIRST };

#define SPI_SSPCR0_SCR_BITS 0xFF00u
#define SPI_SSPCR0_SCR_LSB  8

inline spi_inst_t* spi_get_hw(spi_inst_t* spi) { return spi; }
inline const spi_inst_t* spi_get_const_hw(spi_inst_t* spi) { return spi; }
inline void hw_write_masked(uint32_t* reg, uint32_t value, uint32_t mask) { *reg = (*reg & ~mask) | (value & mask); }
inline unsigned int spi_init(spi_inst_t*, unsigned int baudrate) { return baudrate; }
inline unsigned int spi_set_baudrate(spi_inst_t*, unsigned int baudrate) { return baudrate; }
inline void spi_set_format(spi_inst_t*, unsigned int, spi_cpol_t, spi_cpha_t, spi_order_t) {}

int spi_write_blocking(spi_inst_t* spi, const uint8_t* src, size_t len);
int spi_read_blocking(spi_inst_t* spi, uint8_t repeated_tx_data, uint8_t* dst, size_t len);
inline int spi_write_read_blocking(spi_inst_t*, const uint8_t*, uint8_t*, size_t) { return -1; }  // Not used.
