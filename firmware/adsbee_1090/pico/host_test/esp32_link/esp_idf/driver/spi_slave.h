#pragma once

#include <cstddef>
#include <cstdint>

#include "freertos/FreeRTOS.h"

typedef int esp_err_t;
#define ESP_OK          0
#define ESP_ERR_TIMEOUT 0x107

enum spi_host_device_t { SPI2_HOST = 1 };
enum { SPI_DMA_CH_AUTO = 3, ESP_INTR_CPU_AFFINITY_AUTO = 0 };

struct spi_slave_transaction_t {
    uint32_t flags;
    size_t length;     // [bits]
    size_t trans_len;  // [bits]
    const void* tx_buffer;
    void* rx_buffer;
    void* user;
};
struct spi_bus_config_t {
    int mosi_io_num, miso_io_num, sclk_io_num, data2_io_num, data3_io_num, data4_io_num, data5_io_num, data6_io_num,
        data7_io_num;
    bool data_io_default_level;
    int max_transfer_sz;
    uint32_t flags;
    int isr_cpu_id, intr_flags;
};
struct spi_slave_interface_config_t {
    int spics_io_num;
    uint32_t flags;
    int queue_size;
    uint8_t mode;
    void (*post_setup_cb)(spi_slave_transaction_t*);
    void (*post_trans_cb)(spi_slave_transaction_t*);
};

// The model of the driver is in test_esp32_link.cc.
esp_err_t spi_slave_initialize(spi_host_device_t, const spi_bus_config_t*, const spi_slave_interface_config_t*, int);
esp_err_t spi_slave_queue_trans(spi_host_device_t, spi_slave_transaction_t*, TickType_t);
esp_err_t spi_slave_get_trans_result(spi_host_device_t, spi_slave_transaction_t**, TickType_t);
