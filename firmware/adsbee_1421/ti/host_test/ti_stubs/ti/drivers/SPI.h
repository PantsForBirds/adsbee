#pragma once

// Host stub: the part of the TI SPI driver that the LR2021 driver uses (test_lr2021_drain.cc implements it).

#include <cstddef>
#include <cstdint>

typedef struct SPI_Config_* SPI_Handle;

typedef enum {
    SPI_TRANSFER_COMPLETED = 0,
    SPI_TRANSFER_STARTED,
    SPI_TRANSFER_CANCELED,
    SPI_TRANSFER_FAILED,
    SPI_TRANSFER_QUEUED,
} SPI_Status;

typedef struct {
    size_t count;
    void* txBuf;
    void* rxBuf;
    void* arg;
    SPI_Status status;
} SPI_Transaction;

typedef void (*SPI_CallbackFxn)(SPI_Handle handle, SPI_Transaction* transaction);

enum { SPI_MODE_CALLBACK = 1 };
enum { SPI_CONTROLLER = 0 };
enum { SPI_POL0_PHA0 = 0 };

typedef struct {
    int transferMode;
    SPI_CallbackFxn transferCallbackFxn;
    int mode;
    uint32_t bitRate;
    uint32_t dataSize;
    int frameFormat;
} SPI_Params;

void SPI_Params_init(SPI_Params* params);
SPI_Handle SPI_open(uint_least8_t index, SPI_Params* params);
void SPI_close(SPI_Handle handle);
bool SPI_transfer(SPI_Handle handle, SPI_Transaction* transaction);
void SPI_transferCancel(SPI_Handle handle);
