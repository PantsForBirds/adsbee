#pragma once

// The part of the TI SPI driver that lr2021/ uses, for host tests. The test provides SPI_transfer().

#include <cstddef>
#include <cstdint>

enum SPI_Status { SPI_TRANSFER_COMPLETED = 0, SPI_TRANSFER_QUEUED };
enum SPI_TransferMode { SPI_MODE_CALLBACK };
enum SPI_Mode { SPI_CONTROLLER };
enum SPI_FrameFormat { SPI_POL0_PHA0 };

struct SPI_Transaction {
    size_t count;
    void* txBuf;
    void* rxBuf;
    void* arg;
    SPI_Status status;
};
typedef struct SPI_Config* SPI_Handle;
struct SPI_Params {
    SPI_TransferMode transferMode;
    void (*transferCallbackFxn)(SPI_Handle, SPI_Transaction*);
    SPI_Mode mode;
    uint32_t bitRate;
    uint32_t dataSize;
    SPI_FrameFormat frameFormat;
};

inline void SPI_Params_init(SPI_Params* params) { *params = {}; }
SPI_Handle SPI_open(uint_least8_t index, SPI_Params* params);
inline void SPI_close(SPI_Handle) {}
bool SPI_transfer(SPI_Handle handle, SPI_Transaction* transaction);
inline void SPI_transferCancel(SPI_Handle) {}
