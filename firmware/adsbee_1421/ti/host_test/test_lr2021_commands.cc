// The commands that LR2021::SetOokADSB() sends, on a fake SPI bus.
#include <cstring>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "lr2021.hh"
#include "mlat/mlat_clear_dma.hh"

using Frame = std::vector<uint8_t>;

static std::vector<Frame> frames;  // What the LR2021 got, one entry per chip select.

SPI_Handle SPI_open(uint_least8_t, SPI_Params* params) { return reinterpret_cast<SPI_Handle>(params); }

// Every answer is "command OK", then zeros.
bool SPI_transfer(SPI_Handle handle, SPI_Transaction* transaction) {
    const uint8_t* tx = static_cast<const uint8_t*>(transaction->txBuf);
    frames.push_back(tx != nullptr ? Frame(tx, tx + transaction->count) : Frame(transaction->count, 0));
    uint8_t* rx = static_cast<uint8_t*>(transaction->rxBuf);
    if (rx != nullptr) {
        memset(rx, 0, transaction->count);
        rx[0] = static_cast<uint8_t>(LR2021::CommandStatus::kOk) << 1;
    }
    transaction->status = SPI_TRANSFER_COMPLETED;
    reinterpret_cast<SPI_Params*>(handle)->transferCallbackFxn(handle, transaction);
    return true;
}

// Receive path parts that the setup calls but these tests don't use (lr2021_async.cpp, lr2021_irq_drain.cpp).
void LR2021::SPICallback(SPI_Handle, SPI_Transaction* transaction) {
    LR2021* self = static_cast<LR2021*>(transaction->arg);
    self->sync_status_ = transaction->status;
    self->sync_done_ = true;
}
LR2021::DrainResult LR2021::ServiceRxDrain() { return DrainResult::kIdle; }
void LR2021::CancelAsync() {}
void LR2021::EndChainRssiWait() {}
void LR2021::RetrySkippedEdge() {}
bool mlat_clear_dma::Disarm() { return true; }
uint32_t LR2021::UnseenPacketTicks() { return 0; }
void LR2021::AwaitPacketEnd() {}

static std::vector<Frame> SetupFrames(SettingsManager::R1090PreambleMode mode, uint8_t gain = 0) {
    LR2021 lr2021({});
    EXPECT_TRUE(lr2021.Init());
    frames.clear();
    EXPECT_TRUE(lr2021.SetOokADSB(mode, gain));
    // The answer has no known version, so the signal level patch stays out: its GetVersion takes the first two frames.
    EXPECT_EQ(frames[0], (Frame{0x01, 0x01}));
    return std::vector<Frame>(frames.begin() + 2, frames.end());
}

// Every setting changes bit 31 and the lower half of 0xF30E20 and nothing else.
static Frame ClockRecovery(uint8_t on, uint8_t gains_high, uint8_t gains_low) {
    return {0x01, 0x05, 0xF3, 0x0E, 0x20, 0x80, 0x00, 0xFF, 0xFF, on, 0x00, gains_high, gains_low};
}
static const Frame kClockRecoveryOff = ClockRecovery(0x00, 0x44, 0x15);
static const Frame kClockRecoveryGentle = ClockRecovery(0x80, 0x4C, 0x95);
static const Frame kClockRecoveryChipDefault = ClockRecovery(0x80, 0x44, 0x15);

TEST(LR2021Commands, ClockRecovery) {
    using LR2021OokAdsb::OokClockRecovery;
    LR2021 lr2021({});
    ASSERT_TRUE(lr2021.Init());
    for (auto [setting, frame] : {std::pair(OokClockRecovery::kOff, kClockRecoveryOff),
                                  std::pair(OokClockRecovery::kGentle, kClockRecoveryGentle),
                                  std::pair(OokClockRecovery::kChipDefault, kClockRecoveryChipDefault)}) {
        frames.clear();
        EXPECT_TRUE(lr2021.SetOokClockRecovery(setting));
        EXPECT_EQ(frames, std::vector<Frame>{frame});
    }
}

// The whole setup of MODE_S, the default mode, byte by byte.
static const std::vector<Frame> kModeSFrames = {
    {0x02, 0x00, 0x40, 0xF8, 0x14, 0x80},                                            // SetRfFrequency: 1090 MHz.
    {0x02, 0x01, 0x00, 0x00},                                                        // SetRxPath: LF, no boost.
    {0x01, 0x23, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},                                // CalibFe.
    {0x02, 0x07, 0x0A},                                                              // SetPacketType: OOK.
    {0x02, 0x81, 0x00, 0x1E, 0x84, 0x80, 0x00, 0x00},                                // SetOokModulationParams.
    {0x02, 0x82, 0x00, 0x08, 0x00, 0x00, 0x0E, 0x09},                                // SetOokPacketParams: 14 bytes.
    {0x01, 0x05, 0xF3, 0x08, 0x44, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},  // CRC handling.
    {0x02, 0x84, 0x00, 0x00, 0x00, 0x00, 0x00},                                      // SetOokSyncWord: none.
    {0x02, 0x88, 0x02, 0x85, 0x0F, 0x00, 0x00},                                      // SetOokDetector: 16 chips.
    kClockRecoveryGentle,
    {0x01, 0x1A, 0x14, 0x00, 0x00, 0x9A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},        // ConfigFifoIrq: 154 bytes.
    {0x01, 0x12, 0x06, 0x10},                                                        // SetDioFunction: DIO6 IRQ.
    {0x01, 0x15, 0x06, 0x00, 0x00, 0x00, 0x01},                                      // SetDioIrqConfig: RX FIFO.
    {0x02, 0x1A, 0x0D},                                                              // SetAgcGainManual: step 13.
    {0x01, 0x05, 0xF3, 0x01, 0x50, 0x00, 0x00, 0x00, 0xFF, 0x00, 0x00, 0x00, 0x18},  // No saturation blanking.
    {0x02, 0x0C, 0xFF, 0xFF, 0xFF},                                                  // SetRx: no timeout.
    {0x01, 0x00},                                                                    // GetStatus.
};

TEST(LR2021Commands, ModeSSetup) { EXPECT_EQ(SetupFrames(SettingsManager::kR1090PreambleModeModeS), kModeSFrames); }

// DF17 mode: another sync word and detector, and no clock recovery.
TEST(LR2021Commands, DF17Setup) {
    std::vector<Frame> expected = kModeSFrames;
    // Chips 00 10 01 01, first chip in the highest bit, 8 of them.
    expected[7] = {0x02, 0x84, 0x00, 0x00, 0x00, 0x25, 0x88};
    // 14 preamble chips. 0x20: the sync word is made of raw chips; encoded, the quiet chips 14 and 15 are no bit.
    expected[8] = {0x02, 0x88, 0x02, 0x85, 0x0D, 0x00, 0x20};
    expected[9] = kClockRecoveryOff;
    EXPECT_EQ(SetupFrames(SettingsManager::kR1090PreambleModeDF17), expected);
}

TEST(LR2021Commands, ManualGain) {
    for (auto mode : {SettingsManager::kR1090PreambleModeModeS, SettingsManager::kR1090PreambleModeDF17}) {
        std::vector<Frame> expected = SetupFrames(mode);
        *(expected.end() - 4) = {0x02, 0x1A, 0x07};
        EXPECT_EQ(SetupFrames(mode, 7), expected);
    }
}
