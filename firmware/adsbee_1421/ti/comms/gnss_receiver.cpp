#include "gnss_receiver.hh"

#include <ti/devices/cc13x4_cc26x4/driverlib/uart.h>
#include <ti/devices/cc13x4_cc26x4/inc/hw_memmap.h>
#include <ti/drivers/GPIO.h>
#include <ti/drivers/dpl/HwiP.h>

#include "comms.hh"
#include "gnss/gnss_at.hh"
#include "hal.hh"
#include "ti_drivers_config.h"

namespace {
volatile uint32_t pps_pulses = 0;
volatile bool tx_active = false;
volatile bool rx_overrun = false;
uint32_t tx_start_ms = 0;
// Longest a UBX frame takes to leave: 144 B at 4800 baud is 300 ms. Stop() doesn't wait longer for a lost callback.
constexpr uint32_t kMaxTxMs = 500;

// True while a UBX frame is on its way out.
bool TxBusy() { return tx_active && get_time_since_boot_ms() - tx_start_ms < kMaxTxMs; }

void OnPPS(uint_least8_t) { pps_pulses = pps_pulses + 1; }

void OnUARTEvent(UART2_Handle, uint32_t event, uint32_t, void*) {
    if (event & UART2_EVENT_OVERRUN) rx_overrun = true;
    if (event & UART2_EVENT_TX_BEGIN) tx_active = true;
    if (event & UART2_EVENT_TX_FINISHED) tx_active = false;
}
}  // namespace

bool GNSSReceiver::OpenUART(uint32_t baud) {
    UART2_Params params;
    UART2_Params_init(&params);
    params.baudRate = baud;
    params.readMode = UART2_Mode_NONBLOCKING;
    params.writeMode = UART2_Mode_NONBLOCKING;
    params.eventMask = UART2_EVENT_TX_BEGIN | UART2_EVENT_TX_FINISHED | UART2_EVENT_OVERRUN;
    params.eventCallback = OnUARTEvent;
    uart_ = UART2_open(GNSS_UART, &params);
    if (!uart_) return false;
    tx_active = false;
    rx_overrun = false;
    UART2_rxEnable(uart_);
    baud_ = baud;
    // Drain before half a read chunk is due, to keep well inside the 256 B DMA ring.
    poll_interval_us_ = static_cast<uint32_t>(kReadChunk / 2 * 10 * 1000000ull / baud);
    if (poll_interval_us_ > 5000) poll_interval_us_ = 5000;
    return true;
}

void GNSSReceiver::CloseUART() {
    if (!uart_) return;
    UART2_close(uart_);
    uart_ = nullptr;
    baud_ = 0;
}

bool GNSSReceiver::Open(uint32_t baud) {
    if (!OpenUART(baud)) return false;
    // TIMEPULSE also drives the MAX-M10S SAFEBOOT_N strap: never pull it low.
    GPIO_setConfig(GNSS_PPS, GPIO_CFG_IN_PU | GPIO_CFG_IN_INT_RISING);
    GPIO_setCallback(GNSS_PPS, OnPPS);
    GPIO_clearInt(GNSS_PPS);
    GPIO_enableInt(GNSS_PPS);
    return true;
}

bool GNSSReceiver::Stop() {
    if (TxBusy()) return false;
    m10_.Stop();
    GPIO_disableInt(GNSS_PPS);
    GPIO_setCallback(GNSS_PPS, nullptr);
    CloseUART();
    // Unpowered inputs: no current into a module that is off, no floating-input current while we sleep.
    GPIO_setConfig(GNSS_TX, GPIO_CFG_NO_DIR);
    GPIO_setConfig(GNSS_RX, GPIO_CFG_NO_DIR);
    GPIO_setConfig(GNSS_PPS, GPIO_CFG_NO_DIR);
    pps_pulses = 0;
    parser_ = NMEAParser();
    type_ = SettingsManager::kGNSSReceiverNone;
    notify_has_emitted_ = false;
    return true;
}

bool GNSSReceiver::Configure(bool enabled, SettingsManager::GNSSReceiverType type, uint32_t baud) {
    if (!enabled) type = SettingsManager::kGNSSReceiverNone;
    if (type != type_ || type == SettingsManager::kGNSSReceiverNone) {
        if (!Stop()) return false;
        if (type == SettingsManager::kGNSSReceiverNone) return true;
        if (!Open(baud)) {
            Stop();
            return false;
        }
        type_ = type;
    }
    const uint32_t now_ms = get_time_since_boot_ms();
    if (type_ == SettingsManager::kGNSSReceiverUBXMIA) {
        m10_.Start(baud, now_ms);  // Probes at the current rate first, then commands the receiver to baud.
    } else if (!SetBaudrate(baud)) {
        return false;
    }
    return true;
}

bool GNSSReceiver::ApplySettings() {
    const auto& settings = settings_manager.settings;
    return Configure(settings.gnss_enabled, settings.gnss_receiver_type, settings.gnss_uart_baud_rate);
}

bool GNSSReceiver::SetBaudrate(uint32_t baud) {
    if (uart_ && baud == baud_) return true;
    if (TxBusy() || !uart_) return false;
    const uint32_t previous = baud_;
    CloseUART();
    if (OpenUART(baud)) return true;
    OpenUART(previous);
    return false;
}

bool GNSSReceiver::Transmitting() const { return TxBusy(); }

bool GNSSReceiver::SendUbx(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t length) {
    if (!uart_ || TxBusy()) return false;
    uint8_t frame[kMaxTxFrameSize];
    const uint16_t size = UBX::WriteFrame(cls, id, payload, length, frame, sizeof(frame));
    if (size == 0) return false;
    // A stale end-of-transmission flag makes the UART2 interrupt busy-wait for a whole frame.
    UARTIntClear(UART1_BASE, UART_INT_EOT);
    tx_start_ms = get_time_since_boot_ms();
    tx_active = true;  // Until UART2_EVENT_TX_FINISHED.
    size_t written = 0;
    if (UART2_write(uart_, frame, size, &written) == UART2_STATUS_SUCCESS && written == size) return true;
    tx_active = false;
    return false;
}

void GNSSReceiver::Read(uint32_t now_ms) {
    const uint64_t now_us = get_time_since_boot_us();
    if (now_us - last_poll_us_ < poll_interval_us_) return;
    last_poll_us_ = now_us;
    if (rx_overrun) {
        rx_overrun = false;
        rx_overruns_++;
        UART2_flushRx(uart_);  // A cut sentence or frame then fails its checksum.
        return;
    }
    char bytes[kReadChunk];
    size_t count = 0;
    UART2_read(uart_, bytes, sizeof(bytes), &count);
    // A full chunk may leave more in the ring: read again on the next pass.
    if (count == sizeof(bytes)) last_poll_us_ = now_us - poll_interval_us_;
    const bool m10 = type_ == SettingsManager::kGNSSReceiverUBXMIA;
    parser_.SetTimestampMs(now_ms);
    for (size_t i = 0; i < count; i++) {
        if (m10 && !m10_.Ingest(static_cast<uint8_t>(bytes[i]), now_ms)) continue;
        const NMEAParser::SentenceType sentence = parser_.IngestByte(bytes[i]);
        if (sentence == NMEAParser::kSentenceGGA || sentence == NMEAParser::kSentenceRMC ||
            sentence == NMEAParser::kSentenceGST) {
            m10_.OnNMEASentence(now_ms);
        }
    }
}

void GNSSReceiver::Update() {
    if (!uart_) return;
    const uint32_t now_ms = get_time_since_boot_ms();
    Read(now_ms);
    if (type_ == SettingsManager::kGNSSReceiverUBXMIA) m10_.Update(now_ms);
    if (settings_manager.settings.gnss_notify) NotifyFix(now_ms);
}

void GNSSReceiver::NotifyFix(uint32_t now_ms) {
    const bool valid = HasValidFix();
    if (notify_has_emitted_ && (valid == notify_last_valid_ || now_ms - notify_last_ms_ < kFixNotifyMinIntervalMs)) {
        return;
    }
    char fields[kGNSSFixFieldsMaxLen];
    FormatGNSSFixFields(fields, sizeof(fields), valid, parser_.fix(), pps_count());
    CONSOLE_INFO("GNSSReceiver::Update", "GNSS_FIX=%s", fields);
    notify_has_emitted_ = true;
    notify_last_valid_ = valid;
    notify_last_ms_ = now_ms;
}

GNSSFix GNSSReceiver::Snapshot(uint32_t now_ms) const {
    if (!uart_) return GNSSFix();
    GNSSFix out = parser_.Snapshot(now_ms);
    out.enabled = true;
    return out;
}

bool GNSSReceiver::HasValidFix() const { return Snapshot(get_time_since_boot_ms()).position_valid; }

uint32_t GNSSReceiver::pps_count() const { return pps_pulses; }
