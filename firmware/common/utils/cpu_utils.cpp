#include "cpu_utils.hh"

#ifdef ON_PICO
#include "hardware/structs/nvic.h"
#include "hardware/structs/scb.h"
#include "hardware/structs/systick.h"
#include "hardware/sync.h"
#endif

#ifdef ON_ESP32
temperature_sensor_handle_t CPUMonitor::temp_sensor_handle_ = nullptr;
bool CPUMonitor::temp_sensor_initialized_ = false;
#endif

void CPUMonitor::Init() {
#ifdef ON_PICO
    adc_set_temp_sensor_enabled(true);
#elif defined(ON_TI)
    Temperature_init();
#elif defined(ON_ESP32)
    temperature_sensor_config_t temp_sensor_config = {
        .range_min = 50, .range_max = 125, .clk_src = TEMPERATURE_SENSOR_CLK_SRC_DEFAULT, .flags = {.allow_pd = 0}
        // Do not allow power down in light sleep.
    };
    if (temperature_sensor_install(&temp_sensor_config, &temp_sensor_handle_) == ESP_OK) {
        temp_sensor_initialized_ = true;
    }
    if (!temp_sensor_handle_) {
        CONSOLE_ERROR("CPUMonitor::Init", "Failed to initialize temperature sensor.");
        return;
    }
    temperature_sensor_enable(temp_sensor_handle_);
#endif
}

#ifdef ON_ESP32
void CPUMonitor::ReadCPUUsage(uint8_t& core_0_usage_percent, uint8_t& core_1_usage_percent) {
    // The time spent in a core's IDLE task is the time that core was *not* busy. Don't use uxTaskGetSystemState() for
    // this: it holds the kernel lock while it scans the stack of every task, 1.5 ms and more. The SPI slave interrupt
    // needs that lock before it can arm the next receive, and the RP2040 sends its next packet 2 ms after the last one.
    uint32_t total_run_time = portGET_RUN_TIME_COUNTER_VALUE();
    uint32_t idle_run_time_core_0 = ulTaskGetIdleRunTimeCounterForCore(0);
    uint32_t idle_run_time_core_1 = ulTaskGetIdleRunTimeCounterForCore(1);

    // Utilization since the last call. The counters are cumulative 32-bit values that wrap, so use unsigned deltas.
    uint32_t total_delta = total_run_time - last_total_run_time_;
    core_0_usage_percent = UsagePercentFromIdleDelta(idle_run_time_core_0 - last_idle_run_time_core_0_, total_delta);
    core_1_usage_percent = UsagePercentFromIdleDelta(idle_run_time_core_1 - last_idle_run_time_core_1_, total_delta);
    last_total_run_time_ = total_run_time;
    last_idle_run_time_core_0_ = idle_run_time_core_0;
    last_idle_run_time_core_1_ = idle_run_time_core_1;
}
#else
bool CPUMonitor::Update() {
    uint32_t current_timestamp_ms = get_time_since_boot_ms();

    // Use local copies of last_update_timestamp_ms_ and ticks_since_last_update_ to avoid issues if
    // Update() is called from a different core than the core calling Tick().
    uint32_t delta_time_ms = current_timestamp_ms - last_update_timestamp_ms_;
    uint32_t ticks_since_last_update = ticks_since_last_update_;

    if (delta_time_ms < config_.update_interval_ms) {
        return false;  // Not enough time has passed since the last update.
    }

    if (config_.use_busy_time) {
        uint32_t work_us = work_us_;
        uint32_t isr_us = isr_us_;
        cpu_usage_percent_ =
            UsagePercentFromBusyDelta((work_us - last_work_us_) + (isr_us - last_isr_us_), delta_time_ms * kUsPerMs);
        last_work_us_ = work_us;
        last_isr_us_ = isr_us;
        last_update_timestamp_ms_ = current_timestamp_ms;
        return true;
    }

    // Number of ticks that would correspond to 100% CPU usage.
    uint32_t idle_expected_ticks =
        MAX(delta_time_ms * config_.idle_ticks_per_update_interval / config_.update_interval_ms,
            1);  // No division by zero.
    uint32_t full_usage_expected_ticks =
        MAX(delta_time_ms * full_usage_ticks_per_update_interval_ / config_.update_interval_ms,
            1);  // No division by zero.
    // A loop slower than the full usage rate is saturated; clamp the excess at 0 so the subtraction can't wrap.
    uint64_t excess_ticks = ticks_since_last_update > full_usage_expected_ticks
                                ? ticks_since_last_update - full_usage_expected_ticks
                                : 0;
    cpu_usage_percent_ = 100 - MIN(excess_ticks * 100 / idle_expected_ticks, 100);

    // Reset the counters.
    ticks_since_last_update_ = 0;
    last_update_timestamp_ms_ = current_timestamp_ms;
    return true;
}
#endif

#ifdef ON_PICO
namespace {
constexpr uint16_t kNumTimedExceptions = VTABLE_FIRST_IRQ + NUM_IRQS;
constexpr uint16_t kSysTickException = 15;

CPUMonitor* timed_monitors[NUM_CORES] = {nullptr};
irq_handler_t timed_handlers[kNumTimedExceptions] = {nullptr};  // Original handler of each wrapped vector.

void __time_critical_func(timed_exception_handler)() {
    CPUMonitor* monitor = timed_monitors[get_core_num()];
    if (monitor == nullptr) {  // Wrapped by the other core but enabled on this one.
        timed_handlers[__get_current_exception()]();
        return;
    }
    monitor->OnISREnter();
    timed_handlers[__get_current_exception()]();
    monitor->OnISRExit();
}
}  // namespace

CPUMonitor* CPUMonitor::ThisCore() { return timed_monitors[get_core_num()]; }

void CPUMonitor::TimeInterrupts() {
    isr_depth_ = 0;  // No interrupt runs on this core in thread mode; one may have been cut off by a core reset.
    timed_monitors[get_core_num()] = this;
    irq_handler_t* vtable = reinterpret_cast<irq_handler_t*>(scb_hw->vtor);
    uint64_t enabled = static_cast<uint64_t>(nvic_hw->iser) << VTABLE_FIRST_IRQ;  // This core's NVIC.
    if (systick_hw->csr & M0PLUS_SYST_CSR_TICKINT_BITS) {
        enabled |= 1ull << kSysTickException;
    }
    for (uint16_t exception = kSysTickException; exception < kNumTimedExceptions; exception++) {
        if (!(enabled & (1ull << exception)) || vtable[exception] == timed_exception_handler) {
            continue;
        }
        timed_handlers[exception] = vtable[exception];
        __dmb();  // The original handler must be in place before the wrapper can run.
        vtable[exception] = timed_exception_handler;
        timed_exceptions_ |= 1ull << exception;
    }
}

void CPUMonitor::StopTimingInterrupts() {
    irq_handler_t* vtable = reinterpret_cast<irq_handler_t*>(scb_hw->vtor);
    for (uint16_t exception = kSysTickException; exception < kNumTimedExceptions; exception++) {
        if ((timed_exceptions_ & (1ull << exception)) && vtable[exception] == timed_exception_handler) {
            vtable[exception] = timed_handlers[exception];
        }
    }
    timed_exceptions_ = 0;
}
#endif

int8_t CPUMonitor::ReadTemperatureDegC() {
#ifdef ON_PICO
    // Wait for any in-progress ADC conversion (e.g. from non-blocking RSSI read) to complete,
    // then select the temp sensor channel and do a fresh read. This avoids a race condition
    // where adc_read() returns the result from a different channel's conversion.
    static constexpr uint32_t kAdcTimeoutUs = 1000;  // 1ms worst case for a single 96-cycle conversion at 48MHz.
    uint32_t start_us = time_us_32();
    while (!(adc_hw->cs & ADC_CS_READY_BITS)) {
        if (time_us_32() - start_us > kAdcTimeoutUs) {
            CONSOLE_ERROR("CPUMonitor::ReadTemperatureDegC", "ADC not ready after %lu us, possible hardware fault.",
                          kAdcTimeoutUs);
            return INT8_MIN;
        }
        tight_loop_contents();
    }
    adc_select_input(kTempSensorADCChannel);
    // Use signed arithmetic to avoid underflow for temperatures above 27°C (where ADC mV < 706).
    int32_t temp_adc_mv = adc_read() * 3300 / (0xFFF);  // Convert 12-bit ADC reading to mV assuming VREF=3.3V.
    // Convert the ADC reading to degrees C using the formula from the RP2040 datasheet.
    // See: https://datasheets.raspberrypi.com/rp2040/rp2040-datasheet.pdf Section 4.9.5
    return static_cast<int8_t>(27 - (temp_adc_mv - 706) * 581 / 1000);
#elif defined(ON_TI)
    // NOTE: Temperature_init() must be called before using this function.
    return Temperature_getTemperature();  // Convert degrees C to milliC.
#elif defined(ON_ESP32)
    if (!temp_sensor_handle_) {
        CONSOLE_ERROR("CPUMonitor::ReadTemperatureDegC",
                      "Attempted to read temperature without an initialized temperature sensor handle.");
        return 0;  // Not initialized.
    }
    if (!temp_sensor_initialized_) {
        CONSOLE_ERROR("CPUMonitor::ReadTemperatureDegC", "Attempted to read temperature without initializing sensor.");
        return 0;  // Not initialized.
    }
    float temp_deg_c = 0.0f;
    temperature_sensor_get_celsius(temp_sensor_handle_, &temp_deg_c);
    return static_cast<int8_t>(temp_deg_c);
#else
    return 0;
#endif
}