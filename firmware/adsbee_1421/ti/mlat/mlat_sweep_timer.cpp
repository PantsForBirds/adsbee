#include "mlat_sweep_timer.hh"

#include <ti/devices/DeviceFamily.h>
#include DeviceFamily_constructPath(driverlib/timer.h)
#include DeviceFamily_constructPath(inc/hw_ints.h)
#include DeviceFamily_constructPath(inc/hw_memmap.h)
#include <ti/drivers/Power.h>
#include <ti/drivers/dpl/HwiP.h>
#include <ti/drivers/power/PowerCC26X2.h>

namespace mlat_sweep_timer {

static HwiP_Struct hwi;
static void (*callback)() = nullptr;
static bool running = false;

static void Isr(uintptr_t arg) {
    (void)arg;
    if (!(TimerIntStatus(GPT1_BASE, true) & TIMER_TIMB_TIMEOUT)) {
        return;  // Of a shot that Fire() replaced when its interrupt was already pending.
    }
    TimerIntClear(GPT1_BASE, TIMER_TIMB_TIMEOUT);
    if (callback != nullptr) {
        callback();
    }
}

void Start(void (*fxn)()) {
    if (running) {
        return;
    }
    callback = fxn;
    Power_setDependency(PowerCC26XX_PERIPH_GPT1);
    // GPT1A is only a uDMA channel of mlat_clear_dma (software requests); timer A stays off.
    TimerDisable(GPT1_BASE, TIMER_B);
    TimerConfigure(GPT1_BASE, TIMER_CFG_SPLIT_PAIR | TIMER_CFG_B_ONE_SHOT);
    TimerPrescaleSet(GPT1_BASE, TIMER_B, 0);
    TimerIntClear(GPT1_BASE, TIMER_TIMB_TIMEOUT);
    TimerIntEnable(GPT1_BASE, TIMER_TIMB_TIMEOUT);
    HwiP_Params params;
    HwiP_Params_init(&params);
    params.priority = ~0;  // As the GPIO HWIs (ti_drivers_config.c).
    HwiP_construct(&hwi, INT_GPT1B, Isr, &params);
    running = true;
}

void Stop() {
    if (!running) {
        return;
    }
    running = false;
    TimerDisable(GPT1_BASE, TIMER_B);
    TimerIntDisable(GPT1_BASE, TIMER_TIMB_TIMEOUT);
    TimerIntClear(GPT1_BASE, TIMER_TIMB_TIMEOUT);
    HwiP_destruct(&hwi);
    Power_releaseDependency(PowerCC26XX_PERIPH_GPT1);
}

void Fire(uint32_t ticks) {
    if (!running) {
        return;
    }
    if (ticks == 0) {
        ticks = 1;
    } else if (ticks > kMaxTicks) {
        ticks = kMaxTicks;
    }
    TimerDisable(GPT1_BASE, TIMER_B);
    TimerIntClear(GPT1_BASE, TIMER_TIMB_TIMEOUT);
    TimerLoadSet(GPT1_BASE, TIMER_B, ticks);
    TimerEnable(GPT1_BASE, TIMER_B);
}

}  // namespace mlat_sweep_timer
