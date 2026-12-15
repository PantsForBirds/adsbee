#include "settings.hh"

extern "C" {
#include "ti/devices/cc13x2_cc26x2/driverlib/pwr_ctrl.h"
#include "ti/drivers/Power.h"
}

#include "sub_ghz_radio.hh"

bool SettingsManager::Apply() {
    if (settings.subg_supply == kSubGHzSupplyGLDO) {
        // TI's power policy turns the DC/DC back on each time it runs (and main()'s Power_disablePolicy() comes before
        // Board_init() re-enables it), so turn the policy off first.
        Power_disablePolicy();
        PowerCtrlSourceSet(PWRCTRL_PWRSRC_GLDO);
    }
    subg_radio.rx_enabled = settings.subg_rx_enabled;
    subg_radio.SetBiasTeeEnable(settings.subg_bias_tee_enabled);
    subg_radio.SetMode(settings.subg_mode);
    return true;
}