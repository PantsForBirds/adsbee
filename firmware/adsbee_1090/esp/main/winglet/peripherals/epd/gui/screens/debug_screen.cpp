#include "debug_screen.hh"

#include <cstdio>

#include "canvas.hh"
#include "fonts.h"
#include "ui_data.hh"

// Sensor driver + helper headers (reachable via the "peripherals" include dir).
#include "aht20.hh"
#include "bq27427.hh"
#include "compass.hh"
#include "lsm6dsv.hh"
#include "ltr_329.hh"
#include "mmc5603.hh"
#include "mp2722.hh"
#include "orientation_cube.hh"
#include "sensor_fusion.hh"
#include "spa06_003.hh"

namespace winglet_ui {

// Original bring-up telemetry dump, factored out of app_main unchanged. Draws
// ~11 sensor lines plus the orientation cube and mag compass.
void DrawDebugScreen(Canvas& c, const DebugScreenSources& s) {
    char line[64];
    int y = 0;
    constexpr int kLineH = 13;  // Font12 height 12 + 1 px gap
    auto draw = [&](const char* str) {
        c.DrawString(0, y, str, &Font12, kWhite, kBlack);
        y += kLineH;
    };

    // Unknown values print "--", never a number (a sensor that is absent, failed init or
    // has not produced a reading yet would otherwise show 0.00 or a stale default).
    // AHT20 / SPL06 / MMC5603 have no data-valid flag: they count as known once
    // initialized and, for AHT20 / SPL06, once a first reading has landed (their
    // values start at exactly 0).
    const bool ltr_ok = s.ltr.IsInitialized();
    const bool aht_ok = s.aht.IsInitialized() &&
                        !(s.aht.GetTemperatureCelsius() == 0.0f && s.aht.GetRelativeHumidity() == 0.0f);
    const bool spl_ok = s.spl.IsInitialized() && s.spl.GetPressureHpa() > 0.0f;
    const bool mag_ok = s.mmc.IsInitialized();
    const bool bq_ok = s.bq.IsDataValid();
    const bool quat_ok = s.imu.IsQuaternionValid();

    if (ltr_ok) {
        snprintf(line, sizeof line, "Lux:%.1f c0:%u c1:%u", s.ltr.GetLux(), s.ltr.GetCh0Raw(),
                 s.ltr.GetCh1Raw());
    } else {
        snprintf(line, sizeof line, "Lux:-- c0:-- c1:--");
    }
    draw(line);
    if (aht_ok) {
        snprintf(line, sizeof line, "AHT T:%.2fC H:%.1f%%", s.aht.GetTemperatureCelsius(),
                 s.aht.GetRelativeHumidity());
    } else {
        snprintf(line, sizeof line, "AHT T:-- H:--");
    }
    draw(line);
    if (spl_ok) {
        snprintf(line, sizeof line, "SPL P:%.1fhPa T:%.2fC", s.spl.GetPressureHpa(),
                 s.spl.GetTemperatureCelsius());
        draw(line);
        snprintf(line, sizeof line, "Alt:%.2fm", s.spl.GetAltitudeMeters());
    } else {
        snprintf(line, sizeof line, "SPL P:-- T:--");
        draw(line);
        snprintf(line, sizeof line, "Alt:--");
    }
    draw(line);
    if (mag_ok) {
        snprintf(line, sizeof line, "Mag X:%.1f Y:%.1f Z:%.1fuT", s.mmc.GetMagneticFieldXUt(),
                 s.mmc.GetMagneticFieldYUt(), s.mmc.GetMagneticFieldZUt());
    } else {
        snprintf(line, sizeof line, "Mag X:-- Y:-- Z:--");
    }
    draw(line);
    snprintf(line, sizeof line, "PwrGood:%d", s.mp.IsPowerGood() ? 1 : 0);
    draw(line);
    if (bq_ok) {
        snprintf(line, sizeof line, "Batt:%u%% %dmW", s.bq.GetStateOfChargePct(), s.bq.GetAveragePowerMw());
    } else {
        snprintf(line, sizeof line, "Batt:-- --");
    }
    draw(line);
    int32_t tte = s.bq.GetTimeToEmptyMinutes();
    if (bq_ok && tte >= 0) {
        snprintf(line, sizeof line, "TTE:%ldh%02ldm", (long)(tte / 60), (long)(tte % 60));
    } else {
        snprintf(line, sizeof line, "TTE:--");
    }
    draw(line);
    snprintf(line, sizeof line, "Quat %s", quat_ok ? "ok" : "--");
    draw(line);
    if (quat_ok) {
        snprintf(line, sizeof line, " w:%.3f x:%.3f", s.imu.GetQuaternion().w, s.imu.GetQuaternion().x);
        draw(line);
        snprintf(line, sizeof line, " y:%.3f z:%.3f", s.imu.GetQuaternion().y, s.imu.GetQuaternion().z);
        draw(line);
    } else {
        draw(" w:-- x:--");
        draw(" y:-- z:--");
    }
    if (s.fusion.IsValid()) {
        snprintf(line, sizeof line, "Hdg:%.0f P:%.0f R:%.0f%s", s.fusion.GetHeadingDeg(),
                 s.fusion.GetPitchDeg(), s.fusion.GetRollDeg(), s.fusion.IsCalibrated() ? "" : "*");
    } else {
        snprintf(line, sizeof line, "Hdg:-- P:-- R:--");
    }
    draw(line);

    // if (s.fusion.IsValid()) {
    //     DrawOrientationCube(c, 198, 132, 22.f, s.fusion.GetFusedQuaternion());
    // }
    // DrawCompass(c, 222, 52, 26, s.fusion.GetMagHeadingLevelDeg(), s.fusion.GetMagHeadingFlatDeg(),
    //             s.fusion.IsMagHeadingValid());
}

}  // namespace winglet_ui
