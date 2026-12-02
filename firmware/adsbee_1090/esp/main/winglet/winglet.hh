#pragma once

/**
 * ADSBee Winglet: the entry points from the shared ADSBee 1090 code into winglet/. The Winglet runs the ADSBee 1090
 * image; every call site checks BoardIdentity::IsWinglet() first, so on any other board nothing of winglet/ runs: no
 * task, buffer, driver init, I2C/SPI probe or periodic work.
 *
 * Call sites (all behind BoardIdentity::IsWinglet()):
 * - app_main(): Winglet::Start() once the board is known (BoardIdentity::DetectWithRetry()), Winglet::Update() from the
 *   main loop.
 * - ADSBeeServer: WingletGDL90 (winglet_gdl90.hh) AHRS messages and barometric ownship altitude.
 * - ObjectDictionary: AT+WINGLET_TEST requests go to the queue Start() creates (kAddrWingletTest).
 */
namespace Winglet {

/**
 * Allocates the WingletApp in PSRAM and brings up the Winglet peripherals, e-paper UI and AHRS. Does nothing without
 * PSRAM (every Winglet has it).
 */
void Start();

// Polls the sensors, runs the AHRS, keys, LEDs and e-paper refresh. Call every main loop (10 ms). No-op until Start().
void Update();

}  // namespace Winglet
