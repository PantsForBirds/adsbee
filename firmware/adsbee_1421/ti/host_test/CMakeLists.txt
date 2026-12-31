# Host unit tests for the ADSBee 1421 CC1314 application (googletest, separate from the TI build).
# Build googletest first:
#   cd firmware/modules/googletest && mkdir build && cd build && cmake -DBUILD_SHARED_LIBS=ON .. && make
# Then:
#   cmake -S firmware/adsbee_1421/ti/host_test -B /tmp/adsbee_1421_host_test
#   cmake --build /tmp/adsbee_1421_host_test && ctest --test-dir /tmp/adsbee_1421_host_test --output-on-failure
# -DADSBEE_1421_CCFG_BIN=<file> also checks a built image's CCFG
# (arm-none-eabi-objcopy -O binary -j .ccfg adsbee_1421.elf <file>).
# ccfg_bootloader_test needs no googletest:
#   cmake --build <dir> --target ccfg_bootloader_test && ctest --test-dir <dir> -R ccfg_bootloader --output-on-failure
cmake_minimum_required(VERSION 3.13)
project(adsbee_1421_host_test CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE "Debug")

set(ADSBEE_1421_TI_DIR "${CMAKE_CURRENT_SOURCE_DIR}/..")
set(ADSBEE_COMMON_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../common")
set(ADSBEE_MODULES_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../modules")

find_package(Threads REQUIRED)

add_compile_definitions(ON_HOST)
add_compile_options(
    -Wall                # Include all warnings.
    -Wextra
    -Werror
    -ftrapv # Trap on signed integer overflow (undefined behavior).
)

add_executable(host_test main.cc)

# Test: Pull in google test library
add_library(libgtest SHARED IMPORTED)
set_target_properties(libgtest PROPERTIES IMPORTED_LOCATION ${ADSBEE_MODULES_DIR}/googletest/build/lib/libgtest.so)
target_link_libraries(host_test PRIVATE libgtest Threads::Threads)

# The LR2021 driver without its receive path, on fake TI drivers.
set(LR2021_SOURCES
    ${ADSBEE_1421_TI_DIR}/lr2021/lr2021.cpp
    ${ADSBEE_1421_TI_DIR}/lr2021/lr2021_common.cpp
    ${ADSBEE_1421_TI_DIR}/lr2021/lr2021_fifo.cpp
    ${ADSBEE_1421_TI_DIR}/lr2021/lr2021_ll.cpp
    ${ADSBEE_1421_TI_DIR}/lr2021/lr2021_ook.cpp
    ${ADSBEE_1421_TI_DIR}/lr2021/lr2021_regmem.cpp
    ${ADSBEE_1421_TI_DIR}/lr2021/lr2021_system.cpp
)

target_sources(host_test PRIVATE
    ${ADSBEE_1421_TI_DIR}/packet_decoder.cpp  # DecodeOne() only: Update() needs the SDK (left out ON_HOST).
    ${ADSBEE_1421_TI_DIR}/settings/settings_strs.cpp
    ${LR2021_SOURCES}
    ${ADSBEE_COMMON_DIR}/adsb/decode_utils.cpp
    ${ADSBEE_COMMON_DIR}/adsb/mode_s_packet.cpp
    ${ADSBEE_COMMON_DIR}/utils/buffer_utils.cpp
    ${ADSBEE_COMMON_DIR}/utils/crc/crc.cpp  # crc32_ieee_802_3 for Settings::IsValid(), and the Mode S CRC.
    ${ADSBEE_COMMON_DIR}/gnss/m10_receiver.cc
    ${ADSBEE_COMMON_DIR}/gnss/ubx.cc
    test_health_string.cc
    test_led_blink_args.cc
    test_lr2021_commands.cc
    test_lr2021_drain_state.cc
    test_lr2021_fifo_align.cc
    test_lr2021_ook_adsb.cc
    test_lr2021_packet_end.cc
    test_lr2021_rssi_levels.cc
    test_lr2021_status_tracker.cc
    test_lr2021_sync_bus.cc
    test_m10_receiver.cc
    test_mlat_pairing.cc
    test_packet_decoder.cc
    test_settings.cc
    test_settings_hash.cc
    test_sync_boot.cc
    test_uplink_tx_budget.cc
    test_console_input.cc
    test_watchdog_timeout.cc
)
target_compile_definitions(host_test PRIVATE
    HARDWARE_UNIT_TESTS  # As in the firmware build: LR2021::StartRssiScan().
    ADSBEE_1421_SYSCFG_DIR="${ADSBEE_1421_TI_DIR}/syscfg"
    HEALTH_STRING_VECTORS="${CMAKE_CURRENT_SOURCE_DIR}/../../../scripts/health_string/vectors.txt")

# mode_s_packet.cpp prints uint32_t with %lX, which warns on 64-bit hosts.
set_source_files_properties(${ADSBEE_COMMON_DIR}/adsb/mode_s_packet.cpp ${LR2021_SOURCES}
    PROPERTIES COMPILE_OPTIONS -Wno-format)

target_include_directories(host_test PRIVATE
    fake_ti_sdk
    ${ADSBEE_MODULES_DIR}/googletest/googletest/include
    ${ADSBEE_1421_TI_DIR}
    ${ADSBEE_1421_TI_DIR}/lr2021
    ${ADSBEE_1421_TI_DIR}/settings
    ${ADSBEE_1421_TI_DIR}/utils
    ${ADSBEE_COMMON_DIR}
    ${ADSBEE_COMMON_DIR}/adsb
    ${ADSBEE_COMMON_DIR}/comms/uat_uplink
    ${ADSBEE_COMMON_DIR}/utils
    ${ADSBEE_COMMON_DIR}/utils/crc
    ${ADSBEE_COMMON_DIR}/utils/geo
    .  # comms.hh: console logging for host tests
)

# Make test runnable with "make test".
enable_testing()

include(GoogleTest)
gtest_discover_tests(host_test
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    PROPERTIES
        TIMEOUT 30
        DISCOVERY_TIMEOUT 10
)

# The whole LR2021 driver on a simulated board (ti_stubs/), in its own program: its receive path runs for real.
add_executable(lr2021_drain_test
    main.cc
    test_lr2021_drain.cc
    ${ADSBEE_1421_TI_DIR}/lr2021/lr2021.cpp
    ${ADSBEE_1421_TI_DIR}/lr2021/lr2021_async.cpp
    ${ADSBEE_1421_TI_DIR}/lr2021/lr2021_common.cpp
    ${ADSBEE_1421_TI_DIR}/lr2021/lr2021_fifo.cpp
    ${ADSBEE_1421_TI_DIR}/lr2021/lr2021_irq_drain.cpp
    ${ADSBEE_1421_TI_DIR}/lr2021/lr2021_ll.cpp
    ${ADSBEE_1421_TI_DIR}/lr2021/lr2021_ook.cpp
    ${ADSBEE_1421_TI_DIR}/lr2021/lr2021_regmem.cpp
    ${ADSBEE_1421_TI_DIR}/lr2021/lr2021_system.cpp
)
target_link_libraries(lr2021_drain_test PRIVATE libgtest Threads::Threads)
target_include_directories(lr2021_drain_test PRIVATE
    ti_stubs
    ${ADSBEE_MODULES_DIR}/googletest/googletest/include
    ${ADSBEE_1421_TI_DIR}
    ${ADSBEE_1421_TI_DIR}/lr2021
    ${ADSBEE_1421_TI_DIR}/settings
    ${ADSBEE_COMMON_DIR}
    ${ADSBEE_COMMON_DIR}/adsb
    ${ADSBEE_COMMON_DIR}/utils
    ${ADSBEE_COMMON_DIR}/utils/crc
    ${ADSBEE_COMMON_DIR}/utils/geo
    .  # comms.hh: console logging for host tests
)
gtest_discover_tests(lr2021_drain_test DISCOVERY_TIMEOUT 10 PROPERTIES TIMEOUT 30)

# CcfgBootloader (AT+BOOTLOADER_PIN) tests, without googletest.
add_executable(ccfg_bootloader_test ccfg_bootloader_test.cc)
target_include_directories(ccfg_bootloader_test PRIVATE ${ADSBEE_1421_TI_DIR}/settings)
add_test(NAME ccfg_bootloader_test COMMAND ccfg_bootloader_test)
if(ADSBEE_1421_CCFG_BIN)
    add_test(NAME ccfg_bootloader_built_image_test COMMAND ccfg_bootloader_test ${ADSBEE_1421_CCFG_BIN})
endif()

# The console's aircraft reports: the real reporting functions and aircraft dictionary on a simulated UART (report_rounds/).
set(OPENDRONEID_DIR "${ADSBEE_MODULES_DIR}/opendroneid-core-c/libopendroneid")
enable_language(C)
file(GLOB_RECURSE FEC_C_SOURCES ${ADSBEE_COMMON_DIR}/utils/fec/*.c)
add_executable(report_rounds_test
    main.cc
    report_rounds/test_dictionary_lock.cc
    report_rounds/test_report_rounds.cc
    ${ADSBEE_1421_TI_DIR}/settings/settings_strs.cpp
    ${ADSBEE_COMMON_DIR}/adsb/adsl_packet.cpp
    ${ADSBEE_COMMON_DIR}/adsb/aircraft_dictionary.cpp
    ${ADSBEE_COMMON_DIR}/adsb/decode_utils.cpp
    ${ADSBEE_COMMON_DIR}/adsb/mode_s_packet.cpp
    ${ADSBEE_COMMON_DIR}/adsb/mode_s_packet_decoder.cc
    ${ADSBEE_COMMON_DIR}/adsb/nasa_cpr/airborne/cpr.cpp
    ${ADSBEE_COMMON_DIR}/adsb/nasa_cpr/airborne/cpr_int.cpp
    ${ADSBEE_COMMON_DIR}/adsb/nasa_cpr/airborne/nl_int.cpp
    ${ADSBEE_COMMON_DIR}/adsb/nasa_cpr/nasa_cpr_airborne.cpp
    ${ADSBEE_COMMON_DIR}/adsb/nasa_cpr/nasa_cpr_surface.cpp
    ${ADSBEE_COMMON_DIR}/adsb/nasa_cpr/surface/cpr.cpp
    ${ADSBEE_COMMON_DIR}/adsb/nasa_cpr/surface/cpr_int.cpp
    ${ADSBEE_COMMON_DIR}/adsb/nasa_cpr/surface/nl_int.cpp
    ${ADSBEE_COMMON_DIR}/adsb/uat_packet.cpp
    ${ADSBEE_COMMON_DIR}/comms/asterix/asterix_utils.cpp
    ${ADSBEE_COMMON_DIR}/comms/beast/beast_utils.cpp
    ${ADSBEE_COMMON_DIR}/comms/comms_reporting.cpp
    ${ADSBEE_COMMON_DIR}/comms/gdl90/gdl90_utils.cpp
    ${ADSBEE_COMMON_DIR}/comms/mavlink/mavlink_utils.cpp
    ${ADSBEE_COMMON_DIR}/comms/raw/raw_utils.cpp
    ${ADSBEE_COMMON_DIR}/coprocessor/composite_array.cpp
    ${ADSBEE_COMMON_DIR}/utils/buffer_utils.cpp
    ${ADSBEE_COMMON_DIR}/utils/crc/crc.cpp
    ${ADSBEE_COMMON_DIR}/utils/data_structures.cpp
    ${ADSBEE_COMMON_DIR}/utils/fec/fec.cpp
    ${FEC_C_SOURCES}
    ${ADSBEE_COMMON_DIR}/utils/geo/geo_utils.cpp
    ${OPENDRONEID_DIR}/opendroneid.c
)
target_link_libraries(report_rounds_test PRIVATE libgtest Threads::Threads)
# The 1421's branches of the reporting functions.
set_source_files_properties(report_rounds/test_dictionary_lock.cc report_rounds/test_report_rounds.cc
    ${ADSBEE_COMMON_DIR}/comms/comms_reporting.cpp
    ${ADSBEE_COMMON_DIR}/comms/mavlink/mavlink_utils.cpp
    PROPERTIES COMPILE_DEFINITIONS ON_TI=1)
target_compile_options(report_rounds_test PRIVATE -w)  # Firmware sources with 32-bit formats.
target_compile_definitions(report_rounds_test PRIVATE AIRCRAFT_DICTIONARY_MAX_NUM_AIRCRAFT=400)
set_target_properties(report_rounds_test PROPERTIES CXX_STANDARD 23)
target_include_directories(report_rounds_test PRIVATE
    report_rounds
    ${ADSBEE_MODULES_DIR}/googletest/googletest/include
    ${ADSBEE_1421_TI_DIR}/comms
    ${ADSBEE_1421_TI_DIR}/settings
    ${ADSBEE_COMMON_DIR}
    ${ADSBEE_COMMON_DIR}/adsb
    ${ADSBEE_COMMON_DIR}/adsb/nasa_cpr
    ${ADSBEE_COMMON_DIR}/comms
    ${ADSBEE_COMMON_DIR}/comms/aircraftjson
    ${ADSBEE_COMMON_DIR}/comms/asterix
    ${ADSBEE_COMMON_DIR}/comms/beast
    ${ADSBEE_COMMON_DIR}/comms/csbee
    ${ADSBEE_COMMON_DIR}/comms/gdl90
    ${ADSBEE_COMMON_DIR}/comms/json
    ${ADSBEE_COMMON_DIR}/comms/mavlink
    ${ADSBEE_COMMON_DIR}/comms/raw
    ${ADSBEE_COMMON_DIR}/comms/uat_uplink
    ${ADSBEE_COMMON_DIR}/coprocessor
    ${ADSBEE_COMMON_DIR}/utils
    ${ADSBEE_COMMON_DIR}/utils/crc
    ${ADSBEE_COMMON_DIR}/utils/fec
    ${ADSBEE_COMMON_DIR}/utils/geo
    ${OPENDRONEID_DIR}
)
gtest_discover_tests(report_rounds_test DISCOVERY_TIMEOUT 10 PROPERTIES TIMEOUT 60)
