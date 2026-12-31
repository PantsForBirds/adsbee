add_executable(host_test main.cc)
add_executable(host_test_fpu main.cc)

find_package(Threads REQUIRED)

set(CMAKE_BUILD_TYPE "Debug") # Now that we've identified we're running tests, revert to an actual build config.

add_compile_options(
    -Wall                # Include all warnings.
    -Wno-format          # int != int32_t as far as the compiler is concerned because gcc has int32_t as long int
    -Wno-unused-function # we have some for the docs that aren't called
    -Wno-maybe-uninitialized
    -ftrapv # Trap on signed integer overflow (undefined behavior).
)

# Test: Pull in google test library
add_library(libgtest SHARED IMPORTED)
set_target_properties(libgtest PROPERTIES IMPORTED_LOCATION ${CMAKE_SOURCE_DIR}/../../modules/googletest/build/lib/libgtest.so)
target_link_libraries(host_test PRIVATE libgtest Threads::Threads)
target_link_libraries(host_test_fpu PRIVATE libgtest Threads::Threads)
target_compile_definitions(host_test_fpu PRIVATE HAS_FPU)
# Dictionary size per processor: RP2040 (no FPU) 400, ESP32 (FPU) 200.
target_compile_definitions(host_test PRIVATE AIRCRAFT_DICTIONARY_MAX_NUM_AIRCRAFT=400)
target_compile_definitions(host_test PRIVATE SWARM_RECORDING)
target_compile_definitions(host_test_fpu PRIVATE SWARM_RECORDING)
# The second test binary also runs the geo math with the multiply the RP2040 (Cortex-M0+) uses.
target_compile_definitions(host_test_fpu PRIVATE GEO_UTILS_SPLIT_MULTIPLY)
target_compile_definitions(host_test PRIVATE SETTINGS_BLOBS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/settings_blobs")
target_compile_definitions(host_test_fpu PRIVATE SETTINGS_BLOBS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/settings_blobs")
# Swarm report bodies as main sent them before the protocol registry (cases A-F).
target_compile_definitions(host_test PRIVATE SWARM_BODIES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/swarm_bodies")
target_compile_definitions(host_test_fpu PRIVATE SWARM_BODIES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/swarm_bodies")
# test_health_string.cc writes the vectors of AT+HS?'s decoders.
target_compile_definitions(host_test PRIVATE HEALTH_STRING_VECTORS="${CMAKE_SOURCE_DIR}/../../scripts/health_string/vectors_1090.txt")
target_compile_definitions(host_test_fpu PRIVATE HEALTH_STRING_VECTORS="${CMAKE_SOURCE_DIR}/../../scripts/health_string/vectors_1090.txt")
# ADSBee Beast extensions (2026-11-06) golden vectors (readsbee_vectors/readsbee_proto.py checks and regenerates them).
foreach(_test_tgt IN ITEMS host_test host_test_fpu)
    target_compile_definitions(${_test_tgt} PRIVATE READSBEE_VECTORS_JSON="${CMAKE_CURRENT_SOURCE_DIR}/readsbee_vectors/vectors.json")
endforeach()
# MAVLink send helpers need the firmware's comms_manager; tests only exercise message packing.
target_compile_definitions(host_test PRIVATE MAVLINK_NO_CONVENIENCE_FUNCTIONS)
target_compile_definitions(host_test_fpu PRIVATE MAVLINK_NO_CONVENIENCE_FUNCTIONS)

add_subdirectory(${ADSBEE_COMMON_DIR} ${CMAKE_BINARY_DIR}/adsbee_common)
add_subdirectory(${CMAKE_SOURCE_DIR}/bootloader ${CMAKE_BINARY_DIR}/bootloader)
add_subdirectory(${CMAKE_SOURCE_DIR}/application ${CMAKE_BINARY_DIR}/application)

foreach(_test_tgt IN ITEMS host_test host_test_fpu)
    target_sources(${_test_tgt} PRIVATE
        ${ADSBEE_MODULES_DIR}/cppAT/src/cpp_at.cc
        ${ADSBEE_MODULES_DIR}/cppAT/test/test_cpp_at.cc
        hal.cc
        main.cc
        settings.cc
        # test_ads_b_decoder.cc
        test_adsl_packet.cc
        test_adsl_aircraft.cc
        test_aircraft_dictionary_contact_modes.cc
        test_aircraft_dictionary_corrections.cc
        test_aircraft_dictionary_mode_s.cc
        test_aircraft_dictionary_air_ground.cc
        test_aircraft_dictionary_allocator.cc
        test_aircraft_dictionary_two_tasks.cc
        test_ble_adv_watchdog.cc
        test_ble_output_status.cc
        test_ble_scan_watchdog.cc
        test_broadcast_ring.cc
        test_buffer_utils.cc
        # test_adsbee.cc
        test_composite_array.cc
        test_esp32_firmware_check.cc
        test_fault_record.cc
        test_gdl90_ble_stream.cc
        test_health_string.cc
        ${CMAKE_SOURCE_DIR}/application/health_monitor.cc
        test_ble_output_buffers.cc
        test_cpu_utils.cc
        test_crc.cc
        test_mlat_time_sync.cc
        test_pps_clock.cc
        test_pps_labeling_replay.cc
        test_sync_pulse_service.cc
        test_data_structures.cc
        test_decode_utils.cc
        test_fixedmath.cc
        test_geo_utils.cc
        test_awb_positions.cc
        test_idle_session_tracker.cc
        test_ipv4_config.cc
        test_ipv6_config.cc
        test_static_ip_config.cc
        test_text_format.cc
        test_nasa_cpr.cc
        test_mode_s_packet_decoder.cc
        test_mode_s_single_bit_correction.cc
        test_mode_s_bit_error_correction.cc
        test_mode_s_single_bit_filter.cc
        test_nmea_parser.cc
        test_gnss_at.cc
        ${ADSBEE_COMMON_DIR}/gnss/nmea_parser.cc
        test_platform.cc
        test_reporting_aircraftjson.cc
        test_reporting_asterix.cc
        test_reporting_beast.cc
        test_reporting_beast_caps.cc
        test_beast_gps_time.cc
        test_reporting_csbee.cc
        test_reporting_gdl90.cc
        test_reporting_mavlink.cc
        test_reporting_raw.cc
        test_remote_id_guard.cc
        test_remote_id_tx_altitude.cc
        test_settings.cc
        test_settings_hash.cc
        test_settings_release_blobs.cc
        test_spi_coprocessor.cc
        test_spi_link_gate.cc
        test_at_console_guard.cc
        test_auto_update.cc
        test_wifi_network_selector.cc
        test_feed_datagram.cc
        test_flarm_nmea.cc
        test_baro_altitude.cc
        test_swarm.cc
        test_feed_send_buffer.cc
        test_feed_receiver_id.cc
        test_uuid.cc
        test_log_message.cc
        test_squitter_packets.cc
        test_transponder_packet.cc
        test_uat_uplink_utils.cc
        test_websocket_frame_writer.cc
        test_unit_conversions.cc
        test_pfb_queue_thread_safety.cc
        test_mode_s_soft_demod.cc
        ${CMAKE_SOURCE_DIR}/application/mode_s_soft_demod.cc
        test_r1090_rssi.cc
        test_tl_learner.cc
        test_esp32_module.cc
        ${CMAKE_SOURCE_DIR}/application/tl_learner.cc
    )

    target_include_directories(${_test_tgt} PRIVATE
        ${ADSBEE_COMMON_DIR}
        ${ADSBEE_MODULES_DIR}/googletest
        ${ADSBEE_MODULES_DIR}/cppAT/settings # use default settings for testing
        ${ADSBEE_MODULES_DIR}/cppAT/src
        ${CMAKE_SOURCE_DIR}/application/peripherals/gnss
        ${CMAKE_SOURCE_DIR}/../esp/main/remote_id # ble_adv_watchdog.hh, ble_scan_watchdog.hh, remote_id_tx.hh
        ${CMAKE_SOURCE_DIR}/../esp/main/mlat_sync # esp32_clock_math.hh
        ${CMAKE_SOURCE_DIR}/application/peripherals # sync_pulse_service.hh
        ${CMAKE_SOURCE_DIR}/../esp/main/ble # gdl90_ble_stream.hh, ble_output_buffers.hh
        .
        mocks
    )
endforeach()

# Independent of the FPU, so in one binary. The PX4 EKF2 headers only for this test, so they cannot shadow others.
set(PX4_EKF2_DIR ${ADSBEE_MODULES_DIR}/px4-ekf2)
target_sources(host_test PRIVATE ${PX4_EKF2_DIR}/optimizations/test/test_predict_covariance_in_place.cc)
set_source_files_properties(${PX4_EKF2_DIR}/optimizations/test/test_predict_covariance_in_place.cc PROPERTIES
    INCLUDE_DIRECTORIES "${PX4_EKF2_DIR}/shim;${PX4_EKF2_DIR}/src/lib/matrix;${PX4_EKF2_DIR}/src/modules/ekf2/EKF/python")

add_subdirectory(uat)

# The ESP32's half of the RP2040 <-> ESP32 link, built with ON_ESP32 like the shipped image: a program of its own, since
# the same files are built differently above. esp32_link/esp_idf stands in for ESP-IDF's headers and comes first.
add_executable(esp32_link_test
    main.cc
    esp32_link/test_esp32_link.cc
    ${CMAKE_SOURCE_DIR}/../esp/main/peripherals/pico/pico.cpp
    ${ADSBEE_COMMON_DIR}/coprocessor/spi_coprocessor.cpp
    ${ADSBEE_COMMON_DIR}/utils/buffer_utils.cpp
)
target_compile_options(esp32_link_test PRIVATE -UON_HOST -DON_ESP32)
get_target_property(_host_test_include_dirs host_test INCLUDE_DIRECTORIES)
target_include_directories(esp32_link_test BEFORE PRIVATE
    esp32_link/esp_idf
    ${_host_test_include_dirs}
    ${CMAKE_SOURCE_DIR}/../esp/main/peripherals/pico
    ${CMAKE_SOURCE_DIR}/../esp/main
)
target_link_libraries(esp32_link_test PRIVATE libgtest Threads::Threads)

# The ESP32's live web connections, built with ON_ESP32 as above. esp32_web/esp_idf stands in for ESP-IDF's web server and
# sockets, the rest of ESP-IDF is esp32_link's.
add_executable(esp32_web_test
    main.cc
    esp32_web/test_websocket_server.cc
    ${CMAKE_SOURCE_DIR}/../esp/main/server/websocket_server.cpp
)
target_compile_options(esp32_web_test PRIVATE -UON_HOST -DON_ESP32)
target_include_directories(esp32_web_test BEFORE PRIVATE
    esp32_web/esp_idf
    esp32_link/esp_idf
    ${_host_test_include_dirs}
    ${CMAKE_SOURCE_DIR}/../esp/main/server
)
target_link_libraries(esp32_web_test PRIVATE libgtest Threads::Threads)

# Make test runnable with "make test".
enable_testing()

include(GoogleTest)
foreach(_test_tgt IN ITEMS host_test host_test_fpu esp32_link_test esp32_web_test)
    gtest_discover_tests(${_test_tgt}
        TEST_PREFIX "${_test_tgt}."
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
        PROPERTIES
            TIMEOUT 30
            DISCOVERY_TIMEOUT 10
    )
endforeach()