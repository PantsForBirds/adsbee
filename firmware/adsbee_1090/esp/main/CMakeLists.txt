set(COMMON_DIR "../../../common")
set(MODULES_DIR "../../../modules")

idf_component_register(
    SRC_DIRS
        "."
        "${MODULES_DIR}/opendroneid-core-c/libopendroneid"  # Broadcast Remote ID decoder (opendroneid.c).
        "${COMMON_DIR}/adsb"
        "${COMMON_DIR}/auto_update"
        "${COMMON_DIR}/swarm"
        "${COMMON_DIR}/adsb/nasa_cpr"
        "${COMMON_DIR}/adsb/nasa_cpr/airborne"
        "${COMMON_DIR}/adsb/nasa_cpr/coarse"
        "${COMMON_DIR}/adsb/nasa_cpr/surface"
        "${COMMON_DIR}/adsb/nasa_cpr/intent"
        # "${COMMON_DIR}/comms" # Currently no src files in here.
        "${COMMON_DIR}/coprocessor"
        "${COMMON_DIR}/utils"
        "${COMMON_DIR}/utils/crc"
        "${COMMON_DIR}/utils/fec"
        "${COMMON_DIR}/utils/geo"
        "${COMMON_DIR}/comms"
        "${COMMON_DIR}/comms/asterix"
        "${COMMON_DIR}/comms/beast"
        "${COMMON_DIR}/comms/flarm_nmea"
        "${COMMON_DIR}/comms/gdl90"
        "${COMMON_DIR}/comms/json"
        "${COMMON_DIR}/comms/mavlink"
        "${COMMON_DIR}/comms/raw"
        "${COMMON_DIR}/settings"
        "auto_update"
        "ble"
        "comms"
        "swarm"
        "mlat_sync"
        "peripherals/pico"
        "remote_id"
        "server"
        "target_test"
        "winglet"
    INCLUDE_DIRS
        "."
        "${COMMON_DIR}"
        "${MODULES_DIR}/opendroneid-core-c/libopendroneid"  # opendroneid.h for Remote ID decode.
        "${COMMON_DIR}/adsb"
        "${COMMON_DIR}/auto_update"
        "${COMMON_DIR}/swarm"
        "${COMMON_DIR}/adsb/nasa_cpr"
        "${COMMON_DIR}/comms"
        "${COMMON_DIR}/comms/aircraftjson"
        "${COMMON_DIR}/comms/asterix"
        "${COMMON_DIR}/comms/beast"
        "${COMMON_DIR}/comms/csbee"
        "${COMMON_DIR}/comms/flarm_nmea"
        "${COMMON_DIR}/comms/gdl90"
        "${COMMON_DIR}/comms/json"
        "${COMMON_DIR}/comms/mavlink"
        "${COMMON_DIR}/comms/raw"
        "${COMMON_DIR}/comms/uat_uplink"
        "${COMMON_DIR}/coprocessor"
        "${COMMON_DIR}/utils"
        "${COMMON_DIR}/utils/crc"
        "${COMMON_DIR}/utils/fec"
        "${COMMON_DIR}/utils/geo"
        "${COMMON_DIR}/settings"
        "auto_update"
        "ble"
        "comms"
        "swarm"
        "mlat_sync"
        "peripherals/pico"
        "remote_id"
        "server"
        "target_test"
        "winglet"
    # EMBED_FILES keeps the file at its exact length, which is what the server sends. EMBED_TXTFILES would append a
    # NUL terminator that then reached the browser.
    EMBED_FILES
        "server/web/favicon.png"
)

# The other web files are embedded gzipped and sent that way. index.html carries style.css and its scripts inline
# (pack_web.py); the weather scripts stay separate because the page only loads them when weather is switched on.
idf_build_get_property(python PYTHON)
set(WEB_DIR "${CMAKE_CURRENT_SOURCE_DIR}/server/web")
file(GLOB WEB_INLINED CONFIGURE_DEPENDS "${WEB_DIR}/*.css" "${WEB_DIR}/*.js")
foreach(name index.html fisb.js fisb_stations.js)
    set(gz "${CMAKE_CURRENT_BINARY_DIR}/web/${name}.gz")
    set(depends "${WEB_DIR}/${name}" "${WEB_DIR}/../pack_web.py")
    if(name STREQUAL "index.html")
        list(APPEND depends ${WEB_INLINED})
    endif()
    add_custom_command(OUTPUT "${gz}"
        COMMAND ${CMAKE_COMMAND} -E make_directory "${CMAKE_CURRENT_BINARY_DIR}/web"
        COMMAND ${python} "${WEB_DIR}/../pack_web.py" "${WEB_DIR}/${name}" "${gz}"
        DEPENDS ${depends} VERBATIM)
    target_add_binary_data(${COMPONENT_LIB} "${gz}" BINARY DEPENDS "${gz}")
endforeach()

target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-packed-bitfield-compat)

# Drop the Open Drone ID library's printf/debug helpers (we only use the decode path). Saves flash and avoids stdio.
target_compile_definitions(${COMPONENT_LIB} PRIVATE ODID_DISABLE_PRINTF)

# Internal RAM diagnostics for memory tuning (see heap_diagnostics.hh): idf.py -DHEAP_DIAGNOSTICS=1 build
if(HEAP_DIAGNOSTICS)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE HEAP_DIAGNOSTICS)
endif()

# Bench builds of the automatic updater (auto_update/auto_update_manager.hh): another service address, a first check
# after N seconds, and a CA file named auto_update_test_ca.pem to trust instead of the certificate bundle.
#   idf.py -DAUTO_UPDATE_API_BASE=https://10.0.0.2:8443/api/fw/v1/ -DAUTO_UPDATE_FIRST_CHECK_S=60 \
#          -DAUTO_UPDATE_TEST_CA=/path/to/auto_update_test_ca.pem build
if(AUTO_UPDATE_API_BASE)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE AUTO_UPDATE_API_BASE="${AUTO_UPDATE_API_BASE}")
endif()
if(AUTO_UPDATE_FIRST_CHECK_S)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE AUTO_UPDATE_FIRST_CHECK_S=${AUTO_UPDATE_FIRST_CHECK_S})
endif()
if(AUTO_UPDATE_TEST_CA)
    target_add_binary_data(${COMPONENT_LIB} "${AUTO_UPDATE_TEST_CA}" TEXT)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE AUTO_UPDATE_TEST_CA)
endif()

# Power management is off, so light-sleep code in IRAM only wastes ~2 KB of internal RAM. ESP-IDF 5.5.0-5.5.2 force
# CONFIG_PM_SLP_IRAM_OPT on (skip those versions); 5.4.x, 5.5.3+ and 6.x keep the "is not set" in sdkconfig.
if(CONFIG_PM_SLP_IRAM_OPT AND NOT CONFIG_PM_ENABLE AND NOT CONFIG_ESP_SLEEP_POWER_DOWN_FLASH)
    message(WARNING "Light-sleep code is in IRAM with power management off: set CONFIG_PM_SLEEP_FUNC_IN_IRAM and "
                    "CONFIG_PM_SLP_IRAM_OPT to n in sdkconfig, or avoid ESP-IDF 5.5.0-5.5.2 (~2 KB internal RAM).")
endif()

message("PROJECT_SOURCE_DIR: ${PROJECT_SOURCE_DIR}")
# Link rom_flash_cache_fix.c's memspi_host_flush_cache() / spi_flash_check_and_flush_cache() in place of the ROM copies.
target_link_libraries(${COMPONENT_LIB} INTERFACE "-u spi_flash_check_and_flush_cache" "-u memspi_host_flush_cache")
# psram_alloc.cpp's mbedTLS allocator (CONFIG_MBEDTLS_CUSTOM_MEM_ALLOC), only referenced from the mbedtls component.
target_link_libraries(${COMPONENT_LIB} INTERFACE "-u esp_mbedtls_mem_calloc" "-u esp_mbedtls_mem_free")
