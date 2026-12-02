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
        # ADSBee Winglet (one image for the 1090 family; winglet/winglet.hh): runs only if BoardIdentity::IsWinglet().
        "winglet"
        "winglet/peripherals"
        "winglet/peripherals/epd/epaper_display"
        "winglet/peripherals/epd/fonts"
        "winglet/peripherals/epd/fonts/pfont"
        "winglet/peripherals/epd/gui"
        "winglet/peripherals/epd/gui/screens"
        "winglet/peripherals/fusion"
        "winglet/peripherals/terrain"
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
        # ADSBee Winglet (one image for the 1090 family; winglet/winglet.hh): runs only if BoardIdentity::IsWinglet().
        "winglet"
        "winglet/peripherals"
        "winglet/peripherals/epd/epaper_display"
        "winglet/peripherals/epd/fonts"
        "winglet/peripherals/epd/fonts/pfont"
        "winglet/peripherals/epd/gui"
        "winglet/peripherals/epd/gui/screens"
        "winglet/peripherals/fusion"
        "winglet/peripherals/terrain"
    # EMBED_FILES keeps the file at its exact length, which is what the server sends. EMBED_TXTFILES would append a
    # NUL terminator that then reached the browser.
    EMBED_FILES
        "server/web/favicon.png"
    LDFRAGMENTS
        "winglet/linker.lf"  # ADSBee Winglet drivers' interrupt code in flash (see the file).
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

# ESP32 health monitor (esp32_health_monitor.cpp): its panic handler wrapper keeps a panic record in RTC memory for the
# RP2040 to read after the reset (the console is USB-Serial-JTAG, unread in the field).
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=esp_panic_handler")

# ADSBee Winglet UI: no fused multiply-add, so the device rounds exactly like the host parity harness
# (winglet/peripherals/epd/gui/tools/parity), which compares every pixel with the simulator.
file(GLOB WINGLET_UI_SRCS "winglet/peripherals/epd/gui/ui_*.cpp" "winglet/peripherals/epd/gui/screens/scr_*.cpp")
set_source_files_properties(${WINGLET_UI_SRCS} PROPERTIES COMPILE_OPTIONS "-ffp-contract=off")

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

message("PROJECT_SOURCE_DIR: ${PROJECT_SOURCE_DIR}")

# ESP32-S3 with PSRAM and the ROM flash driver: IDF's page-precise cache flush after flash writes
# (flash_cache_rom_fix.cpp, t-0532, t-0542 hook B). -u: pull the wrapper from libmain even though nothing in main refers to it.
if(CONFIG_SPI_FLASH_ROM_IMPL AND CONFIG_IDF_TARGET_ESP32S3)
    target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=memspi_host_flush_cache" "-Wl,-u,__wrap_memspi_host_flush_cache")
endif()
