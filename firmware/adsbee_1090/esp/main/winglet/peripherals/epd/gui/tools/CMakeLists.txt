# ADSBee Winglet UI host tests, run by the ADSBee 1090 host tests (pico/host_test: make && ctest). The same tests as
# run_host_tests.sh: ui_input, key_injector, key_latency, epd_plan, ui_history, ui_scope, ui_settings, frame_sources, epd_loop, turn_gate; and, given a winglet-ui-sim checkout
# with data/ (cmake -DWINGLET_UI_SIM_DIR=<checkout>, needs node), the parity harness with the fit gate on states.json
# and states_worst.json. The parity harness is always built.

# Same flags as run_host_tests.sh, not the 1090 host tests' (-ftrapv etc.): the UI must round like the simulator.
set_property(DIRECTORY PROPERTY COMPILE_OPTIONS "")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(WINGLET_UI_FLAGS -O1 -Wall -Wno-unused-function -ffp-contract=off)

set(G ${CMAKE_CURRENT_SOURCE_DIR}/..)   # .../peripherals/epd/gui
set(E ${G}/..)                          # .../peripherals/epd
file(GLOB WINGLET_SCREENS ${G}/screens/scr_*.cpp)
file(GLOB WINGLET_PFONT ${E}/fonts/pfont/*.cpp)
set(WINGLET_UI ${G}/ui_model.cpp ${G}/ui_text.cpp ${G}/ui_draw.cpp ${G}/ui_shell.cpp ${G}/ui_scope.cpp
    ${WINGLET_SCREENS} ${G}/canvas.cpp ${G}/ui_primitives.cpp ${WINGLET_PFONT})
set(WINGLET_UI_INC ${G}/../../../../../../../common/coprocessor ${CMAKE_CURRENT_SOURCE_DIR}/parity/stubs ${G} ${G}/screens ${E}/fonts ${E}/fonts/pfont)

function(winglet_ui_test name)
    add_executable(winglet_${name} ${ARGN})
    target_compile_options(winglet_${name} PRIVATE ${WINGLET_UI_FLAGS})
    target_include_directories(winglet_${name} PRIVATE ${WINGLET_UI_INC})
    add_test(NAME winglet_ui.${name} COMMAND winglet_${name})
    set_tests_properties(winglet_ui.${name} PROPERTIES TIMEOUT 120)
endfunction()

winglet_ui_test(ui_input test_ui_input.cpp)
winglet_ui_test(key_injector test_key_injector.cpp)  # t-0589: KEY/KEYS injector, key source counters
winglet_ui_test(key_latency test_key_latency.cpp)
winglet_ui_test(epd_plan test_epd_plan.cpp)
target_include_directories(winglet_epd_plan PRIVATE ${E}/epaper_display)
winglet_ui_test(ui_history test_ui_history.cpp ${G}/ui_model.cpp)
winglet_ui_test(ui_scope test_ui_scope.cpp ${WINGLET_UI})
winglet_ui_test(ui_settings test_ui_settings.cpp ${G}/ui_settings_store.cpp ${WINGLET_UI})
winglet_ui_test(frame_sources test_frame_sources.cpp ${G}/ui_model.cpp)
winglet_ui_test(epd_loop test_epd_loop.cpp ${WINGLET_UI})  # t-0580: the app loop's e-paper step (epd_loop.hh)
winglet_ui_test(turn_gate test_turn_gate.cpp)  # t-0579: AHRS unaided-turn validity rule (../../../unaided_turn_gate.hh)

add_executable(winglet_parity parity/parity.cpp ${G}/ui_settings_store.cpp ${WINGLET_UI})
target_compile_options(winglet_parity PRIVATE ${WINGLET_UI_FLAGS} -g)
target_include_directories(winglet_parity PRIVATE ${WINGLET_UI_INC})

set(WINGLET_UI_SIM_DIR "" CACHE PATH "winglet-ui-sim checkout with data/: also run the parity harness and fit gate")
if(WINGLET_UI_SIM_DIR)
    set(W ${CMAKE_CURRENT_BINARY_DIR})
    add_test(NAME winglet_ui.parity_fixtures
        COMMAND sh -c "rm -rf '${W}/fixtures' '${W}/fixtures_worst' && node tools/parity/export_fixtures.mjs '${W}/fixtures' && node tools/parity/export_fixtures.mjs tools/parity/states_worst.json '${W}/fixtures_worst'"
        WORKING_DIRECTORY ${WINGLET_UI_SIM_DIR})
    set_tests_properties(winglet_ui.parity_fixtures PROPERTIES FIXTURES_SETUP winglet_parity_fixtures TIMEOUT 600)
    add_test(NAME winglet_ui.parity COMMAND sh -c "mkdir -p '${W}/out' && '$<TARGET_FILE:winglet_parity>' --fit-gate '${W}/fixtures' '${W}/out'")
    add_test(NAME winglet_ui.parity_worst COMMAND sh -c "mkdir -p '${W}/out_worst' && '$<TARGET_FILE:winglet_parity>' --fit-gate '${W}/fixtures_worst' '${W}/out_worst'")
    set_tests_properties(winglet_ui.parity winglet_ui.parity_worst PROPERTIES FIXTURES_REQUIRED winglet_parity_fixtures TIMEOUT 600)
endif()
