# The RP2040's half of the RP2040 <-> CC1312 link, built with ON_PICO like the shipped image: a program of its own, since the
# same files are built differently in host_test. pico_sdk stands in for the Pico SDK and for the parts of the application that
# cc1312.cc works with, and comes first.
add_executable(cc1312_link_test
    ../main.cc
    test_cc1312_link.cc
    ${CMAKE_SOURCE_DIR}/application/peripherals/cc1312/cc1312.cc
    ${ADSBEE_COMMON_DIR}/coprocessor/composite_array.cpp
    ${ADSBEE_COMMON_DIR}/coprocessor/spi_coprocessor.cpp
    ${ADSBEE_COMMON_DIR}/utils/buffer_utils.cpp
)
target_compile_options(cc1312_link_test PRIVATE -UON_HOST -DON_PICO)
get_target_property(_host_test_include_dirs host_test INCLUDE_DIRECTORIES)
target_include_directories(cc1312_link_test BEFORE PRIVATE
    pico_sdk
    ${_host_test_include_dirs}
    ${CMAKE_SOURCE_DIR}/application
    ${CMAKE_SOURCE_DIR}/application/peripherals/cc1312
)
target_link_libraries(cc1312_link_test PRIVATE libgtest Threads::Threads)

enable_testing()
include(GoogleTest)
gtest_discover_tests(cc1312_link_test
    TEST_PREFIX "cc1312_link_test."
    PROPERTIES
        TIMEOUT 30
        DISCOVERY_TIMEOUT 10
)
