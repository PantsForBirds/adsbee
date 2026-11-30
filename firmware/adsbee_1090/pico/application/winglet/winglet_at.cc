// ADSBee Winglet: AT+WINGLET_TEST, forwarded to the ESP32, which runs the self-test (winglet/peripherals/
// winglet_self_test.cpp in the ESP32 application). Rejected on any other board.
#include <cstring>

#include "comms.hh"
#include "object_dictionary.hh"
#include "settings.hh"
#include "spi_coprocessor.hh"

CPP_AT_CALLBACK(CommsManager::ATWingletTestCallback) {
    SettingsManager::DeviceInfo device_info;
    if (!SettingsManager::GetDeviceInfo(device_info) ||
        device_info.GetPartNumber() != SettingsManager::DeviceInfo::kPNADSBeeWinglet) {
        CPP_AT_ERROR("Not an ADSBee Winglet.");
    }
    if (op != '=' && op != '\0') {
        CPP_AT_ERROR("Use AT+WINGLET_TEST=<test>[,<args>]; AT+WINGLET_TEST=HELP lists the tests.");
    }
    if (!esp32.IsEnabled()) {
        CPP_AT_ERROR("ESP32 is not enabled.");
    }
    // Forward the arguments as one comma-separated string; the ESP32 parses and runs the test.
    ObjectDictionary::WingletTestRequest request;
    size_t len = 0;
    for (uint16_t i = 0; i < num_args; i++) {
        if (len + args[i].size() + 1 > ObjectDictionary::WingletTestRequest::kCommandMaxLen) {
            CPP_AT_ERROR("Test command too long.");
        }
        if (i > 0) request.command[len++] = ',';
        memcpy(request.command + len, args[i].data(), args[i].size());
        len += args[i].size();
    }
    request.command[len] = '\0';
    if (!esp32.Write(ObjectDictionary::Address::kAddrWingletTest, request, true)) {
        CPP_AT_ERROR("Failed to send test to ESP32.");
    }
    CPP_AT_PRINTF("Sent '%s' to the ESP32; results follow in the console.\r\n", request.command);
    CPP_AT_SUCCESS();
}
