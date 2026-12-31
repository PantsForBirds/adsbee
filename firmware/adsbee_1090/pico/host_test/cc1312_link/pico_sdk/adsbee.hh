#pragma once

#include "bsp.hh"
#include "composite_array.hh"
#include "data_structures.hh"
#include "spi_coprocessor.hh"
#include "sync_pulse_service.hh"

// The parts of ADSBee that CC1312::Update() works with.
class ADSBee {
   public:
    struct Dictionary {
        void RecordADSLMetrics(uint32_t, uint32_t) {}
        void RecordSubGHzMetrics(uint32_t, uint32_t, uint32_t, uint32_t) {}
    };

    explicit ADSBee(SPICoprocessorSlaveInterface& cc1312) : subg_radio({.interface = cc1312, .tag_str = "CC1312"}) {}

    SPICoprocessor subg_radio;
    SyncPulseService sync_pulse_service;
    Dictionary aircraft_dictionary;
    PFBQueue<RawSubGHzPacket> raw_sub_ghz_packet_queue = PFBQueue<RawSubGHzPacket>({.buf_len_num_elements = 4});
    PFBQueue<RawUATUplinkPacket> raw_uat_uplink_packet_queue =
        PFBQueue<RawUATUplinkPacket>({.buf_len_num_elements = 4});
};

extern ADSBee adsbee;
