#pragma once

#include "adsl_packet.hh"
#include "mode_s_packet.hh"
#include "stdint.h"
#include "uat_packet.hh"

static const uint16_t kRawModeSFrameMaxNumChars = RawModeSPacket::kExtendedSquitterPacketLenBytes * 2 + 50;
static const uint16_t kRawUATADSBFrameMaxNumChars = RawSubGHzPacket::kMaxPacketNumBytes * 2 + 50;
static const uint16_t kRawUATUplinkFrameMaxNumChars = RawUATUplinkPacket::kUplinkMessageNumBytes * 2 + 50;

uint16_t BuildRawModeSFrame(const RawModeSPacket& packet, char* raw_frame_buf);
uint16_t BuildRawUATADSBFrame(const RawSubGHzPacket& packet, char* raw_frame_buf);
uint16_t BuildRawUATUplinkFrame(const RawUATUplinkPacket& packet, char* raw_frame_buf);
static const uint16_t kRawADSLFrameMaxNumChars = RawADSLPacket::kMaxPacketLenBytes * 2 + 50;
// "#ADL*<length byte .. CRC hex>;(<rssi dBm>,<repaired chips>,<channel 0=868.2 1=868.4>,<timestamp>)", timestamp in
// 48 MHz MLAT counts like #MDS* and #UAT* lines.
uint16_t BuildRawADSLFrame(const RawADSLPacket& packet, char* raw_frame_buf);
static_assert(kRawADSLFrameMaxNumChars <= kRawUATADSBFrameMaxNumChars, "ADS-L lines share the UAT ADS-B line budget.");
// Whether a packet from the shared short sub-GHz queues and section was received as is: contacts have no raw line.
inline bool SubGHzPacketHasRawFrame(const RawSubGHzPacket& packet) {
    return packet.protocol == RawSubGHzPacket::kProtocolUATADSB || packet.protocol == RawSubGHzPacket::kProtocolADSL;
}
// A UAT ADS-B or an ADS-L line, by packet.protocol. 0 for any other packet.
uint16_t BuildRawSubGHzFrame(const RawSubGHzPacket& packet, char* raw_frame_buf);
