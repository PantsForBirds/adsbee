#!/usr/bin/env python3
"""Reads the health string of an ADSBee 1090 or 1421 (AT+HS?): health_string.py [string ...], or one per line on stdin.

Both Web Consoles (software/adsbee_1090_console and adsbee_1421_console) hold the same copy of it in their health string
block. All must read vectors.txt (1421) and vectors_1090.txt, which the firmware's own encoders write, the same way.
"""
import math
import re
import sys

DIGITS = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz-_"
# The first character is the format: the 1421 counts in digits, the 1090 in capital letters.
RECEIVERS = ["off", "released", "fault", "MODE_S", "DF17"]
RESET_CAUSES = ["power on", "reset pin", "supply dip", "unknown", "supply dip", "clock loss", "reboot command", "watchdog"]
SUBG_MODES = ["off", "UAT", "UAT without uplink", "ADS-L 868.2 MHz", "ADS-L 868.4 MHz"]
GNSS = ["off", "on, no time or position yet", "on, no fix", "fix"]
BOARDS = ["unknown board", "ADSBee 1090", "ADSBee 1090U", "ADSBee 1090U Indoor PoE Feeder", "ADSBee m1090",
          "ADSBee m1090 Eval Board", "GS3M PoE", "ADSBee Winglet"]
START_CAUSES = ["unknown", "power on", "reset pin", "reboot command or update", "watchdog", "crash", "crash of core 1"]
ESP32_RESETS = ["unknown", "power on or cut by the ADSBee", "by itself, as after new settings", "crash", "watchdog",
                "supply dip", "other"]
LINKS = ["off", "not connected", "connected, no IP address", "connected"]
SERVICES = ["off", "running", "paused, not enough memory", "on but not running"]
FEEDS = ["off", "not connected", "connected, nothing sent", "sending", "sending, some messages dropped"]
SUBG_MODES_1090 = ["UAT", "ADS-L 868.2 MHz", "ADS-L 868.4 MHz"]
PACKET_US = 133  # The LR2021 receives nothing else for this long after each packet starts.


class HealthStringError(ValueError):
    pass


def step_value(code, bits=3):
    """Middle of the range that a step code stands for."""
    if code < 1 << bits:
        return code
    shift = (code >> (bits - 1)) - 1
    return (code - (shift << (bits - 1)) << shift) + ((1 << shift) - 1) / 2


def crc6(digits):
    crc = 0x3F
    for digit in digits:
        crc ^= digit
        for _ in range(6):
            crc = (crc << 1 ^ 0x03) & 0x3F if crc & 0x20 else crc << 1
    return crc


def level(code):
    return None if code == 63 else code * 2 - 120


def share(code):
    return None if code == 63 else math.floor(code * 100 / 62 + 0.5)


def version(d):
    code = d[1] << 12 | d[2] << 6 | d[3]
    return {"major": code >> 15, "minor": code >> 10 & 31, "patch": code >> 5 & 31, "rc": code & 31}


def decode_1421(d):
    return {
        **version(d),
        "receiver": d[4] >> 3, "boost": d[4] & 7, "gain": d[5] >> 2, "gnss": d[5] & 3,
        "reset": d[6] >> 3, "subg_mode": d[6] & 7,
        "uptime_s": step_value(d[7] << 6 | d[8], 8),
        "packets": step_value(d[9]) / 10, "valid_percent": share(d[10]),
        "extended_squitters": step_value(d[11]) / 10,
        "strongest_dbm": level(d[12]), "average_dbm": level(d[13]), "noise_dbm": level(d[14]),
        "frames_lost": step_value(d[15]) / 10, "radio_restarts": step_value(d[16]), "flags": d[17],
        "aircraft": 400 if d[18] == 63 else step_value(d[18]), "list_full": d[18] == 63, "with_position": step_value(d[19]),
        "output_dropped": step_value(d[20]) / 10, "subg_packets": step_value(d[21]) / 10,
        "max_loop_ms": step_value(d[22]) / 10,
        "temperature_c": d[23] * 3 - 63, "receiver_start_temperature_c": d[24] * 3 - 63, "min_supply_mv": d[25] * 40 + 1600,
    }


def decode_1090(d):
    revision = (d[4] & 3) << 3 | d[5] >> 3
    feeds = d[26] << 18 | d[27] << 12 | d[28] << 6 | d[29]
    return {
        **version(d),
        "board": d[4] >> 2, "revision": chr(64 + revision) if revision else "", "board_flags": d[5] & 7,
        "start": d[6] >> 3, "receiver_on": d[6] >> 2 & 1, "learning": d[6] >> 1 & 1,
        "uptime_s": step_value(d[7] << 6 | d[8], 8),
        "valid_packets": step_value(d[9]) / 10, "valid_percent": share(d[10]),
        "extended_squitters": step_value(d[11]) / 10,
        "strongest_dbm": level(d[12]), "average_dbm": level(d[13]), "noise_dbm": level(d[14]),
        "trigger_offset_mv": d[15] * 25, "comparator_percent": step_value(d[16]) / 10,
        "packet_losses": step_value(d[17]) / 10, "core_0_percent": d[18] * 2, "core_1_percent": d[19] * 2,
        "esp32": d[20] >> 3, "esp32_reset": d[20] & 7, "esp32_restarts": step_value(d[21]),
        "esp32_s": step_value(d[22]), "esp32_heap_kb": step_value(d[23]),
        "wifi": d[24] >> 4, "ethernet": d[24] >> 2 & 3, "wifi_ap": d[24] >> 1 & 1, "network_time": d[24] & 1,
        "wifi_dbm": level(d[25]),
        "feeds": [feeds // 5 ** i % 5 for i in range(10)],
        "feed_messages_dropped": step_value(d[30]) / 10,
        "remote_id_rx": d[31] >> 4, "remote_id_tx": d[31] >> 2 & 3, "bluetooth": d[31] & 3,
        "subg": d[32] >> 3, "subg_mode": d[32] & 7, "subg_restarts": step_value(d[33]),
        "subg_packets": step_value(d[34]) / 10,
        "gnss": d[35] >> 4, "time_flags": d[35] & 15,
        "aircraft": 400 if d[36] == 63 else step_value(d[36]), "list_full": d[36] == 63,
        "with_position": step_value(d[37]), "flags": d[38], "temperature_c": d[39] * 3 - 63,
    }


def valid_1090(d):
    return d[4] >> 2 < len(BOARDS) and d[6] >> 3 < len(START_CAUSES) and d[20] >> 3 < 6 and d[32] >> 3 < 6


def decode(text):
    """(format character, fields) of one string, with or without "HS=". Raises HealthStringError if it can't be read."""
    match = re.search(r"(?:^|HS=|\s)([0-9A-Za-z_-]{20,})\s*$", text)
    if not match:
        raise HealthStringError("Not a health string.")
    string = match[1]
    if string[0] not in FORMATS:
        newest = "1" if string[0].isdigit() else "A"
        if re.match("[0-9A-Z]", string[0]) and string[0] > newest:
            raise HealthStringError("Newer format (%s): get the current decoder." % string[0])
        raise HealthStringError("Unknown format (%s)." % string[0])
    length, fields, valid = FORMATS[string[0]][:3]
    digits = [DIGITS.index(c) for c in string]
    if len(string) != length:
        raise HealthStringError("Damaged: expected %d characters, got %d." % (length, len(string)))
    if crc6(digits[:-1]) != digits[-1] or not valid(digits):
        raise HealthStringError("Damaged: the check character doesn't match.")
    return string[0], fields(digits)


def number(value):
    """Two digits are as good as the steps are."""
    if value < 10:
        return "%g" % (math.floor(value * 10 + 0.5) / 10)
    unit = 10 ** (len(str(int(value))) - 2)
    return format(math.floor(value / unit + 0.5) * unit, ",")


def duration(seconds):
    minutes = math.floor(seconds / 60)
    if minutes < 1:
        return "%d s" % seconds
    if minutes < 60:
        return "%d min" % minutes
    if minutes < 48 * 60:
        return "%d h %d min" % (minutes // 60, minutes % 60)
    return "%d days %d h" % (minutes // 1440, minutes % 1440 // 60)


def dbm(value):
    return "none" if value is None else "%d dBm" % value


def firmware(h):
    return "Firmware %d.%d.%d%s" % (h["major"], h["minor"], h["patch"], "-rc%d" % h["rc"] if h["rc"] else "")


def explain_1421(h):
    """(things to look at, sentences)"""
    look = []
    receiving = h["receiver"] >= 3
    busy = min(99, math.floor(h["packets"] * PACKET_US / 10000 + 0.5))
    if h["receiver"] == 0:
        look.append("The 1090 MHz receiver is off (AT+RX_ENABLE).")
    elif h["receiver"] == 1:
        look.append("The 1090 MHz radio is released to another host (AT+LR_ENABLE or SYNC).")
    elif h["receiver"] == 2:
        look.append("The 1090 MHz radio isn't receiving. The module keeps restarting it.")
    elif h["packets"] < 1:
        look.append("Deaf: almost nothing received. Check the antenna and the gain.")
    elif h["extended_squitters"] == 0 and h["valid_percent"] <= 10:
        look.append("Only noise received, no aircraft. Check the antenna and the gain.")
    elif h["valid_percent"] <= 10:
        look.append("Only %d%% of what the receiver picks up is valid." % h["valid_percent"])
    if receiving and h["noise_dbm"] is not None and h["noise_dbm"] >= -85 and not 0 < h["gain"] < 10:
        look.append("Interference: the noise level is %d dBm, normally about -100 dBm." % h["noise_dbm"])
    if receiving and busy >= 35:
        look.append("Swamped: the receiver is busy about %d%% of the time and misses messages." % busy)
    if h["frames_lost"] > 0:
        look.append("Packets are being lost inside the module.")
    if receiving and 0 < h["gain"] < 10:
        look.append("The gain is set low (%d). AUTO or 13 receives more." % h["gain"])
    if h["list_full"]:
        look.append("The aircraft list is full, so aircraft are dropped."
                    + (" AT+R1090_PREAMBLE=DF17 keeps it to aircraft with ADS-B." if h["receiver"] == 3 else ""))
    if h["output_dropped"] > 0:
        look.append("The console is too slow for the output: raise AT+BAUD_RATE or choose a smaller protocol.")
    if h["flags"] & 8:
        look.append("The 1090 MHz radio restarted in the last minute.")
    if h["uptime_s"] < 600:
        look.append("The module started only %s ago (%s)." % (duration(h["uptime_s"]), RESET_CAUSES[h["reset"]]))
    elif h["reset"] in (2, 4, 5, 7):
        look.append("The cause of the last start was: %s." % RESET_CAUSES[h["reset"]])
    if receiving and abs(h["temperature_c"] - h["receiver_start_temperature_c"]) >= 30:
        look.append("The radio last calibrated at %d C and it is now %d C: send AT+LR_ENABLE=0, then AT+LR_ENABLE=1."
                    % (h["receiver_start_temperature_c"], h["temperature_c"]))
    if h["min_supply_mv"] < 1900:
        look.append("The supply is low.")
    if h["max_loop_ms"] >= 50:
        look.append("The module stalled for %s ms." % number(h["max_loop_ms"]))

    lines = ["%s, running for %s, last start: %s." % (firmware(h), duration(h["uptime_s"]), RESET_CAUSES[h["reset"]])]
    if receiving:
        lines.append("1090 MHz: %s, gain %s, boost %d." % (RECEIVERS[h["receiver"]], h["gain"] or "AUTO", h["boost"]))
        lines.append("Received per second: %s packets%s, %s ADS-B messages. Busy %d%% of the time." % (
            number(h["packets"]), "" if h["valid_percent"] is None else " (%d%% valid)" % h["valid_percent"],
            number(h["extended_squitters"]), busy))
        lines.append("Levels: strongest %s, average %s, noise %s." % (
            dbm(h["strongest_dbm"]), dbm(h["average_dbm"]), dbm(h["noise_dbm"])))
    else:
        lines.append("1090 MHz: %s." % RECEIVERS[h["receiver"]])
    lines.append("Aircraft: %s, %s with a position.%s" % (
        "list full (400)" if h["list_full"] else number(h["aircraft"]), number(h["with_position"]),
        " The list was full before." if h["flags"] & 2 and not h["list_full"] else ""))
    subg = SUBG_MODES[h["subg_mode"]] if h["subg_mode"] < len(SUBG_MODES) else "mode %d" % h["subg_mode"]
    lines.append("Sub-GHz: %s%s.%s" % (subg, ", %s packets per second" % number(h["subg_packets"]) if h["subg_mode"] else "",
                                       " It has restarted." if h["flags"] & 16 else ""))
    lines.append("Since the start: %s radio restarts, packets lost: %s, output dropped: %s." % (
        number(h["radio_restarts"]), "yes" if h["flags"] & 1 else "no", "yes" if h["flags"] & 4 else "no"))
    lines.append("Chip %d C (%d C when the radio last calibrated), lowest supply %.2f V, longest pause %s ms, GNSS %s." % (
        h["temperature_c"], h["receiver_start_temperature_c"], h["min_supply_mv"] / 1000, number(h["max_loop_ms"]),
        GNSS[h["gnss"]]))
    return look, lines


def coprocessor(name, state, seconds):
    """What is wrong with it, or None."""
    if state == 2:
        return "The %s didn't start, so it is turned off until the next restart." % name
    if state == 3:
        return "The %s has not answered since the ADSBee started." % name
    if state == 4:
        return "The %s isn't answering%s." % (name, " (last answer %s ago)" % duration(seconds) if seconds else "")
    return None


def feed_numbers(h, state):
    """The feeds in this state, numbered as in AT+FEED."""
    return ", ".join(str(i) for i, feed in enumerate(h["feeds"]) if feed == state)


def explain_1090(h):
    """(things to look at, sentences)"""
    look = []
    esp32_up = h["esp32"] == 5
    receiving = h["valid_packets"] > 0
    if not h["receiver_on"]:
        look.append("The 1090 MHz receiver is off (AT+RX_ENABLE).")
    elif not receiving:
        look.append("Deaf: no valid packets on 1090 MHz. Check the antenna.")
    elif h["extended_squitters"] == 0:
        look.append("No ADS-B messages, only other packets. Check the antenna.")
    if h["receiver_on"] and h["trigger_offset_mv"] > 900:
        look.append("The trigger level is set high (%d mV): weak aircraft are missed. See AT+TL_OFFSET."
                    % h["trigger_offset_mv"])
    if h["packet_losses"] > 0:
        look.append("Packets are being lost inside the receiver: its queues run full.")
    if h["core_0_percent"] >= 90 or h["core_1_percent"] >= 90:
        look.append("The processor is at its limit (%d%% and %d%%)." % (h["core_0_percent"], h["core_1_percent"]))
    if h["list_full"]:
        look.append("The aircraft list is full, so aircraft are dropped.")
    problem = coprocessor("ESP32 (network and web page)", h["esp32"], h["esp32_s"])
    if problem:
        look.append(problem)
    if h["esp32"] > 1 and h["esp32_restarts"] >= 3 or (h["esp32_restarts"] > 0 and esp32_up and h["esp32_s"] < 600):
        look.append("ESP32 restarts since the ADSBee started: %s%s." % (
            number(math.floor(h["esp32_restarts"])),
            ", last %s ago (%s)" % (duration(h["esp32_s"]), ESP32_RESETS[h["esp32_reset"]]) if esp32_up else ""))
    if h["board_flags"] & 2:
        look.append("The ESP32 doesn't find its PSRAM (extra memory), which this board has.")
    if esp32_up:
        if 0 < h["esp32_heap_kb"] < 30:
            look.append("The ESP32 is short of memory: down to %s kB." % number(h["esp32_heap_kb"]))
        online = h["wifi"] == 3 or h["ethernet"] == 3
        if (h["wifi"] or h["ethernet"]) and not online:
            look.append("No network: Wi-Fi %s, Ethernet %s." % (LINKS[h["wifi"]], LINKS[h["ethernet"]]))
        if h["wifi"] == 3 and h["wifi_dbm"] is not None and h["wifi_dbm"] <= -80:
            look.append("The Wi-Fi signal is weak (%d dBm)." % h["wifi_dbm"])
        if 1 in h["feeds"]:
            look.append("Feeds not connected: %s." % feed_numbers(h, 1))
        if receiving and 2 in h["feeds"]:
            look.append("Feeds connected, but nothing sent: %s." % feed_numbers(h, 2))
        if 4 in h["feeds"]:
            look.append("Feeds that drop messages: %s. The network is too slow, or the ESP32 is short of memory."
                        % feed_numbers(h, 4))
        for name, service in (("Remote ID receive", h["remote_id_rx"]), ("Remote ID transmit", h["remote_id_tx"]),
                              ("Bluetooth output", h["bluetooth"])):
            if service >= 2:
                look.append("%s is %s." % (name, SERVICES[service]))
    problem = coprocessor("sub-GHz radio (CC1312)", h["subg"], 0)
    if problem:
        look.append(problem)
    if h["flags"] & 16:
        look.append("The sub-GHz radio restarted in the last minute.")
    if h["uptime_s"] < 600:
        look.append("The ADSBee started only %s ago (%s)." % (duration(h["uptime_s"]), START_CAUSES[h["start"]]))
    elif h["start"] >= 4:
        look.append("The cause of the last start was: %s." % START_CAUSES[h["start"]])
    if h["temperature_c"] >= 75:
        look.append("The chip is hot (%d C)." % h["temperature_c"])

    lines = ["%s%s%s. %s, running for %s, last start: %s.%s" % (
        BOARDS[h["board"]], " rev " + h["revision"] if h["revision"] else "",
        " with PSRAM" if h["board_flags"] & 1 else "", firmware(h), duration(h["uptime_s"]), START_CAUSES[h["start"]],
        " It crashed since power-on." if h["flags"] & 32 else "")]
    if h["receiver_on"]:
        lines.append("Received on 1090 MHz per second: %s valid packets%s, %s ADS-B messages." % (
            number(h["valid_packets"]),
            "" if h["valid_percent"] is None else " (%d%% of those that looked like one)" % h["valid_percent"],
            number(h["extended_squitters"])))
        lines.append("Levels: strongest %s, average %s, noise %s. Trigger %d mV above the noise%s, which passes it %s%% "
                     "of the time.%s" % (
                         dbm(h["strongest_dbm"]), dbm(h["average_dbm"]), dbm(h["noise_dbm"]), h["trigger_offset_mv"],
                         " (learning)" if h["learning"] else "", number(h["comparator_percent"]),
                         " Bias tee on." if h["board_flags"] & 4 else ""))
    else:
        lines.append("1090 MHz: off.")
    lines.append("Aircraft: %s, %s with a position.%s" % (
        "list full (400)" if h["list_full"] else number(h["aircraft"]), number(h["with_position"]),
        " The list was full before." if h["flags"] & 2 and not h["list_full"] else ""))
    if h["esp32"] < 2:
        lines.append("ESP32: %s." % ("not fitted" if h["esp32"] == 0 else "off"))
    else:
        lines.append("ESP32: %srestarts: %s, last start: %s, about %s kB of memory free at the lowest." % (
            "running for %s, " % ("more than 31 h" if h["esp32_s"] > 114688 else duration(h["esp32_s"])) if esp32_up else "",
            number(math.floor(h["esp32_restarts"])), ESP32_RESETS[h["esp32_reset"]], number(h["esp32_heap_kb"])))
        lines.append("%sWi-Fi %s%s, access point %s, Ethernet %s. Feeds: %s." % (
            "" if esp32_up else "Last known: ", LINKS[h["wifi"]],
            "" if h["wifi_dbm"] is None else " (%d dBm)" % h["wifi_dbm"], "on" if h["wifi_ap"] else "off",
            LINKS[h["ethernet"]], "; ".join(
                "%s %s" % (feed_numbers(h, state), FEEDS[state]) for state in range(1, 5) if state in h["feeds"]) or "none on"))
        lines.append("Remote ID receive %s, transmit %s. Bluetooth output %s." % (
            SERVICES[h["remote_id_rx"]], SERVICES[h["remote_id_tx"]], SERVICES[h["bluetooth"]]))
    if h["subg"] < 2:
        lines.append("Sub-GHz: %s." % ("not fitted" if h["subg"] == 0 else "off"))
    else:
        mode = SUBG_MODES_1090[h["subg_mode"]] if h["subg_mode"] < len(SUBG_MODES_1090) else "mode %d" % h["subg_mode"]
        lines.append("Sub-GHz: %s, %s packets per second, restarts: %s." % (
            mode, number(h["subg_packets"]), number(math.floor(h["subg_restarts"]))))
    in_step = [name for bit, name in ((8, "GNSS"), (4, "sub-GHz"), (2, "Remote ID")) if h["time_flags"] & bit]
    lines.append("GNSS %s. Receiver position %s. Clocks in step with 1090 MHz: %s. Network time: %s." % (
        GNSS[h["gnss"]], "known" if h["time_flags"] & 1 else "unknown", ", ".join(in_step) or "none",
        "yes" if h["network_time"] else "no"))
    lines.append("Processor load %d%% and %d%%, chip %d C. Since the start: packets lost: %s, serial output dropped: %s, "
                 "feed messages dropped: %s." % (
                     h["core_0_percent"], h["core_1_percent"], h["temperature_c"], *(
                         "yes" if h["flags"] & bit else "no" for bit in (1, 4, 8))))
    return look, lines


# Format character: length, fields, whether the fields are possible, explanation.
FORMATS = {
    "1": (27, decode_1421, lambda d: d[4] >> 3 < len(RECEIVERS), explain_1421),
    "A": (41, decode_1090, valid_1090, explain_1090),
}


def report(text):
    try:
        kind, fields = decode(text)
        look, lines = FORMATS[kind][3](fields)
    except HealthStringError as error:
        return "CAN'T READ: %s" % error
    return "\n".join((["LOOK HERE: " + item for item in look] or ["OK"]) + lines)


if __name__ == "__main__":
    for line in sys.argv[1:] or sys.stdin:
        if line.strip():
            print(report(line.strip()) + "\n")
