#!/usr/bin/env python3
"""Reads the receiver health string of the ADSBee 1421 (AT+HS?): health_string.py [string ...], or one per line on stdin.

The console's copy is the health string block of software/adsbee_1421_console/adsbee_1421_console.html. Both must read
vectors.txt, which the firmware's own encoder writes, the same way.
"""
import math
import re
import sys

DIGITS = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz-_"
FORMAT = 1
LENGTH = 27
RECEIVERS = ["off", "released", "fault", "MODE_S", "DF17"]
RESET_CAUSES = ["power on", "reset pin", "supply dip", "unknown", "supply dip", "clock loss", "reboot command", "watchdog"]
SUBG_MODES = ["off", "UAT", "UAT without uplink", "ADS-L 868.2 MHz", "ADS-L 868.4 MHz"]
GNSS = ["off", "on, no time or position yet", "on, no fix", "fix"]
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


def decode(text):
    """The fields of one string, with or without its "HS=". Raises HealthStringError if it can't be read."""
    match = re.search(r"(?:^|HS=|\s)([0-9A-Za-z_-]{%d,})\s*$" % LENGTH, text)
    if not match:
        raise HealthStringError("Not a health string: expected %d characters." % LENGTH)
    string = match[1]
    if string[0] != str(FORMAT):
        if string[0].isdigit() and int(string[0]) > FORMAT:
            raise HealthStringError("Newer format (%s): get the current decoder." % string[0])
        raise HealthStringError("Unknown format (%s)." % string[0])
    digits = [DIGITS.index(c) for c in string]
    if len(string) != LENGTH or crc6(digits[:-1]) != digits[-1] or digits[4] >> 3 >= len(RECEIVERS):
        raise HealthStringError("Damaged: the check character doesn't match.")
    d = digits
    level = lambda code: None if code == 63 else code * 2 - 120
    version = d[1] << 12 | d[2] << 6 | d[3]
    return {
        "major": version >> 15, "minor": version >> 10 & 31, "patch": version >> 5 & 31, "rc": version & 31,
        "receiver": d[4] >> 3, "boost": d[4] & 7, "gain": d[5] >> 2, "gnss": d[5] & 3,
        "reset": d[6] >> 3, "subg_mode": d[6] & 7,
        "uptime_s": step_value(d[7] << 6 | d[8], 8),
        "packets": step_value(d[9]) / 10, "valid_percent": None if d[10] == 63 else math.floor(d[10] * 100 / 62 + 0.5),
        "extended_squitters": step_value(d[11]) / 10,
        "strongest_dbm": level(d[12]), "average_dbm": level(d[13]), "noise_dbm": level(d[14]),
        "frames_lost": step_value(d[15]) / 10, "radio_restarts": step_value(d[16]), "flags": d[17],
        "aircraft": 400 if d[18] == 63 else step_value(d[18]), "list_full": d[18] == 63, "with_position": step_value(d[19]),
        "output_dropped": step_value(d[20]) / 10, "subg_packets": step_value(d[21]) / 10,
        "max_loop_ms": step_value(d[22]) / 10,
        "temperature_c": d[23] * 3 - 63, "receiver_start_temperature_c": d[24] * 3 - 63, "min_supply_mv": d[25] * 40 + 1600,
    }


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


def explain(h):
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

    lines = ["Firmware %d.%d.%d%s, running for %s, last start: %s." % (
        h["major"], h["minor"], h["patch"], "-rc%d" % h["rc"] if h["rc"] else "", duration(h["uptime_s"]),
        RESET_CAUSES[h["reset"]])]
    if receiving:
        lines.append("1090 MHz: %s, gain %s, boost %d." % (RECEIVERS[h["receiver"]], h["gain"] or "AUTO", h["boost"]))
        lines.append("Received per second: %s packets%s, %s ADS-B messages. Busy %d%% of the time." % (
            number(h["packets"]), "" if h["valid_percent"] is None else " (%d%% valid)" % h["valid_percent"],
            number(h["extended_squitters"]), busy))
        level = lambda dbm: "none" if dbm is None else "%d dBm" % dbm
        lines.append("Levels: strongest %s, average %s, noise %s." % (
            level(h["strongest_dbm"]), level(h["average_dbm"]), level(h["noise_dbm"])))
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


def report(text):
    try:
        look, lines = explain(decode(text))
    except HealthStringError as error:
        return "CAN'T READ: %s" % error
    return "\n".join((["LOOK HERE: " + item for item in look] or ["OK"]) + lines)


if __name__ == "__main__":
    for line in sys.argv[1:] or sys.stdin:
        if line.strip():
            print(report(line.strip()) + "\n")
