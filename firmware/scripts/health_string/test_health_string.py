#!/usr/bin/env python3
"""The decoder reads the strings that the encoders of both products wrote (vectors.txt, vectors_1090.txt)."""
import os
import subprocess
import sys
import unittest

import health_string as hs

HERE = os.path.dirname(os.path.abspath(__file__))


def vectors(name="vectors.txt"):
    with open(os.path.join(HERE, name)) as file:
        lines = file.read().splitlines()
    for line in lines:
        name, string, *fields = line.split()
        yield name, string, {key: int(value) for key, value in (field.split("=") for field in fields)}


class Fields(unittest.TestCase):
    def near_step(self, want, got, scale=1):
        """Within half a step, or saturated."""
        if want >= 114688:
            self.assertGreaterEqual(got * scale, 114688)
        else:
            self.assertLessEqual(abs(want - got * scale), max(0.01, want * 0.125))

    def levels(self, want, got, keys):
        for key in keys:
            if want[key] == -32768:
                self.assertIsNone(got[key])
            else:
                self.assertLessEqual(abs(got[key] - max(-120, min(4, want[key]))), 1, key)

    def share(self, want, got):
        if want["valid_percent"] == 255:
            self.assertIsNone(got["valid_percent"])
        else:
            self.assertLessEqual(abs(got["valid_percent"] - want["valid_percent"]), 1)


class HealthString1421(Fields):
    def test_every_field_survives(self):
        for name, string, want in vectors():
            with self.subTest(name):
                kind, got = hs.decode(string)
                self.assertEqual(kind, "1")
                for key, most in dict(major=7, minor=31, patch=31, rc=31, receiver=4, boost=7, gain=15, gnss=3, reset=7,
                                      subg_mode=7).items():
                    self.assertEqual(got[key], min(want[key], most), key)
                self.assertEqual(got["flags"], want["flags"] & 63)
                self.assertEqual(got["list_full"], bool(want["list_full"]))
                self.assertLessEqual(abs(got["uptime_s"] - want["uptime_s"]), want["uptime_s"] * 0.005)
                for key, scale in dict(packets=10, extended_squitters=10, frames_lost=10, radio_restarts=1,
                                       output_dropped=10, subg_packets=10, with_position=1).items():
                    self.near_step(want[key], got[key], scale)
                if not want["list_full"]:
                    self.near_step(want["aircraft"], got["aircraft"])
                self.near_step(want["max_loop_us"] // 100, got["max_loop_ms"], 10)
                self.share(want, got)
                self.levels(want, got, ("strongest_dbm", "average_dbm", "noise_dbm"))
                for key in ("temperature_c", "receiver_start_temperature_c"):
                    self.assertLessEqual(abs(got[key] - max(-63, min(126, want[key]))), 1.5, key)
                supply = max(1600, min(4120, want["min_supply_mv"]))
                self.assertTrue(0 <= supply - got["min_supply_mv"] <= 40)
                self.assertTrue(hs.report(string))

    def verdicts(self, name):
        string = next(string for n, string, _ in vectors() if n == name)
        return [line for line in hs.report(string).split("\n") if line == "OK" or line.startswith("LOOK HERE")]

    def test_the_cases_are_told_apart(self):
        self.assertEqual(self.verdicts("healthy"), ["OK"])
        self.assertIn("Deaf", self.verdicts("deaf")[0])
        swamped = " ".join(self.verdicts("swamped"))
        for text in ("Swamped", "lost inside", "list is full", "calibrated at 21 C"):
            self.assertIn(text, swamped)
        self.assertIn("receiver is off", self.verdicts("off")[0])
        self.assertIn("released", self.verdicts("released")[0])
        self.assertIn("isn't receiving", self.verdicts("fault")[0])
        self.assertIn("Only noise", self.verdicts("noise")[0])
        garbled = " ".join(self.verdicts("garbled"))
        for text in ("Only 2% of what", "Swamped", "last start was: watchdog"):
            self.assertIn(text, garbled)
        interference = self.verdicts("interference")
        self.assertIn("Deaf", interference[0])
        self.assertIn("noise level is -78 dBm", interference[1])
        trouble = " ".join(self.verdicts("trouble"))
        for text in ("console is too slow", "supply dip", "supply is low", "calibrated", "stalled"):
            self.assertIn(text, trouble)


class HealthString1090(Fields):
    def test_every_field_survives(self):
        for name, string, want in vectors("vectors_1090.txt"):
            with self.subTest(name):
                kind, got = hs.decode(string)
                self.assertEqual(kind, "A")
                for key, most in dict(major=7, minor=31, patch=31, rc=31, board=7, start=7, receiver_on=1, learning=1,
                                      esp32=5, esp32_reset=7, wifi=3, ethernet=3, wifi_ap=1, network_time=1,
                                      remote_id_rx=3, remote_id_tx=3, bluetooth=3, subg=5, subg_mode=7,
                                      gnss=3).items():
                    self.assertEqual(got[key], min(want[key], most), key)
                self.assertEqual(got["revision"], chr(want["revision"]) if want["revision"] else "")
                for key, mask in dict(board_flags=7, time_flags=15, flags=63).items():
                    self.assertEqual(got[key], want[key] & mask, key)
                self.assertEqual(got["feeds"], [want["feed%d" % i] for i in range(10)])
                self.assertEqual(got["list_full"], bool(want["list_full"]))
                self.assertLessEqual(abs(got["uptime_s"] - want["uptime_s"]), want["uptime_s"] * 0.005)
                for key, scale in dict(valid_packets=10, extended_squitters=10, packet_losses=10, esp32_restarts=1,
                                       esp32_s=1, esp32_heap_kb=1, feed_messages_dropped=10, subg_restarts=1,
                                       subg_packets=10, with_position=1).items():
                    self.near_step(want[key], got[key], scale)
                self.near_step(want["comparator_permille"], got["comparator_percent"], 10)
                if not want["list_full"]:
                    self.near_step(want["aircraft"], got["aircraft"])
                self.share(want, got)
                self.levels(want, got, ("strongest_dbm", "average_dbm", "noise_dbm", "wifi_dbm"))
                self.assertLessEqual(abs(got["trigger_offset_mv"] - min(1575, want["trigger_offset_mv"])), 12.5)
                for key in ("core_0_percent", "core_1_percent"):
                    self.assertTrue(0 <= want[key] - got[key] <= 1, key)
                self.assertLessEqual(abs(got["temperature_c"] - max(-63, min(126, want["temperature_c"]))), 1.5)
                self.assertTrue(hs.report(string))

    def verdict(self, name):
        string = next(string for n, string, _ in vectors("vectors_1090.txt") if n == name)
        return [line for line in hs.report(string).split("\n") if line == "OK" or line.startswith("LOOK HERE")]

    def test_the_cases_are_told_apart(self):
        self.assertEqual(self.verdict("healthy"), ["OK"])
        for name, texts in dict(
                esp32_restarting=("restarted 960 times", "6 s ago (crash)", "No network", "not connected: 0, 1, 3."),
                deaf=("Deaf",),
                feeds_down=("signal is weak", "not connected: 1, 5.", "nothing sent: 6.", "drop messages: 3."),
                esp32_silent=("isn't answering (last answer 1 min ago)", "restarted 21 times"),
                esp32_never_answered=("ESP32 (network and web page) has not answered", "last start was: watchdog"),
                coprocessors_failed=("ESP32 (network and web page) didn't start", "sub-GHz radio (CC1312) didn't start"),
                bare=("receiver is off",),
                off=("Deaf",),
                busy=("queues run full", "at its limit", "list is full"),
                trouble=("No ADS-B messages", "trigger level is set high", "doesn't find its PSRAM", "short of memory",
                         "no IP address", "receive is paused", "transmit is on but not running", "CC1312) isn't answering",
                         "sub-GHz radio restarted", "started only 5 min ago (crash)", "hot")).items():
            lines = " ".join(self.verdict(name))
            for text in texts:
                self.assertIn(text, lines, name)

    def test_missing_hardware_is_no_fault(self):
        self.assertEqual(len(self.verdict("bare")), 1)
        self.assertEqual(len(self.verdict("off")), 1)


class Strings(unittest.TestCase):
    HEALTHY = [next(s for n, s, _ in vectors(file) if n == "healthy") for file in ("vectors.txt", "vectors_1090.txt")]

    def test_text_around_it(self):
        for string in self.HEALTHY:
            for text in ("HS=" + string, " HS=%s\r\n" % string, "2026-12-22 10:00 HS=" + string, string + "\n"):
                self.assertEqual(hs.decode(text), hs.decode(string))

    def test_a_damaged_string_is_refused(self):
        for string in self.HEALTHY:
            for i in range(1, len(string)):
                for c in hs.DIGITS:
                    if c != string[i]:
                        self.assertIn("Damaged", hs.report(string[:i] + c + string[i + 1:]))
            for text in (string[:-1], string + "0", string.lower(), "hello"):
                self.assertIn("CAN'T READ", hs.report(text))

    def test_a_newer_format_is_named(self):
        for string in self.HEALTHY:
            for newer in "2", "9", "B", "Z":
                self.assertIn("Newer format (%s)" % newer, hs.report("HS=" + newer + string[1:]))
                self.assertIn("Newer format (%s)" % newer, hs.report("HS=" + newer + string[1:] + "abc"))

    def test_command_line(self):
        string = next(vectors())[1]
        out = subprocess.run([sys.executable, os.path.join(HERE, "health_string.py")], input="HS=%s\n\n" % string,
                             capture_output=True, text=True, check=True).stdout
        self.assertEqual(out, hs.report(string) + "\n\n")


if __name__ == "__main__":
    unittest.main()
