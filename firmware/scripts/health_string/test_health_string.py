#!/usr/bin/env python3
"""The decoder reads the strings that the firmware's encoder wrote (vectors.txt)."""
import os
import subprocess
import sys
import unittest

import health_string as hs

HERE = os.path.dirname(os.path.abspath(__file__))


def vectors():
    with open(os.path.join(HERE, "vectors.txt")) as file:
        lines = file.read().splitlines()
    for line in lines:
        name, string, *fields = line.split()
        yield name, string, {key: int(value) for key, value in (field.split("=") for field in fields)}


class HealthString(unittest.TestCase):
    def near_step(self, want, got, scale=1):
        """Within half a step, or saturated."""
        if want >= 114688:
            self.assertGreaterEqual(got * scale, 114688)
        else:
            self.assertLessEqual(abs(want - got * scale), max(0.01, want * 0.125))

    def test_every_field_survives(self):
        for name, string, want in vectors():
            with self.subTest(name):
                got = hs.decode(string)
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
                if want["valid_percent"] == 255:
                    self.assertIsNone(got["valid_percent"])
                else:
                    self.assertLessEqual(abs(got["valid_percent"] - want["valid_percent"]), 1)
                for key in ("strongest_dbm", "average_dbm", "noise_dbm"):
                    if want[key] == -32768:
                        self.assertIsNone(got[key])
                    else:
                        self.assertLessEqual(abs(got[key] - max(-120, min(4, want[key]))), 1, key)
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

    def test_text_around_it(self):
        string = next(vectors())[1]
        for text in ("HS=" + string, " HS=%s\r\n" % string, "2026-12-22 10:00 HS=" + string, string + "\n"):
            self.assertEqual(hs.decode(text), hs.decode(string))

    def test_a_damaged_string_is_refused(self):
        string = [s for n, s, _ in vectors() if n == "healthy"][0]
        for i in range(1, len(string)):
            for c in hs.DIGITS:
                if c != string[i]:
                    self.assertIn("Damaged", hs.report(string[:i] + c + string[i + 1:]))
        self.assertIn("CAN'T READ", hs.report(string[:-1]))
        self.assertIn("CAN'T READ", hs.report(string.lower()))

    def test_a_newer_format_is_named(self):
        string = [s for n, s, _ in vectors() if n == "healthy"][0]
        self.assertIn("Newer format (2)", hs.report("HS=2" + string[1:]))
        self.assertIn("Newer format (2)", hs.report("HS=2" + string[1:] + "abc"))

    def test_command_line(self):
        string = next(vectors())[1]
        out = subprocess.run([sys.executable, os.path.join(HERE, "health_string.py")], input="HS=%s\n\n" % string,
                             capture_output=True, text=True, check=True).stdout
        self.assertEqual(out, hs.report(string) + "\n\n")


if __name__ == "__main__":
    unittest.main()
