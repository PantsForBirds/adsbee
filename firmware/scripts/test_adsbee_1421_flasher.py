#!/usr/bin/env python3
"""Tests for adsbee_1421_flasher.py against a fake CC1314 ROM bootloader. Run:
python3 firmware/scripts/test_adsbee_1421_flasher.py

ADSBEE_1421_TEST_HEX="a.hex b.hex" runs the flashing tests on those images as well.
"""
import contextlib
import io
import os
import struct
import sys
import tempfile
import unittest
import zlib
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import adsbee_1421_flasher as fl  # noqa: E402

BANK_SIZE = 0x100000
CCFG_SIZE = 0x800
IMAGE_VALID_CONF = 0x40  # Offset in the CCFG.
SETTINGS = slice(0xFC000, 0xFE000)
DEVICE_INFO = slice(0xFE000, 0x100000)


def hex_record(addr, record_type, data):
    raw = bytes([len(data), addr >> 8, addr & 0xFF, record_type]) + data
    return ":{}{:02X}\n".format(raw.hex().upper(), -sum(raw) & 0xFF)


def hex_text(segments):
    lines = []
    for start, data in segments:
        for offset in range(0, len(data), 16):
            addr = start + offset
            lines.append(hex_record(0, 4, struct.pack(">H", addr >> 16)))
            lines.append(hex_record(addr & 0xFFFF, 0, data[offset:offset + 16]))
    return "".join(lines) + ":00000001FF\n"


def pattern(size, seed=1):
    return bytes((i * 7 + seed + (i >> 8)) & 0xFF for i in range(size))


# As in a real image: IMAGE_VALID_CONF = 0 (the vector table is at 0x00000000).
CCFG = bytes(0xFF if not IMAGE_VALID_CONF <= i < IMAGE_VALID_CONF + 4 else 0 for i in range(0x7C))
SEGMENTS = [(0x0, pattern(0x1234)), (0x1238, pattern(0x2000, 9)), (0x50000000, CCFG)]


class PowerLoss(Exception):
    pass


class FakeRom:
    """Serial port with a module in its ROM bootloader behind it. Flash programming only clears bits."""

    def __init__(self, die_after=None, answers=True, corrupt_at=None, nack_first=()):
        self.bank = bytearray(b"\x5a" * BANK_SIZE)  # Old firmware everywhere below the settings.
        self.bank[SETTINGS] = pattern(0x2000, 3)
        self.bank[DEVICE_INFO] = pattern(0x2000, 5)
        self.ccfg = bytearray(CCFG.ljust(CCFG_SIZE, b"\xff"))
        self.commands = []
        self.erased = []
        self.die_after = die_after  # Flash operations until the power goes.
        self.answers = answers
        self.corrupt_at = corrupt_at
        self.nack_first = list(nack_first)  # Commands refused once.
        self.out = bytearray()
        self.status = 0x40
        self.next_addr = 0
        self.rts = self.dtr = None
        self.closed = False

    # Serial port.
    def read(self, size):
        data, self.out = self.out[:size], self.out[size:]
        return bytes(data)

    def reset_input_buffer(self):
        self.out = bytearray()

    def close(self):
        self.closed = True

    def write(self, data):
        if not self.answers or data in (b"\xcc", b"\x33"):
            return
        if data == b"\x55\x55":
            self.out += b"\x00\xcc"
            return
        assert data[0] == len(data) and data[1] == sum(data[2:]) & 0xFF, "bad packet"
        self.command(data[2], data[3:])

    # Bootloader.
    def memory(self, addr):
        return (self.ccfg, addr - 0x50000000) if addr >= 0x50000000 else (self.bank, addr)

    def reply(self, data):
        self.out += b"\x00\xcc" + bytes([len(data) + 2, sum(data) & 0xFF]) + data

    def flash_operation(self):
        if self.die_after is not None:
            if self.die_after == 0:
                raise PowerLoss()
            self.die_after -= 1

    def command(self, cmd, args):
        self.commands.append(cmd)
        if cmd in self.nack_first:
            self.nack_first.remove(cmd)
            self.out += b"\x33"
            return
        if cmd == 0x20:
            self.out += b"\x00\xcc"
        elif cmd == 0x21:
            self.next_addr, size = struct.unpack(">II", args)
            self.status = 0x40
            self.out += b"\xcc"
        elif cmd == 0x23:
            self.reply(bytes([self.status]))
        elif cmd == 0x24:
            self.flash_operation()
            memory, offset = self.memory(self.next_addr)
            for i, byte in enumerate(args):
                memory[offset + i] &= byte
            if self.corrupt_at is not None and self.next_addr <= self.corrupt_at < self.next_addr + len(args):
                memory[offset + self.corrupt_at - self.next_addr] ^= 1
            self.next_addr += len(args)
            self.out += b"\xcc"
        elif cmd == 0x26:
            self.flash_operation()
            addr = struct.unpack(">I", args)[0]
            assert addr % 0x800 == 0
            self.erased.append(addr)
            memory, offset = self.memory(addr)
            memory[offset:offset + 0x800] = b"\xff" * 0x800
            self.out += b"\xcc"
        elif cmd == 0x27:
            addr, size, repeat = struct.unpack(">III", args)
            assert repeat == 0
            memory, offset = self.memory(addr)
            self.reply(struct.pack(">I", zlib.crc32(memory[offset:offset + size])))
        else:
            raise AssertionError("command 0x{:02X}".format(cmd))  # Bank erase (0x2C) included.

    def starts_application(self):
        """What the ROM decides at a reset with SYNC low."""
        return self.ccfg[IMAGE_VALID_CONF:IMAGE_VALID_CONF + 4] == bytes(4)


class FlasherTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)

    def hex(self, segments):
        path = os.path.join(self.dir.name, "image.hex")
        with open(path, "w") as f:
            f.write(hex_text(segments))
        return path

    def images(self):
        yield self.hex(SEGMENTS)
        yield from os.environ.get("ADSBEE_1421_TEST_HEX", "").split()

    def run_main(self, rom, *args):
        out = io.StringIO()
        with mock.patch.object(fl, "open_port", return_value=rom), mock.patch.object(fl.time, "sleep"), \
                contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
            rc = fl.main(["-p", "fake"] + list(args))
        return rc, out.getvalue()

    def check_flashed(self, rom, image):
        for addr, data in image.main + image.ccfg:
            memory, offset = rom.memory(addr)
            self.assertEqual(memory[offset:offset + len(data)], data)

    def test_sectors(self):
        def sectors(*ranges):
            return fl.Image(self.hex([(start, pattern(size)) for start, size in ranges])).sectors()

        self.assertEqual(sectors((0, 1)), [0])
        self.assertEqual(sectors((0, 0x800)), [0])
        self.assertEqual(sectors((0, 0x801)), [0, 0x800])
        self.assertEqual(sectors((0x7FC, 8)), [0, 0x800])
        self.assertEqual(sectors((0, 0x700), (0x780, 0x100)), [0, 0x800])  # A shared sector once.
        self.assertEqual(sectors((0, 4), (0x2000, 4)), [0, 0x2000])  # Not the gap.
        self.assertEqual(sectors((0xFBFFC, 4)), [0xFB800])

    def test_refused_images(self):
        for segments in ([(0, bytes(16)), (0xFC000, bytes(4))], [(0xFBFFC, bytes(8))], [(0xFE000, bytes(4))],
                         [(0x100000, bytes(4))], [(0x0, bytes(4)), (0x50000000, bytes(0x40))],
                         [(0x0, bytes(4)), (0x50000040, bytes(0x40))], [(0x50000000, CCFG)]):
            rom = FakeRom()
            rc, _ = self.run_main(rom, self.hex(segments))
            self.assertEqual((rc, rom.commands), (1, []), [hex(start) for start, _ in segments])

    def test_flash_keeps_settings_and_device_info(self):
        for path in self.images():
            with self.subTest(path):
                rom, before = FakeRom(), FakeRom()
                rc, out = self.run_main(rom, path)
                self.assertEqual(rc, 0, out)
                image = fl.Image(path)
                self.check_flashed(rom, image)
                self.assertEqual(rom.erased, [0x50000000] + image.sectors())  # Each once, the CCFG first.
                end = image.sectors()[-1] + 0x800
                self.assertEqual(rom.bank[end:], before.bank[end:])
                self.assertTrue(rom.starts_application())
                self.assertTrue(rom.rts and not rom.dtr and rom.closed)
                self.assertIn("settings too", out)

    def test_full_erase_keeps_device_info(self):
        rom, before = FakeRom(), FakeRom()
        rc, out = self.run_main(rom, self.hex(SEGMENTS), "--full-erase-lose-settings")
        self.assertEqual(rc, 0, out)
        self.check_flashed(rom, fl.Image(self.hex(SEGMENTS)))
        self.assertEqual(rom.bank[0x3800:0xFE000], b"\xff" * (0xFE000 - 0x3800))
        self.assertEqual(rom.bank[DEVICE_INFO], before.bank[DEVICE_INFO])

    def test_erase_guard(self):
        rom = FakeRom()
        for addr in (0xFE000, 0xFF800, 0x100000, 0x50000800):
            with self.assertRaises(fl.FlasherError):
                fl.Bootloader(rom).sector_erase(addr)
        self.assertEqual(rom.commands, [])

    def test_power_loss_anywhere_leaves_a_module_that_can_be_flashed_again(self):
        path = self.hex(SEGMENTS)
        rom = FakeRom()
        self.run_main(rom, path)
        operations = rom.commands.count(0x24) + rom.commands.count(0x26)
        for die_after in range(operations):
            rom, before = FakeRom(die_after=die_after), FakeRom()
            with self.assertRaises(PowerLoss):
                self.run_main(rom, path)
            if die_after > 0:
                self.assertFalse(rom.starts_application(), die_after)
            self.assertEqual(rom.bank[0xFC000:], before.bank[0xFC000:])
            rom.die_after = None
            rom.out = bytearray()
            rc, out = self.run_main(rom, path)
            self.assertEqual(rc, 0, out)
            self.assertTrue(rom.starts_application())

    def test_image_without_ccfg_keeps_the_modules(self):
        rom, before = FakeRom(), FakeRom()
        rc, out = self.run_main(rom, self.hex(SEGMENTS[:2]))
        self.assertEqual(rc, 0, out)
        self.assertNotIn(0x50000000, rom.erased)
        self.assertEqual(rom.ccfg, before.ccfg)

    def test_verify_failure(self):
        rom = FakeRom(corrupt_at=0x1300)
        rc, out = self.run_main(rom, self.hex(SEGMENTS))
        self.assertEqual(rc, 1)
        self.assertIn("does not match", out)
        self.assertIn("Run the same command again", out)
        self.assertFalse(rom.starts_application())

    def test_refused_packets_are_sent_again(self):
        rom = FakeRom(nack_first=[0x26, 0x24, 0x27])
        rc, out = self.run_main(rom, self.hex(SEGMENTS))
        self.assertEqual(rc, 0, out)
        self.check_flashed(rom, fl.Image(self.hex(SEGMENTS)))

    def test_no_answer_erases_nothing(self):
        rom = FakeRom(answers=False)
        clock = iter(range(1000))
        with mock.patch.object(fl.time, "monotonic", side_effect=lambda: next(clock)):
            rc, out = self.run_main(rom, self.hex(SEGMENTS))
        self.assertEqual((rc, rom.commands), (1, []))
        self.assertIn("nothing was erased", out)
        self.assertNotIn("Run the same command again", out)

    def test_dry_run(self):
        rom = FakeRom()
        rc, out = self.run_main(rom, self.hex(SEGMENTS), "--dry-run")
        self.assertEqual((rc, rom.commands), (0, []))
        self.assertIn("Erase  0x00000000..0x000037FF  7 sectors", out)
        self.assertIn("Keep   0x000FC000..0x000FFFFF  settings, part code, OTA keys", out)


if __name__ == "__main__":
    unittest.main()
