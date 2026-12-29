#!/usr/bin/env python3
"""Flashes an ADSBee m1421 (TI CC1314R10) from a computer over UART, through the chip's ROM bootloader.

  adsbee_1421_flasher.py adsbee_1421-<version>.hex -p /dev/ttyACM0
  adsbee_1421_flasher.py adsbee_1421-<version>.hex --dry-run       # show what would be erased; no module needed

Works through the ADSBee 1421 Programmer and through a USB-UART adapter wired RTS -> SYNC, DTR -> RESET_N
(firmware/adsbee_1421/README.md). Needs pyserial.

Erases only the flash sectors the image covers. The module's settings (0x000FC000) and its device information
(0x000FE000: part code and OTA keys) stay. Nothing can regenerate the device information, so this script has no
way to erase it: the ROM's bank erase command, which wipes all of the main flash, is left out on purpose.
"""
import argparse
import os
import sys
import time
import zlib

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "../adsbee_1421/programmer/scripts"))
import hex_to_c  # noqa: E402  The Programmer's hex parser and flash layout.

SECTOR_SIZE = 0x800
SETTINGS_START = hex_to_c.PROTECTED_FLASH_START  # 0x000FC000, 8 KB.
DEVICE_INFO_START = 0x000FE000  # 8 KB: part code and OTA keys (ti/settings/settings.cpp).
MAIN_FLASH_END = hex_to_c.MAIN_FLASH_BASE + hex_to_c.MAIN_FLASH_SIZE
CCFG_BASE = hex_to_c.CCFG_BASE
CCFG_STRUCT_SIZE = 0x7C  # sizeof(ccfg_t)

# ROM bootloader protocol: CC13x4 Technical Reference Manual (SWCU194), chapter 10.
ACK = 0xCC
NACK = 0x33
CMD_PING = 0x20
CMD_DOWNLOAD = 0x21
CMD_GET_STATUS = 0x23
CMD_SEND_DATA = 0x24
CMD_SECTOR_ERASE = 0x26
CMD_CRC32 = 0x27
STATUS_SUCCESS = 0x40
STATUS_NAMES = {0x41: "unknown command", 0x42: "invalid command", 0x43: "invalid address", 0x44: "flash failure"}
DATA_CHUNK_SIZE = 248  # At most 252 Bytes fit in a packet; keep to whole 32-bit words.

RESET_PULSE_S = 0.05


class FlasherError(Exception):
    pass


def crc32(data):
    return zlib.crc32(data) & 0xFFFFFFFF


class Image:
    """A firmware .hex as (address, data) segments: main flash, and the boot configuration (CCFG)."""

    def __init__(self, path):
        try:
            memory = hex_to_c.parse_intel_hex(path)
            segments = hex_to_c.align_segments(hex_to_c.memory_to_segments(memory), memory)
            self.main, self.ccfg = hex_to_c.classify_segments(segments)  # Refuses 0x000FC000 and above.
        except hex_to_c.HexError as e:
            raise FlasherError(str(e))
        if not self.main:
            raise FlasherError("{} has no data for the main flash".format(path))
        if self.ccfg and (len(self.ccfg) != 1 or self.ccfg[0][0] != CCFG_BASE
                          or len(self.ccfg[0][1]) < CCFG_STRUCT_SIZE):
            raise FlasherError("{} has an incomplete boot configuration (CCFG)".format(path))

    def sectors(self):
        """Start addresses of the main flash sectors the image covers."""
        covered = set()
        for addr, data in self.main:
            covered.update(range(addr // SECTOR_SIZE * SECTOR_SIZE, addr + len(data), SECTOR_SIZE))
        return sorted(covered)


def sectors_to_erase(image, lose_settings=False):
    """Main flash sectors to erase, never the device information."""
    if lose_settings:
        return list(range(hex_to_c.MAIN_FLASH_BASE, DEVICE_INFO_START, SECTOR_SIZE))
    return image.sectors()


class Bootloader:
    """CC13x4 ROM bootloader client on an open serial port."""

    def __init__(self, port):
        self.port = port
        self.erased = False  # Something was erased, so the module needs a complete flash.

    def _read_byte(self, deadline, what):
        while time.monotonic() < deadline:
            data = self.port.read(1)
            if data:
                return data[0]
        raise FlasherError("The bootloader stopped answering ({})".format(what))

    def _wait_ack(self, timeout, what):
        deadline = time.monotonic() + timeout
        while True:
            byte = self._read_byte(deadline, what)
            if byte in (ACK, NACK):
                return byte == ACK
            if byte != 0x00:  # Zeros are filler.
                raise FlasherError("Unexpected answer 0x{:02X} from the bootloader ({})".format(byte, what))

    def _send(self, payload, what, timeout=1.0, tries=3):
        packet = bytes([len(payload) + 2, sum(payload) & 0xFF]) + payload
        for _ in range(tries):
            self.port.write(packet)
            if self._wait_ack(timeout, what):
                return
        raise FlasherError("The bootloader refused a command ({})".format(what))

    def _receive(self, what, timeout=1.0):
        deadline = time.monotonic() + timeout
        size = 0
        while size == 0:  # Zeros are filler.
            size = self._read_byte(deadline, what)
        checksum = self._read_byte(deadline, what)
        data = bytes(self._read_byte(deadline, what) for _ in range(size - 2))
        ok = sum(data) & 0xFF == checksum
        self.port.write(bytes([ACK if ok else NACK]))
        if not ok:
            raise FlasherError("Bad checksum from the bootloader ({})".format(what))
        return data

    def _check_status(self, what):
        self._send(bytes([CMD_GET_STATUS]), what)
        status = self._receive(what)[0]
        if status != STATUS_SUCCESS:
            raise FlasherError("{}: {}".format(what, STATUS_NAMES.get(status, "status 0x{:02X}".format(status))))

    def sync(self, window):
        """Sends the baud rate pattern until the ROM acknowledges it."""
        deadline = time.monotonic() + window
        while time.monotonic() < deadline:
            self.port.reset_input_buffer()
            self.port.write(b"\x55\x55")
            try:
                if self._wait_ack(0.3, "baud rate"):
                    return True
            except FlasherError:
                pass
        return False

    def ping(self):
        self._send(bytes([CMD_PING]), "ping")

    def sector_erase(self, addr):
        what = "Erasing sector 0x{:08X}".format(addr)
        if addr != CCFG_BASE and not 0 <= addr < DEVICE_INFO_START:
            raise FlasherError("{}: refused, only 0x00000000..0x{:08X} and the CCFG may be erased".format(
                what, DEVICE_INFO_START - 1))
        self.erased = True
        self._send(bytes([CMD_SECTOR_ERASE]) + addr.to_bytes(4, "big"), what, timeout=5.0)
        self._check_status(what)

    def program(self, addr, data, progress=lambda sent: None):
        what = "Programming 0x{:08X}".format(addr)
        self._send(bytes([CMD_DOWNLOAD]) + addr.to_bytes(4, "big") + len(data).to_bytes(4, "big"), what)
        self._check_status(what)
        for offset in range(0, len(data), DATA_CHUNK_SIZE):
            chunk = data[offset:offset + DATA_CHUNK_SIZE]
            self._send(bytes([CMD_SEND_DATA]) + chunk, what, timeout=5.0)
            self._check_status(what)
            progress(offset + len(chunk))

    def crc32(self, addr, size):
        what = "Checking 0x{:08X}".format(addr)
        self._send(bytes([CMD_CRC32]) + addr.to_bytes(4, "big") + size.to_bytes(4, "big") + bytes(4), what,
                   timeout=10.0)
        return int.from_bytes(self._receive(what, timeout=10.0), "big")


def flash(bootloader, image, lose_settings=False, log=print):
    """Erases, programs and verifies. The module must be in the ROM bootloader."""
    kept_start = DEVICE_INFO_START if lose_settings else SETTINGS_START
    kept_crc = bootloader.crc32(kept_start, MAIN_FLASH_END - kept_start)

    # The CCFG tells the ROM which image to start and whether SYNC enters the bootloader. It is erased first and
    # programmed last. In between the ROM's default CCFG is in place, which has no valid image: a module that loses
    # power at any point starts in the ROM bootloader and can be flashed again.
    if image.ccfg:
        bootloader.sector_erase(CCFG_BASE)
    sectors = sectors_to_erase(image, lose_settings)
    log("Erasing {} sectors...".format(len(sectors)))
    for addr in sectors:
        bootloader.sector_erase(addr)

    for addr, data in image.main:
        next_log = [0]

        def progress(sent, total=len(data)):
            if sent >= next_log[0] or sent == total:
                log("  {} of {} Bytes".format(sent, total))
                next_log[0] = sent + 65536

        log("Programming 0x{:08X} ({} Bytes)...".format(addr, len(data)))
        bootloader.program(addr, data, progress)
    # Verified before the CCFG makes the image bootable.
    for addr, data in image.main:
        if bootloader.crc32(addr, len(data)) != crc32(data):
            raise FlasherError("The flash at 0x{:08X} does not match the image".format(addr))
    for addr, data in image.ccfg:
        bootloader.program(addr, data)
        if bootloader.crc32(addr, len(data)) != crc32(data):
            raise FlasherError("The boot configuration (CCFG) does not match the image")
    if bootloader.crc32(kept_start, MAIN_FLASH_END - kept_start) != kept_crc:
        raise FlasherError("The flash above 0x{:08X} changed, which should be impossible. Please report this".format(
            kept_start))
    log("Verified: the module's flash matches the image.")
    log("Part code and OTA keys unchanged{}.".format("; settings erased" if lose_settings else ", settings too"))


def describe(image, lose_settings):
    """The erase plan, one line per run of sectors."""
    lines = []
    for addr, data in image.main + image.ccfg:
        lines.append("Image  0x{:08X}..0x{:08X}  {} Bytes, CRC32 0x{:08X}{}".format(
            addr, addr + len(data) - 1, len(data), crc32(data), "  (CCFG)" if addr == CCFG_BASE else ""))
    runs = []
    for addr in sectors_to_erase(image, lose_settings) + ([CCFG_BASE] if image.ccfg else []):
        if runs and runs[-1][1] == addr:
            runs[-1][1] += SECTOR_SIZE
        else:
            runs.append([addr, addr + SECTOR_SIZE])
    for start, end in runs:
        lines.append("Erase  0x{:08X}..0x{:08X}  {} sectors".format(start, end - 1, (end - start) // SECTOR_SIZE))
    if not image.ccfg:
        lines.append("The image has no boot configuration (CCFG); the module keeps its own.")
    lines.append("Keep   0x{:08X}..0x{:08X}  {}part code, OTA keys".format(
        DEVICE_INFO_START if lose_settings else SETTINGS_START, MAIN_FLASH_END - 1,
        "" if lose_settings else "settings, "))
    return lines


def open_port(name, baud):
    import serial  # Not needed for --dry-run.

    port = serial.Serial(baudrate=baud, timeout=0.05)
    port.port = name
    # On an adapter, an asserted line drives its pin low.
    port.rts = False  # SYNC high: the next reset enters the bootloader.
    port.dtr = False  # RESET_N released.
    port.open()
    try:  # Keep RTS as it is when the port closes, or an adapter puts the module to sleep.
        import termios

        attrs = termios.tcgetattr(port.fd)
        attrs[2] &= ~termios.HUPCL
        termios.tcsetattr(port.fd, termios.TCSANOW, attrs)
    except ImportError:
        pass  # Windows.
    return port


def pulse_reset(port):
    port.dtr = True
    time.sleep(RESET_PULSE_S)
    port.dtr = False


def enter_bootloader(port, bootloader, already_there):
    if already_there:
        entered = bootloader.sync(2.0)
    else:
        for _ in range(3):
            port.rts = False
            pulse_reset(port)
            entered = bootloader.sync(1.5)
            if entered:
                break
    if not entered:
        raise FlasherError(
            "No answer from the ROM bootloader; nothing was erased. Check the wiring (RTS to SYNC, DTR to RESET_N, TX "
            "to SURX, RX to SUTX), and that AT+BOOTLOADER_PIN? answers 1. Troubleshooting: firmware/adsbee_1421/README.md")
    bootloader.ping()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("hex", help="firmware image, adsbee_1421-<version>.hex")
    parser.add_argument("-p", "--port", help="serial port of the ADSBee 1421 Programmer or the USB-UART adapter")
    parser.add_argument("-b", "--baud", type=int, default=1000000,
                        help="bootloader baud rate, up to about 1200000 (default %(default)s; try 115200 if it fails)")
    parser.add_argument("--dry-run", action="store_true", help="print what would be erased and stop")
    parser.add_argument("--already-in-bootloader", action="store_true",
                        help="don't drive RTS and DTR: you entered the bootloader by hand and reset the module afterwards")
    parser.add_argument("--full-erase-lose-settings", action="store_true",
                        help="also erase the unused flash and ALL SAVED SETTINGS. The part code and the OTA keys are "
                             "still kept: nothing can bring them back, so this script never erases them")
    args = parser.parse_args(argv)
    if not args.port and not args.dry_run:
        parser.error("-p/--port is required")

    bootloader = None
    try:
        image = Image(args.hex)
        print("\n".join(describe(image, args.full_erase_lose_settings)), flush=True)
        if args.dry_run:
            return 0
        port = open_port(args.port, args.baud)
        try:
            bootloader = Bootloader(port)
            enter_bootloader(port, bootloader, args.already_in_bootloader)
            flash(bootloader, image, args.full_erase_lose_settings, log=lambda line: print(line, flush=True))
            bootloader.erased = False
            if args.already_in_bootloader:
                print("Now set SYNC low and reset the module.")
            else:
                port.rts = True  # SYNC low: start the application.
                pulse_reset(port)
                print("Module restarted.")
        finally:
            port.close()
        return 0
    except (FlasherError, OSError) as e:  # serial.SerialException is an OSError.
        print("Error: {}".format(e), file=sys.stderr)
    except KeyboardInterrupt:
        print("Interrupted.", file=sys.stderr)
    if bootloader and bootloader.erased:
        print("The module waits in its ROM bootloader without complete firmware. Run the same command again.",
              file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
