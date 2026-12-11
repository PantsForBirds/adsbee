User responded: import re
import socket
import sys
import time
import select
import os
from datetime import timedelta
from pathlib import Path

FLAG_BYTE = 0x7E
ESCAPE_BYTE = 0x7D

MESSAGE_NAMES = {
    0: "Heartbeat",
    2: "Initialization",
    7: "Uplink Data",
    9: "Height Above Terrain",
    10: "Ownship Report",
    11: "Ownship Geometric Altitude",
    20: "Traffic Report",
    30: "Basic UAT Report",
    31: "Long UAT Report",
}

ADDRESS_TYPES = {
    0: "ADS-B / ICAO address",
    1: "ADS-B / self-assigned address",
    2: "TIS-B / ICAO address",
    3: "TIS-B / track-file ID",
    4: "Surface vehicle",
    5: "Ground-station beacon",
}

EMITTER_CATEGORIES = {
    0: "No aircraft type information", 1: "Light", 2: "Small", 3: "Large",
    4: "High-vortex large", 5: "Heavy", 6: "Highly manoeuvrable", 7: "Rotorcraft",
    8: "Unassigned", 9: "Glider/sailplane", 10: "Lighter-than-air", 11: "Parachutist/skydiver",
    12: "Ultralight/hang-glider/paraglider", 13: "Unassigned", 14: "UAV", 15: "Space/transatmospheric",
    16: "Unassigned", 17: "Surface emergency vehicle", 18: "Surface service vehicle",
    19: "Point obstacle", 20: "Cluster obstacle", 21: "Line obstacle",
}

EMERGENCY_CODES = {
    0: "None", 1: "General emergency", 2: "Medical emergency", 3: "Minimum fuel",
    4: "No communications", 5: "Unlawful interference", 6: "Downed aircraft",
}


def get_script_directory() -> Path:
    """Return the folder where this script (or bundled executable) resides."""
    if getattr(sys, "frozen", False):
        return Path(sys.executable).resolve().parent
    return Path(__file__).resolve().parent


def list_gdl90_files(directory: Path) -> list[Path]:
    return sorted(
        [p for p in directory.iterdir() if p.is_file() and p.suffix.lower() in
         {".txt", ".log", ".dat", ".csv", ".gdl", ".bin", ".hex"}],
        key=lambda p: p.name.lower(),
    )


def select_file_from_menu(start_dir: Path | None = None) -> Path | None:
    current_dir = (start_dir or get_script_directory()).resolve()
    while True:
        print("\n" + "=" * 64)
        print("GDL90 UDP BROADCASTER (PORT 4000) - FILE SELECTION MENU")
        print("=" * 64)
        print(f"Directory: {current_dir}\n")
        files = list_gdl90_files(current_dir)
        if files:
            for idx, file_path in enumerate(files, start=1):
                print(f"  [{idx}] {file_path.name} ({file_path.stat().st_size} bytes)")
        else:
            print("  (No candidate GDL90 files found in this folder)")
        print("\n  [B] Browse / enter another folder or full file path")
        print("  [R] Refresh list")
        print("  [Q] Quit")
        choice = input("\nSelect an option: ").strip()
        if not choice:
            continue
        if choice.lower() == "q":
            return None
        if choice.lower() == "r":
            continue
        if choice.lower() == "b":
            custom = input("Enter folder path or full file path: ").strip().strip('"').strip("'")
            if not custom:
                continue
            target = Path(custom).expanduser()
            if not target.is_absolute():
                target = (current_dir / target).resolve()
            if target.is_file():
                return target
            if target.is_dir():
                current_dir = target
            else:
                print(f"Path not found: {target}")
            continue
        if choice.isdigit():
            index = int(choice) - 1
            if 0 <= index < len(files):
                return files[index]
            print("Invalid number selection.")
        else:
            candidate = (current_dir / choice).resolve()
            if candidate.is_file():
                return candidate
            print("Invalid selection.")


def parse_hex_line_to_bytes(line: str) -> bytes:
    """Parse hex bytes from a text line (supports spaces, commas, 0x prefixes, colons, hyphens)."""
    cleaned = re.sub(r"0x|0X", "", line)
    hex_chars = re.findall(r"[0-9A-Fa-f]", cleaned)
    if len(hex_chars) < 2:
        return b""
    if len(hex_chars) % 2:
        raise ValueError(f"Odd number of hex nibbles on line: {line!r}")
    return bytes.fromhex("".join(hex_chars))


def extract_gdl90_frames(data: bytes) -> list[bytes]:
    """Extract complete 0x7E-delimited frames, supporting shared/doubled flags."""
    frames: list[bytes] = []
    buf = bytearray()
    in_frame = False
    for byte in data:
        if byte == FLAG_BYTE:
            if in_frame and len(buf) > 1:
                buf.append(byte)
                if len(buf) >= 4:
                    frames.append(bytes(buf))
            buf = bytearray([FLAG_BYTE])
            in_frame = True
        elif in_frame:
            buf.append(byte)
    return frames


def line_to_gdl90_frames(line: str) -> list[bytes]:
    stripped = line.strip()
    if not stripped or stripped.startswith("#") or stripped.startswith("//"):
        return []
    raw_bytes = parse_hex_line_to_bytes(stripped)
    if not raw_bytes:
        return []
    frames = extract_gdl90_frames(raw_bytes)
    return frames if frames else ([raw_bytes] if len(raw_bytes) >= 3 else [])


def is_likely_binary_file(file_path: Path) -> bool:
    if file_path.suffix.lower() in {".bin", ".gdl"}:
        sample = file_path.read_bytes()[:256]
        if not sample:
            return True
        if FLAG_BYTE in sample:
            return True
        text_like = set(b"0123456789abcdefABCDEFxX,;:[]{}()- \r\n\t#/")
        return any(byte not in text_like for byte in sample)
    return False


def read_file_frames(file_path: Path) -> list[bytes]:
    """Read and parse a selected file once, before the user approves broadcasting."""
    if is_likely_binary_file(file_path):
        return extract_gdl90_frames(file_path.read_bytes())
    frames: list[bytes] = []
    with file_path.open("r", encoding="utf-8", errors="replace") as stream:
        for line_num, line in enumerate(stream, start=1):
            try:
                frames.extend(line_to_gdl90_frames(line))
            except ValueError as exc:
                print(f"[Line {line_num}] Skipped: {exc}")
    return frames


def crc16_gdl90(data: bytes) -> int:
    """GDL90 CRC-CCITT as specified in the Garmin ICD (initial value 0)."""
    crc_table = []
    for value in range(256):
        entry = value << 8
        for _ in range(8):
            entry = (entry << 1) ^ (0x1021 if entry & 0x8000 else 0)
        crc_table.append(entry & 0xFFFF)
    crc = 0
    for byte in data:
        crc = crc_table[crc >> 8] ^ ((crc << 8) & 0xFFFF) ^ byte
    return crc & 0xFFFF


def unescape_frame(frame: bytes) -> bytes:
    """Remove flags and GDL90 0x7D byte stuffing."""
    body = frame[1:-1] if len(frame) >= 2 and frame[0] == FLAG_BYTE and frame[-1] == FLAG_BYTE else frame
    result = bytearray()
    i = 0
    while i < len(body):
        if body[i] == ESCAPE_BYTE:
            if i + 1 >= len(body):
                raise ValueError("Frame ends with an incomplete escape byte")
            result.append(body[i + 1] ^ 0x20)
            i += 2
        else:
            result.append(body[i])
            i += 1
    return bytes(result)


def signed_value(value: int, bits: int) -> int:
    sign = 1 << (bits - 1)
    return value - (1 << bits) if value & sign else value


def decode_traffic_report(data: bytes, ownship: bool = False) -> list[str]:
    """Decode the shared 27-byte Ownship/Traffic report body (message ID excluded)."""
    if len(data) < 18:
        return [f"Report data length: {len(data)} bytes; too short to decode core fields"]
    alert = data[0] >> 4
    address_type = data[0] & 0x0F
    address = int.from_bytes(data[1:4], "big")
    lat_raw = int.from_bytes(data[4:7], "big")
    lon_raw = int.from_bytes(data[7:10], "big")
    lat = signed_value(lat_raw, 24) * (180.0 / (1 << 23))
    lon = signed_value(lon_raw, 24) * (180.0 / (1 << 23))
    altitude_code = (data[10] << 4) | (data[11] >> 4)
    misc = data[11] & 0x0F
    nic, nacp = data[12] >> 4, data[12] & 0x0F
    hvel = (data[13] << 4) | (data[14] >> 4)
    vvel_code = ((data[14] & 0x0F) << 8) | data[15]
    vvel = signed_value(vvel_code, 12)
    track = data[16] * (360.0 / 256.0)
    emitter = data[17]
    callsign = data[18:min(26, len(data))].decode("ascii", errors="replace").replace("\x00", " ").strip()
    emergency = (data[26] >> 4) if len(data) >= 27 else None

    lines = []
    if len(data) != 27:
        lines.append(f"  NOTE: Report has {len(data)} data bytes; standard format is 27 bytes. Available fields decoded below.")
    lines.append(f"  Identity:         {address:06X} ({ADDRESS_TYPES.get(address_type, f'address type {address_type}')})")
    if lat_raw == 0 and lon_raw == 0 and nic == 0:
        lines.append("  Position:         unavailable / invalid")
    else:
        lines.append(f"  Position:         {lat:.6f}Â°, {lon:.6f}Â°")
    lines.append(f"  Pressure altitude:{' unavailable' if altitude_code == 0xFFF else f' {altitude_code * 25 - 1000:,} ft'}")
    lines.append(f"  NIC / NACp:       {nic} / {nacp}")
    lines.append(f"  Horizontal speed: {'unavailable' if hvel == 0xFFF else f'{hvel:,} kt'}")
    if vvel_code == 0x800:
        vertical = "unavailable"
    else:
        vertical = f"{vvel * 64:+,} ft/min ({'climb' if vvel > 0 else 'descent' if vvel < 0 else 'level'})"
    lines.append(f"  Vertical speed:   {vertical}")
    track_mode = {0: "not valid", 1: "true track", 2: "magnetic heading", 3: "true heading"}[misc & 0x03]
    lines.append(f"  Track/heading:    {'not valid' if track_mode == 'not valid' else f'{track:.1f}Â° ({track_mode})'}")
    lines.append(f"  Motion/state:     {'extrapolated' if misc & 0x04 else 'updated'}; {'airborne' if misc & 0x08 else 'on ground'}")
    lines.append(f"  Emitter category: {EMITTER_CATEGORIES.get(emitter, f'category {emitter}')}")
    lines.append(f"  Callsign:         {callsign or '(not supplied)'}")
    lines.append(f"  Alert:            {'TRAFFIC ALERT' if alert == 1 else 'none' if alert == 0 else f'reserved value {alert}'}")
    lines.append(f"  Emergency:        {EMERGENCY_CODES.get(emergency, f'reserved code {emergency}') if emergency is not None else 'not present in this short report'}")
    return lines


def decode_gdl90_frame(frame: bytes) -> tuple[str, list[str], bool]:
    """Return message title, readable field lines, and CRC validity."""
    try:
        decoded = unescape_frame(frame)
    except ValueError as exc:
        return "Malformed frame", [str(exc), f"Raw: {frame.hex(' ').upper()}"], False
    if len(decoded) < 3:
        return "Short frame", [f"Only {len(decoded)} decoded bytes", f"Raw: {frame.hex(' ').upper()}"], False

    message = decoded[:-2]
    received_crc = int.from_bytes(decoded[-2:], "little")
    calculated_crc = crc16_gdl90(message)
    crc_ok = received_crc == calculated_crc
    if not message:
        return "Empty message", ["No message data"], crc_ok

    message_id = message[0]
    title = MESSAGE_NAMES.get(message_id, f"Unknown message ID {message_id}")
    data = message[1:]
    lines: list[str] = [f"Message ID:       0x{message_id:02X} ({message_id})"]

    if message_id == 0:
        if len(data) == 6:
            s1, s2 = data[0], data[1]
            seconds = (((s2 >> 7) & 1) << 16) | data[2] | (data[3] << 8)
            uplinks = data[4] >> 3
            basic_long = ((data[4] & 0x03) << 8) | data[5]
            lines += [
                f"GPS position valid: {'yes' if s1 & 0x80 else 'no'}",
                f"Maintenance required: {'yes' if s1 & 0x40 else 'no'}",
                f"IDENT active: {'yes' if s1 & 0x20 else 'no'}",
                f"Anonymous address: {'yes' if s1 & 0x10 else 'no'}",
                f"GPS battery low: {'yes' if s1 & 0x08 else 'no'}",
                f"UAT initialized: {'yes' if s1 & 0x01 else 'no'}",
                f"UTC timing valid: {'yes' if s2 & 0x01 else 'no'}",
                f"UTC time:         {str(timedelta(seconds=seconds))} ({seconds} seconds after midnight)",
                f"Messages received in previous second: {uplinks} uplink, {basic_long} basic/long",
            ]
        else:
            lines.append(f"Heartbeat length: {len(data) + 1} bytes (expected 7 including ID)")
    elif message_id == 2:
        if len(data) == 2:
            lines += [f"Audio test:        {'requested' if data[0] & 0x40 else 'no'}",
                      f"Audio inhibited:   {'yes' if data[0] & 0x02 else 'no'}",
                      f"CDTI available:   {'yes' if data[0] & 0x01 else 'no'}",
                      f"CSA audio disabled:{' yes' if data[1] & 0x02 else ' no'}",
                      f"CSA disabled:     {'yes' if data[1] & 0x01 else 'no'}"]
        else:
            lines.append(f"Initialization data length: {len(data)} bytes (expected 2)")
    elif message_id == 9:
        if len(data) == 2:
            value = int.from_bytes(data, "big", signed=True)
            lines.append("Height above terrain: unavailable" if value == -32768 else f"Height above terrain: {value:,} ft")
        else:
            lines.append(f"Height-above-terrain data length: {len(data)} bytes (expected 2)")
    elif message_id in (10, 20):
        lines += decode_traffic_report(data, ownship=(message_id == 10))
    elif message_id == 11:
        if len(data) == 4:
            altitude = int.from_bytes(data[:2], "big", signed=True) * 5
            metrics = int.from_bytes(data[2:], "big")
            warning = bool(metrics & 0x8000)
            vfom = metrics & 0x7FFF
            vfom_text = "unavailable" if vfom == 0x7FFF else "32,766 m or greater" if vfom == 0x7FFE else f"{vfom:,} m"
            lines += [f"Geometric altitude: {altitude:,} ft", f"Vertical warning:  {'yes' if warning else 'no'}", f"Vertical figure of merit: {vfom_text}"]
        else:
            lines.append(f"Geometric-altitude data length: {len(data)} bytes (expected 4)")
    elif message_id in (7, 30, 31):
        if len(data) >= 3:
            tor = int.from_bytes(data[:3], "little")
            tor_text = "invalid/unavailable" if tor == 0xFFFFFF else f"{tor * 80 / 1_000_000:.6f} ms after second start"
            lines += [f"Time of reception: {tor_text}", f"Payload length:    {max(0, len(data) - 3)} bytes"]
            if message_id == 7:
                lines.append("Uplink payload:    binary UAT/FIS-B data (not expanded into weather products)")
        else:
            lines.append(f"Time-of-reception field incomplete ({len(data)} bytes)")
    else:
        lines.append(f"Data length:       {len(data)} bytes")

    lines.append(f"CRC:               {'OK' if crc_ok else f'INVALID (received 0x{received_crc:04X}, calculated 0x{calculated_crc:04X})'}")
    lines.append(f"Raw message:       {message.hex(' ').upper()}")
    return title, lines, crc_ok


def load_and_preview(frames: list[bytes], file_path: Path) -> bool:
    print("\n" + "=" * 72)
    print("GDL90 DATA DECODE - REVIEW BEFORE BROADCAST")
    print("=" * 72)
    print(f"File: {file_path}")
    print(f"Frames found: {len(frames)}")
    if not frames:
        print("No valid framed GDL90 messages were found.")
        return False

    valid_crc = 0
    for index, frame in enumerate(frames, start=1):
        title, details, crc_ok = decode_gdl90_frame(frame)
        valid_crc += int(crc_ok)
        print(f"\n[{index}/{len(frames)}] {title}")
        print("-" * 72)
        for detail in details:
            print(detail)
    print("\n" + "-" * 72)
    print(f"CRC summary: {valid_crc}/{len(frames)} frames have a valid CRC")
    print("Note: CRC-invalid frames are still shown and will be sent unchanged if you proceed.")
    answer = input("\nStart UDP broadcast with these frames? [Y/n]: ").strip().lower()
    # Yes is the default: pressing Enter starts broadcasting.
    return answer not in {"n", "no"}


class AnyKeyStopListener:
    """Detect any key press without requiring Enter; restore terminal settings on exit."""

    def __enter__(self):
        self.windows = os.name == "nt"
        self.old_settings = None
        if not self.windows and sys.stdin.isatty():
            import termios
            import tty
            self.old_settings = termios.tcgetattr(sys.stdin.fileno())
            tty.setcbreak(sys.stdin.fileno())
        return self

    def pressed(self) -> bool:
        if self.windows:
            import msvcrt
            if msvcrt.kbhit():
                msvcrt.getch()
                return True
            return False

        if not sys.stdin.isatty():
            return False
        readable, _, _ = select.select([sys.stdin], [], [], 0)
        if readable:
            sys.stdin.read(1)
            return True
        return False

    def __exit__(self, exc_type, exc_value, traceback):
        if not self.windows and self.old_settings is not None:
            import termios
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, self.old_settings)


def interruptible_sleep(seconds: float, stop_listener: AnyKeyStopListener) -> bool:
    """Sleep in short increments; return True if a key was pressed."""
    deadline = time.monotonic() + max(0.0, seconds)
    while time.monotonic() < deadline:
        if stop_listener.pressed():
            return True
        time.sleep(min(0.05, max(0.0, deadline - time.monotonic())))
    return stop_listener.pressed()


def broadcast_gdl90_loop(
    frames: list[bytes],
    file_path: Path,
    port: int = 4000,
    broadcast_ip: str = "<broadcast>",
    interval: float = 0.02,
    eof_pause: float = 1.0,
) -> None:
    """Broadcast frames repeatedly; any key press stops and returns to the file menu."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        print("\n" + "-" * 64)
        print(f"File:           {file_path}")
        print(f"Target:         {broadcast_ip}:{port}")
        print(f"Frame interval: {interval}s | EOF pause: {eof_pause}s")
        print("Broadcasting GDL90 UDP datagrams... Press ANY KEY to stop.")
        print("-" * 64)
        cycle = 0
        sent_total = 0

        with AnyKeyStopListener() as stop_listener:
            while True:
                cycle += 1
                for frame in frames:
                    if stop_listener.pressed():
                        print("\nBroadcast stopped by key press.")
                        return
                    sock.sendto(frame, (broadcast_ip, port))
                    sent_total += 1
                    if interval > 0 and interruptible_sleep(interval, stop_listener):
                        print("\nBroadcast stopped by key press.")
                        return

                print(f"EOF reached (cycle {cycle}: {len(frames)} frames, total: {sent_total}) -> looping...")
                if eof_pause > 0 and interruptible_sleep(eof_pause, stop_listener):
                    print("\nBroadcast stopped by key press.")
                    return
    except KeyboardInterrupt:
        print("\nBroadcast stopped (Ctrl+C).")
    finally:
        sock.close()


def main() -> None:
    """Keep returning to the file menu until the user chooses Quit."""
    while True:
        selected_file = select_file_from_menu(get_script_directory())
        if selected_file is None:
            print("Exiting.")
            return

        frames = read_file_frames(selected_file)
        if not load_and_preview(frames, selected_file):
            print("Broadcast cancelled; returning to file menu.")
            continue

        ip_input = input("Broadcast IP [Enter for <broadcast>]: ").strip()
        broadcast_ip = ip_input if ip_input else "<broadcast>"
        interval_input = input("Delay between frames in seconds [Enter for 0.02]: ").strip()
        try:
            interval = float(interval_input) if interval_input else 0.02
        except ValueError:
            interval = 0.02
        eof_input = input("Pause at EOF before looping in seconds [Enter for 1.0]: ").strip()
        try:
            eof_pause = float(eof_input) if eof_input else 1.0
        except ValueError:
            eof_pause = 1.0

        broadcast_gdl90_loop(
            frames=frames,
            file_path=selected_file,
            port=4000,
            broadcast_ip=broadcast_ip,
            interval=max(0.0, interval),
            eof_pause=max(0.0, eof_pause),
        )
        print("\nReturning to file selection menu...")


if __name__ == "__main__":
    main()


