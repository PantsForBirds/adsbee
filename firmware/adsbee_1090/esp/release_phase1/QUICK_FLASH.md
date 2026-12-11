# Quick Flash Guide - Phase 1 Release

## 🚀 Fast Flashing (3-5 minutes)

### On Windows with esptool.py

```batch
REM Set device COM port
set COM_PORT=COM3

REM Flash all three binaries
esptool.py -p %COM_PORT% -b 460800 write_flash ^
  0x0 bootloader.bin ^
  0x8000 partition-table.bin ^
  0x10000 adsbee_esp.bin
```

### On Linux/Mac with esptool.py

```bash
# Set device port
PORT=/dev/ttyUSB0

# Flash all three binaries
esptool.py -p $PORT -b 460800 write_flash \
  0x0 bootloader.bin \
  0x8000 partition-table.bin \
  0x10000 adsbee_esp.bin
```

### Using Python one-liner

```bash
python -m esptool -p COM3 -b 460800 write_flash 0x0 bootloader.bin 0x8000 partition-table.bin 0x10000 adsbee_esp.bin
```

---

## ✅ Verification

After flashing, the device should:
1. Reboot automatically
2. Connect to WiFi
3. Show IP address in serial output
4. Ready for Skydemon connection in 15-30 seconds

Check serial output:
```bash
idf.py -p COM3 monitor
```
(Press Ctrl+] to exit)

---

## 📊 Expected Result

After flashing and testing with Skydemon:
- ✅ Aircraft traffic displays continuously
- ✅ No intermittent disappearances  
- ✅ Smooth position updates
- ✅ 10-15 packets per second
- ✅ <100ms delivery latency

---

## ⚡ Troubleshooting

**Device doesn't respond after flashing?**
- Press RST button on device
- Wait 5 seconds
- Try connecting again

**esptool.py not found?**
```bash
pip install esptool
```

**Permission denied on /dev/ttyUSB0 (Linux)?**
```bash
sudo chmod 666 /dev/ttyUSB0
# or
sudo usermod -a -G dialout $USER
```

**Still having issues?**
See RELEASE_NOTES.md for detailed troubleshooting

---

Done! 🎉
