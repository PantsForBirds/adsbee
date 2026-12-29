# Update ADSBee Firmware

These steps update the firmware on an ADSBee 1090. Firmware images are published on the [ADSBee Firmware Releases](https://github.com/PantsForBirds/adsbee/releases) page.

## Update via USB

1. Connect your ADSBee to a computer via a USB-C cable. Make sure to use a cable that has data wires, not just power!
2. Press the button labeled “BT” and keep it held down. Press and release the button labeled “RST”. Release the button labeled “BT”. The ADSBee 1090 should show up as a USB mass storage device.

    ![The ADSBee showing up as the RPI-RP2 USB mass storage device](../assets/guides/rpi-rp2-mass-storage.png)

3. Go to the [ADSBee Firmware Releases](https://github.com/PantsForBirds/adsbee/releases) page and download the most recent firmware release. All you need is the file ending in “.uf2” (e.g. “adsbee\_1090-0.9.1-rc7.uf2”, or “combined.uf2” in older releases).
4. Drag and drop the .uf2 file into the ADSBee USB mass storage device and wait for it to finish loading. The USB mass storage device should automatically eject when the firmware update is complete.
5. Leave the ADSBee plugged in to your computer while it updates the firmware stored on the ESP32. This should take about a minute; the indicator lights may do some funky things while the firmware is being upgraded. When the orange NETWORK LED begins flashing regularly (at about 5Hz), indicating stable communication between the RP2040 and the ESP32, the firmware update has completed and your device can be unplugged or used as usual.
6. Optional: Check your firmware version by [connecting to the CLI](../getting-started/quick-start.md#connect-to-cli) and sending `AT+DEVICE_INFO?`.

## Update via Network Bootloader

![The ADSBee web page with the Upload Firmware, Download Settings, and Restore Settings buttons](../assets/guides/2026-01-image-1-1024x919.png)

1. Open your device’s webpage (on the ADSBee’s access point or by accessing its IP address / hostname on your network).
2. Scroll down to the bottom of the page and click the “Download Settings” button. This will download all of the ADSBee’s configured settings as a text file of AT commands, called “adsbee\_2026-01-10T09-44-56-324Z.settings” or similar (the timestamp will be set to your local time when you downloaded the file). The file holds your Wi-Fi and MQTT passwords in clear text: keep it private.
3. Click the “Upload Firmware” button and select your firmware file (e.g. “adsbee\_1090-0.9.1-rc7.ota”, or “adsbee\_1090.ota” in older releases).
4. Wait for the device to erase its inactive firmware page and flash the contents of the .ota file. In rare occasions, the update may fail (network issues, etc). The device will not be “bricked”, simply refresh the page and try uploading again.
5. If settings have been wiped (e.g. a major settings version update has occurred), click the “Restore Settings” button to restore your settings using the .settings file you downloaded earlier. The page saves them at the end and lists any setting the device refused. If the file changes the device’s network settings, the page asks first and tells you where to find the device afterwards. Files saved by firmware older than 0.10.0 are incomplete: check the settings after restoring one.

## Check for updates

Newer firmware shows the installed version at the top right of the device's webpage and of the web consoles ([ADSBee 1090 Web Console](https://adsbee.aero/console/1090), [ADSBee 1421 Web Console](https://adsbee.aero/console/1421)), with a dot that tells whether an update is waiting. The page checks by itself when it loads (the consoles: when they connect) and a few times a day after that. It needs internet access in the browser.

| Dot | Meaning |
|---|---|
| gray | not checked, offline, or no valid OTA keys |
| spinning | checking or installing |
| green | up to date |
| amber, pulsing | update available |
| red | the check or the install failed |

1. Click the version. The dropdown shows the installed version and the newest stable release for this ADSBee: `✓ up to date`, or the new version with **⇣ Update**. **↻** checks again now.
2. Tick **RC** to see release candidates too. Release candidates have no guarantee of stability or of a clean migration to or from other firmware versions.
3. Click **⇣ Update**. The page downloads the file, checks its SHA-256 and runs the same update as Upload Firmware. Download your settings first, as above. When the ADSBee is back the page checks again.

The page identifies the ADSBee to the adsbee.aero firmware service with its unique ID, part code and OTA keys. It also tells the service when an update starts and whether it installed or failed.

An ADSBee without valid OTA keys (for example a self-built one) shows `⚠ no keys` and a link to the releases page; download the .ota file there and use Upload Firmware.

## Automatic updates

Off by default. When on, the ADSBee 1090 installs the firmware that the adsbee.aero firmware service recommends for it, with no browser involved. It needs internet access through WiFi station or Ethernet.

Turn it on with **Settings → System → Automatic Updates** on the device's webpage, or with `AT+AUTO_UPDATE=1` followed by `AT+SETTINGS=SAVE`. `AT+AUTO_UPDATE?` shows the setting. A settings reset and a firmware update from an older version both leave it off.

* **When.** The first check is a few minutes after power-up, then once a day.
* **What is sent to adsbee.aero.** The unique ID, the ESP32 MAC address, the part code, both OTA keys and the running firmware versions, over HTTPS, plus the state of an update (downloading, installed, failed). Nothing is sent while the setting is off.
* **What is installed.** Only the release the service recommends for this ADSBee, and an older one only when the service rolls it back. The ESP32 downloads the .ota file in small pieces, hands them to the RP2040 through the same path as Upload Firmware, and checks the file's SHA-256 before the new firmware may boot. The ADSBee then restarts once; feeds pause for about as long as with Upload Firmware.
* **When it fails.** The running firmware stays. A dropped connection resumes where it stopped. A failed update is tried at most 3 times a day.
* **Status.** The version dropdown at the top right of the webpage shows `⟳ auto`, with `downloading 42%`, `installing`, `failed`, `held` (the service paused updates for this ADSBee), `no keys` or `low memory`.

An ADSBee without valid OTA keys can't use automatic updates. An ADSBee 1090 without PSRAM that runs Ethernet, the WiFi access point and WiFi station all at once has too little free memory for the secure connection and shows `low memory`; turn off an interface it doesn't need.

## Building firmware from source

To build the firmware yourself, see the [firmware README](https://github.com/PantsForBirds/adsbee/blob/main/firmware/README.md) on GitHub. ADSBee 1421 firmware updates are covered on the [ADSBee m1421 page](../adsbee-1421/m1421.md#firmware-updates-from-your-host).
