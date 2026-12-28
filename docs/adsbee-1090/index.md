# ADSBee 1090 Family

Receivers in the ADSBee 1090 family are built around a discrete Mode S receiver architecture with a custom RP2040 PIO-based decoder. These devices offer full-featured ground station level performance comparable to SDR-based receivers for a fraction of the power and size.

All receivers currently offered in the ADSBee 1090 family are capable of dual band reception (Mode S + UAT, including traffic and weather, or ADS-L), and many offer Remote ID reception and network capabilities (WiFi or Ethernet).

To get an ADSBee 1090 up and running, see the [Quick Start](../getting-started/quick-start.md).

## 1090U

Dual-band Mode S and UAT receiver with USB, UART, and WiFi connectivity options.

![ADSBee 1090U](../assets/adsbee-1090/2025-06-image-1024x663.png)

## m1090

Single-band solder-down receiver module for OEM applications.

Dual band RX / WiFi / Ethernet functionality available with additional components.

![ADSBee m1090](../assets/adsbee-1090/2025-06-image-2-e1749438381519-1024x549.png)

## Winglet

Tri-band Mode S, UAT, and 2.4GHz Remote ID receiver with USB, UART, WiFi, built-in battery, illuminated ePaper screen, membrane keypad, and sensors for electronic flight bag and high performance ground station applications. See the [ADSBee Winglet page](winglet.md).

![ADSBee Winglet](../assets/adsbee-1090/2026-07-adsbee-winglet-angle-right-552x1024.png){ width="300" }

## GS3M PoE

Dual-band Mode S and UAT industrial ground station with PoE.

![ADSBee GS3M PoE](../assets/adsbee-1090/2025-09-adsbee-gs3m-poe-pic-702x1024.png){ width="300" }

## Datasheet

Datasheets are available on GitHub:

- [ADSBee 1090 datasheet](https://github.com/PantsForBirds/adsbee/blob/main/word/exports/datasheet_adsbee_1090.pdf)
- [ADSBee 1090 firmware reference guide](https://github.com/PantsForBirds/adsbee/blob/main/word/exports/firmware_reference_guide_adsbee_1090.pdf)
- [ADSBee m1090 eval board datasheet](https://github.com/PantsForBirds/adsbee/blob/main/word/exports/datasheet_adsbee_m1090_eval_board.pdf)
- [ADSBee GS3M PoE datasheet](https://github.com/PantsForBirds/adsbee/blob/main/word/exports/datasheet_gs3m_poe.pdf)

## Software

- [ADSBee 1090 Web Console](https://adsbee.aero/console/1090): terminal, settings, firmware updates and a live map in the browser, over USB (Chrome or Edge) or the network ([source](https://github.com/PantsForBirds/adsbee/blob/main/software/adsbee_1090_console/README.md))
- [Building the firmware](https://github.com/PantsForBirds/adsbee/blob/main/firmware/README.md)

## Health string { #health-string }

`AT+HS?` answers with one short line that says how your ADSBee is doing. Paste it into a message when you ask for help: it holds no receiver ID, serial number, position, network name or address.

Send `AT+HS?` over USB, a serial port or the **Console** tab of the ADSBee's web page. To read the answer, paste it into **Health String** in the [ADSBee 1090 Web Console](https://adsbee.aero/console/1090), or run [`health_string.py`](https://github.com/PantsForBirds/adsbee/blob/main/firmware/scripts/health_string/health_string.py):

```
$ python3 health_string.py HS=A2W691CMwiiZhRIIJ0B7f0_NnH08X3H0e0E7LJ8ZG
LOOK HERE: The Wi-Fi signal is weak (-86 dBm).
LOOK HERE: Feeds not connected: 1, 5.
LOOK HERE: Feeds connected, but nothing sent: 6.
...
```

- It covers reception over the last 30 to 60 seconds, aircraft, trigger level, processor load, the ESP32 and the sub-GHz radio, the network, every feed, Remote ID, GNSS, and the cause of the last start.
- `LOOK HERE` lines name what needs attention. Without any, it says `OK`.
- It works while the ESP32 doesn't answer (over USB or a serial port), and reading it changes nothing.
- The last character is a check, so a damaged string is refused.
