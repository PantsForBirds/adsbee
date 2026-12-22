# ADSBee Winglet references

Datasheets and application notes for the parts on the ADSBee Winglet (an ADSBee 1090 with an e-paper UI, sensors and
an AHRS; firmware in `firmware/adsbee_1090/esp/main/winglet/`). Collected by Jason Kmec on the `jason/winglet` branch
(June-July 2026, `firmware/adsbee_1090/{esp,pico}/references/`). The GDL90 ICD is in `../GDL90/`.

| File | Part / topic | Used by |
|---|---|---|
| `GDEY027T91-FL02.pdf` | Good Display GDEY027T91-FL02, 2.7" 264x176 e-paper panel with front light | `winglet/peripherals/epd/epaper_display/` |
| `SSD1680.pdf` | Solomon Systech SSD1680 e-paper controller (in the panel) | `Display_EPD_W21_spi.*` |
| `lsm6dsv.pdf` | ST LSM6DSV 6-axis IMU datasheet | `winglet/peripherals/lsm6dsv*` |
| `an5907-lsm6dsv-finite-state-machine-stmicroelectronics.pdf` | ST AN5907, LSM6DSV finite state machine | `lsm6dsv*` |
| `an5922-lsm6dsv-6axis-imu-with-embedded-sensor-fusion-i3c-oiseis-for-smart-applications-stmicroelectronics.pdf` | ST AN5922, LSM6DSV application note (SFLP sensor fusion, sensor hub, FIFO) | `lsm6dsv*`, `sensor_fusion.*` |
| `lsm6dsv_quat_readout_workaround.c` | Example code for configuring and reading the LSM6DSV SFLP game rotation vector (quaternion). Reference only, not built; no licence header | `lsm6dsv.cpp` |
| `MMC5603NJDatasheetRev.B.pdf` | MEMSIC MMC5603NJ 3-axis magnetometer | `winglet/peripherals/mmc5603.*` |
| `MP2722GRH.pdf` | MPS MP2722 battery charger | `winglet/peripherals/mp2722.*` |
| `bq27427.pdf` | TI BQ27427 fuel gauge datasheet | `winglet/peripherals/bq27427.*` |
| `bq27427_TRM.pdf` | TI BQ27427 technical reference manual (commands, data memory) | `bq27427.*` |
| `MAX-M10S_DataSheet_UBX-20035208.pdf` | u-blox MAX-M10S GNSS module (on the RP2040's GNSS UART) | `pico/application/peripherals/gnss/` |
| `u-blox-M10-SPG-5.10_InterfaceDescription_UBX-21035062.pdf` | u-blox M10 SPG 5.10 interface description (UBX, NMEA, configuration keys) | `pico/application/peripherals/gnss/` |

`nxp_sensor_fusion/`: NXP Sensor Fusion Library documentation, background for the AHRS (`winglet/peripherals/
sensor_fusion.*`; the firmware uses x-io Fusion, not the NXP library).

| File | Topic |
|---|---|
| `AN5016.pdf` | NXP AN5016, Trigonometry approximations |
| `AN5017.pdf` | NXP AN5017, Aerospace, Android and Windows coordinate systems |
| `AN5018.pdf` | NXP AN5018, Basic Kalman filter theory |
| `AN5019.pdf` | NXP AN5019, Magnetic calibration algorithms |
| `AN5020.pdf` | NXP AN5020, Determining matrix eigenvalues and eigenvectors by Jacobi algorithm |
| `AN5021.pdf` | NXP AN5021, Calculation of orientation matrices from sensor data |
| `AN5022.pdf` | NXP AN5022, Quaternion algebra and rotations |
| `AN5023.pdf` | NXP AN5023, Sensor fusion Kalman filters |
| `AN5286.pdf` | NXP AN5286, Precision accelerometer calibration |
| `NSFK_DS.pdf` | NXP Sensor Fusion Library for Kinetis MCUs (library documentation) |
| `NSFK_Prod_UG.pdf` | NXP Sensor Fusion for Kinetis MCUs, user guide |
| `XSFLK_DS.pdf` | Freescale Sensor Fusion Library for Kinetis MCUs (the library's earlier edition) |

`../GDL90/GDL90_Public_ICD_RevA.pdf`: FAA GDL 90 Data Interface Specification (public ICD, rev A), the protocol of the
ADSBee 1090's GDL90 output (`firmware/common/comms/gdl90/`).
