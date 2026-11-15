# IcePilot

IcePilot is an autopilot HAT for the Raspberry Pi 4, running QNX SDP 8 and
ArduPilot Rover. An iCE5LP4K (iCE40 Ultra) FPGA on the HAT drives 16 servo
or GPIO channels, the RC input, the safety switch and LED, the buzzer and an
RGB status LED, and talks to the Raspberry Pi over SPI6 with one interrupt
line. Connector pinouts and parameters follow the Cube, so that what works on
a Cube works on IcePilot.

This hwdef describes rev A. Its schematic is in the KiCad project
`hardware/kicad/IcePilot/` of
[loulou784/IcePilot](https://github.com/loulou784/IcePilot), which is the
source of truth for the pin map. Rev A is not yet tested on hardware.

The board is still being ported. See the QNX port status in the top-level
`README.md` of the `qnx` branch.

## Devices

| Bus                     | Device                                     | ArduPilot driver           |
|-------------------------|--------------------------------------------|----------------------------|
| SPI0 CE0 (GPIO8)        | TDK ICM-40609-D, IMU1                      | `Invensensev3`             |
| SPI0 CE1 (GPIO7)        | Bosch BMI270, IMU2                         | `BMI270`                   |
| I2C1 0x47               | Bosch BMP581 barometer                     | `BMP581`                   |
| I2C6 0x30               | MEMSIC MMC5983MA compass                   | `MMC5XX3`                  |
| I2C6 0x48               | TI ADS1115 ADC, power monitoring           | `AnalogIn_ADS1115`         |
| I2C6                    | External I2C port, GPS1 port I2C pins      | GPS compasses (see hwdef)  |
| SPI6 CE0 (GPIO18)       | FPGA runtime SPI slave                     | None yet (3.5)             |
| SPI6 CE1 (GPIO27)       | Microchip MCP2518FD CAN FD controller      | None yet                   |
| UART5, `/dev/ser5`      | u-blox CAM-M8Q GNSS, PPS on GPIO26         | u-blox GPS                 |

I2C6 is both the HAT's bus and the external one, so the on-board compass is
declared in the hwdef before the external compasses, and an external compass
at 0x30 cannot be used with it. Sensor rotations are `ROTATION_NONE` until the
PCB is laid out.

## Serial ports

The ports follow the Cube's numbering. As on Linux boards, the device of each
port is given on the command line:

| ArduPilot | Connector               | QNX device  | Default protocol |
|-----------|-------------------------|-------------|------------------|
| SERIAL0   | MAVLink over TCP        | `tcp:...`   | MAVLink          |
| SERIAL1   | TELEM1                  | `/dev/ser3` | MAVLink          |
| SERIAL2   | DEBUG/TELEM2            | `/dev/ser1` | MAVLink          |
| SERIAL3   | GPS1                    | `/dev/ser2` | GPS              |
| SERIAL4   | On-board GNSS           | `/dev/ser5` | GPS              |

`/dev/ser1` is the QNX console by default; use it for SERIAL2 only once the
boot image no longer runs the console on it.

```bash
./ardurover --serial0 tcp:0.0.0.0:5760 --serial1 /dev/ser3 \
    --serial3 /dev/ser2 --serial4 /dev/ser5
```

The CAM-M8Q has no backup battery, so it starts cold at each power-up.

## Power monitoring

The ADS1115 reads, at its +-4.096 V range:

| ArduPilot pin | ADS1115 input | Signal                    | Scaling                                  |
|---------------|---------------|---------------------------|------------------------------------------|
| 2             | AIN0          | POWER port voltage pin    | Power module's `BATT_VOLT_MULT`          |
| 3             | AIN1          | POWER port current pin    | Power module's `BATT_AMP_PERVLT`         |
| 4             | AIN2          | `+5V` board rail          | 10k/10k divider, times 2                 |
| 5             | AIN3          | `VIN_SERVO` servo rail    | 10k/10k divider, times 2                 |

The battery monitor defaults to analog voltage and current on the POWER port
(`BATT_MONITOR` 4, `BATT_VOLT_PIN` 2, `BATT_CURR_PIN` 3), with the Cube's
default scaling (`BATT_VOLT_MULT` 10.1, `BATT_AMP_PERVLT` 17.0). Set these
for the power module used.

## Not supported yet

Through the FPGA, once its register protocol is defined (3.5 to 3.8, 3.12):
servo and motor outputs (`SERVO1` to `SERVO16`, and GPIO pins 50 to 65, as
the Cube's AUX pins), RC input, the safety switch and LED, the buzzer and the
RGB LED. Also not supported: loading and reflashing the FPGA bitstream (done
by the boot image), and CAN.

## Building

Source the QNX SDP environment first, so that the `ntoaarch64` compilers are on
`PATH`:

```bash
source ~/qnx800/qnxsdp-env.sh
./waf configure --board icepilot
./waf rover
```

The binary is `build/icepilot/bin/ardurover`. The other vehicles build the
same way, eg. `./waf copter`.
