# IcePilot

IcePilot is an autopilot HAT for the Raspberry Pi 4, running QNX SDP 8 and
ArduPilot Rover. An iCE5LP4K (iCE40 Ultra) FPGA on the HAT drives 16 servo
or GPIO channels, the RC input, the safety switch and LED, the buzzer and an
RGB status LED, and talks to the Raspberry Pi over SPI6 with one interrupt
line. Connector pinouts and parameters follow the Cube, so that what works on
a Cube works on IcePilot.

This hwdef describes rev A, from its final schematic (2026-11-22). The
schematic is in the KiCad project `hardware/kicad/IcePilot/` of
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
at 0x30 cannot be used with it. Sensor rotations are `ROTATION_NONE` until
they are checked on an assembled board.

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

Pins 4 and 5 give ArduPilot's board voltage and servo rail voltage, sent in
`SYS_STATUS` and `POWER_STATUS`, logged in `POWR`, and checked at arming
against `BRD_VBUS_MIN` and `BRD_VSERVO_MIN`.

The battery monitor defaults to analog voltage and current on the POWER port
(`BATT_MONITOR` 4, `BATT_VOLT_PIN` 2, `BATT_CURR_PIN` 3), with the Cube's
default scaling (`BATT_VOLT_MULT` 10.1, `BATT_AMP_PERVLT` 17.0). Set these
for the power module used.

## FPGA

The FPGA's gateware (protocol 2.0) is driven by `QNX::IcePilotFPGA`
(`libraries/AP_HAL_QNX/IcePilotFPGA.h`), which the HAL drivers share:

| What                 | ArduPilot                                                   |
|----------------------|-------------------------------------------------------------|
| 16 servo outputs     | `SERVO1` to `SERVO16`, PWM at a fixed 50 Hz                 |
| RC input pin         | PPM, decoded by the FPGA (serial receivers also work)       |
| Safety button, LED   | As on a Cube: `BRD_SAFETY_DEFLT`, `BRD_SAFETYOPTION`, `BRD_SAFETY_MASK` |
| Buzzer               | `ToneAlarm` (`NTF_BUZZ_TYPES`)                               |
| RGB LED              | `DiscreteRGBLed`, on/off per colour (`NTF_LED_TYPES`)        |
| GPIO pins            | 70 safety LED, 71 to 73 RGB red, green, blue, 74 safety button |

The boot image loads the FPGA (`icepilot-fpga-boot`) before ArduPilot
starts; `icepilot-fpga-probe` checks the SPI link. For a bench test of
everything above, without a vehicle, build and run the example:

```bash
./waf --targets examples/IcePilotFPGA
```

It plays a scale, cycles the RGB LED and blinks the safety LED, prints the
button, the PPM channels and the FPGA's status every second, and drives
the outputs (the PPM channels, or a sweep); the safety button toggles
safety. Remove the propellers.

## Not supported yet

Through the FPGA, until a later protocol: DShot and OneShot, output rates
other than 50 Hz, GPIO pins 50 to 65 (the channels as GPIO, as the Cube's
AUX pins), SBUS or CRSF on the RC input pin, and dimming the RGB LED. Also
not supported: reflashing the FPGA from ArduPilot, and CAN.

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
