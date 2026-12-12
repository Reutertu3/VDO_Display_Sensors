<div align="center">

# VDO Display Sensors

**ESP32-C3 sensor bridge with GPS/IMU speed fusion for the [VDO ESP32-S3 Display](https://github.com/Reutertu3/VDO_ESP32S3_Display)**

![ESP32-C3](https://img.shields.io/badge/MCU-ESP32--C3-E7352C?logo=espressif&logoColor=white)
![PlatformIO](https://img.shields.io/badge/PlatformIO-espressif32%406.10.0-F5822A?logo=platformio&logoColor=white)
![Framework](https://img.shields.io/badge/framework-Arduino-00979D?logo=arduino&logoColor=white)
![GPS](https://img.shields.io/badge/GPS-u--blox%20UBX%20NAV--PVT-0A5CA8)
![IMU](https://img.shields.io/badge/IMU-Bosch%20BMI160-EA0016)
![Output](https://img.shields.io/badge/output-10%20Hz%20ASCII-blue)
![License](https://img.shields.io/badge/license-Apache%202.0-green)

</div>

---

## Contents

1. [Description](#1-description)
2. [Hardware](#2-hardware)
3. [Wiring](#3-wiring)
4. [Software architecture](#4-software-architecture)
5. [UART protocol](#5-uart-protocol)
6. [Speed fusion](#6-speed-fusion)
7. [Analog sensors](#7-analog-sensors)
8. [Procedures](#8-procedures)
9. [Configuration](#9-configuration)
10. [Troubleshooting](#10-troubleshooting)
11. [Project structure](#11-project-structure)
12. [License](#12-license)

---

## 1 Description

This firmware reads the vehicle sensors and sends the values to the VDO display.
It sends one line on a UART every 100 ms.

| Data | Source | Key | Unit |
|:-----|:-------|:----|:-----|
| Speed | GPS + IMU, fused | `SPD` | km/h |
| GPS fix | GPS | `GPS` | 0 / 1 |
| Oil temperature | Bosch combined sensor, NTC | `OIL` | °C |
| Oil pressure | Bosch combined sensor, 0.5…4.5 V | `OIP` | bar |
| Coolant temperature | NTC sender | `WTR` | °C |
| Battery voltage | Voltage divider | `BAT` | V |

**Main features**

- 🛰️ **UBX GPS.** The firmware reads u-blox NAV-PVT frames and checks their checksum. It ignores NMEA and all other frames.
- 🧭 **Fused speed.** A Kalman filter combines GPS speed and IMU acceleration. The GPS speed accuracy (`sAcc`) sets the weight of each GPS value.
- 🚇 **Dead reckoning.** When GPS is lost (tunnel, garage), the IMU keeps the speed up to date. The filter learns the IMU bias while GPS is good.
- ⛰️ **Slope compensation.** A gyro-based pitch filter removes gravity from the acceleration. Hills, ramps and a tilted mount do not change the speed.
- 🔧 **Configurable sensors.** All pins and calibration values are in one file. A new sensor is one line in a table.
- 🛡️ **Safe values.** The firmware does not send a value from an open or shorted sensor. The display then keeps its last valid value.
- 🧪 **PC test.** The parser, the filters, the protocol and the sensor math run on a PC without hardware.

> [!NOTE]
> The display ignores keys that it does not know. At the moment, the display has no gauge for `OIP`.

---

## 2 Hardware

| Part | Function |
|:-----|:---------|
| LOLIN C3 Mini (ESP32-C3) | Sensor bridge, this firmware |
| u-blox GPS module (M8, M9 or M10) | Position and speed, UBX protocol |
| Bosch BMI160 | 3-axis accelerometer and 3-axis gyro, I2C |
| Bosch combined pressure/temperature sensor (for example 0 261 230 340) | Oil temperature (NTC) and oil pressure (0.5…4.5 V) |
| NTC temperature sender | Coolant temperature |
| JC8048W550 with VDO firmware | Display, receives the data |

> [!IMPORTANT]
> The ESP32-C3 can only use **ADC1 (GPIO0…GPIO4)** for analog inputs. ADC2 is not reliable on the C3.
> At 11 dB attenuation the input range is approximately **0…2.5 V**. Scale all analog inputs below this voltage.

---

## 3 Wiring

### 3.1 Pin assignment

| Signal | C3 pin | Note |
|:-------|:------:|:-----|
| **Display TX** → display IO17 (connector P4, pin 3) | **21** | UART0, TX only |
| GPS TX → C3 RX | 6 | UART1 |
| C3 TX → GPS RX | 7 | UART1, for the configuration commands |
| BMI160 SDA | 8 | I2C, 400 kHz |
| BMI160 SCL | 10 | I2C |
| Bosch NTC (oil temperature) | 0 | 1 kΩ pull-up to 3.3 V |
| Bosch pressure output | 1 | 1:2 divider (10 k / 10 k) |
| Coolant NTC | 3 | 1 kΩ pull-up to 3.3 V |
| Battery voltage | 4 | 100 k / 15 k divider (19 V → 2.5 V) |
| *(not used)* | 2 | Strapping pin, must be high at reset |

Connect GND of all parts together.

> [!WARNING]
> **GPIO2, GPIO8 and GPIO9 are strapping pins.** Do not connect an analog divider to GPIO2. A divider can pull it low and then the board does not start.
> GPIO8 is safe for I2C SDA, because the I2C pull-up keeps it high.

### 3.2 Analog input circuits

```
  NTC temperature (OIL, WTR)        Bosch pressure (OIP)            Battery (BAT)

  3.3 V ──┐                         Sensor OUT ──┐                  +12 V ──┐
          │                         (0.5…4.5 V)  │                          │
        [1 k]  pull-up                         [10 k]                    [100 k]
          │                                      │                          │
          ├─────────► GPIO0 / GPIO3              ├─────────► GPIO1          ├─────────► GPIO4
          │                                      │                          │
        [NTC]  sensor                          [10 k]                     [15 k]
          │                                      │                          │
  GND ────┘                         GND ─────────┘                  GND ────┘
```

Add a 100 nF capacitor from each ADC pin to GND against ignition noise.

### 3.3 BMI160 orientation

The firmware must know how the BMI160 sits in the vehicle.
Set the sensor axis that points to the **vehicle front** and the sensor axis that points **up** (refer to [9.3](#93-imu)).
The firmware calculates the third axis.

```
        up  (IMU_UP_AXIS, IMU_UP_SIGN)
         ▲
         │
         │
         └──────────►  front  (IMU_FORWARD_AXIS, IMU_FORWARD_SIGN)
        ╱
       ╱
      ▼
    left  (calculated: up × front)
```

The mount does not have to be level. The pitch filter measures the tilt.

---

## 4 Software architecture

One loop runs every 10 ms (100 Hz). There are no extra tasks and no mutexes.

```mermaid
flowchart LR
    gps[("u-blox GPS<br/>UART1")] -- "NAV-PVT" --> ubx["ubx.cpp<br/>frame parser"]
    imu[("BMI160<br/>I2C")] -- "accel + gyro" --> pitch["imu.cpp + pitch.h<br/>gravity removal"]
    ubx -- "GPS speed, sAcc" --> fusion["fusion.h<br/>Kalman filter"]
    ubx -- "GPS acceleration<br/>(reference)" --> pitch
    pitch -- "forward acceleration" --> fusion
    adc[("ADC1<br/>GPIO0…4")] --> sensors["sensors.cpp<br/>conversion + filter"]
    fusion -- "speed" --> proto["protocol.h<br/>line + checksum"]
    sensors -- "OIL, OIP, WTR, BAT" --> proto
    proto -- "10 Hz" --> disp[("Display<br/>UART0 TX")]
```

| Period | Step |
|:-------|:-----|
| 10 ms | Read the IMU, update the pitch, predict the speed |
| 10 ms | Read all GPS bytes. For each NAV-PVT with fix, update the speed |
| 100 ms | Read the analog sensors, send one line to the display |

---

## 5 UART protocol

The display defines the protocol (`main/serialdata.h` in the display repository).

| Parameter | Value |
|:----------|:------|
| Interface | UART0 TX on GPIO21 |
| Format | 115200 baud, 8 data bits, no parity, 1 stop bit |
| Encoding | ASCII, one message per line, line end `\n` |
| Syntax | `KEY=VALUE[,KEY=VALUE...]*HH` |
| Checksum | `HH` = two hex digits, XOR of all bytes before `*` |
| Maximum line length | 127 characters |
| Rate | 10 Hz (`SEND_PERIOD_MS`) |

**Example**

```
SPD=87.5,GPS=1,OIL=104.5,OIP=4.2,WTR=91.0,BAT=13.9*15
```

| Key | Range on the display | Sent when |
|:----|:---------------------|:----------|
| `SPD` | 0…400 km/h | Always |
| `GPS` | 0 / 1 | Always. 1 = valid fix in the last `GPS_TIMEOUT_MS` |
| `OIL`, `WTR` | −40…200 °C | Sensor enabled and reading valid |
| `BAT` | 0…40 V | Sensor enabled and reading valid |
| `OIP` | *(ignored by the display)* | Sensor enabled and reading valid |

> [!TIP]
> The ESP32-C3 boot ROM also writes its boot log on GPIO21. The display rejects these lines, because they contain no valid keys.

---

## 6 Speed fusion

### 6.1 Kalman filter (`src/fusion.h`)

The filter has two states: the speed $v$ and the IMU acceleration bias $b$.

| Step | When | Operation |
|:-----|:-----|:----------|
| Predict | Every 10 ms | $v \leftarrow v + (a_{imu} - b)\,\Delta t$ |
| Update | Each NAV-PVT with fix | Correct $v$ and $b$ towards the GPS ground speed. Weight $1/\sigma^2$, with $\sigma$ = NAV-PVT `sAcc` |

- **With GPS**, the filter learns $b$. Thus the IMU alone drifts slowly when GPS is lost.
- **Without GPS**, only the IMU changes the speed (dead reckoning). The line sends `GPS=0`.
- **Without IMU** (`IMU_ENABLED 0` or BMI160 not found), the speed holds its last value while GPS is lost.
- The speed is never negative. NAV-PVT `gSpeed` is a magnitude. The firmware does not detect reverse.

### 6.2 Pitch and gravity removal (`src/pitch.h`)

On a slope, the accelerometer also measures a part of gravity. The firmware removes it with the pitch angle $\theta$ (nose up = positive):

$$a_{forward} = f_x - g \sin\theta$$

A complementary filter calculates $\theta$:

| Source | Operation |
|:-------|:----------|
| Gyro | $\theta \leftarrow \theta - \omega_y\,\Delta t$. Fast. It follows ramps and hills immediately. |
| Accelerometer | $\theta \rightarrow \operatorname{atan2}(f_x - a_{GPS},\ f_z)$ with the time constant `IMU_PITCH_TAU`. It removes the gyro drift. |

- $a_{GPS}$ is the vehicle acceleration from two consecutive GPS speeds. With it, the filter can tell braking from a downhill slope.
- **Without GPS**, the accelerometer correction stops. The pitch then runs on the gyro alone.
- $\theta$ contains the mount tilt and the road slope together. A mount calibration is not necessary.
- At start, the firmware measures the gyro bias for 1 s (`IMU_CAL_SAMPLES`). **Keep the vehicle still** during this time.

> [!NOTE]
> The pitch filter does not calculate roll. Strong lean in fast corners (motorcycle, soft suspension) gives a small error.

---

## 7 Analog sensors

### 7.1 Conversion

| Sensor | Function | Equation |
|:-------|:---------|:---------|
| NTC (`OIL`, `WTR`) | `ntc_temp_c()` | $R = R_{pull} \cdot \dfrac{U}{U_{ref} - U}$, $\quad T = \left(\dfrac{1}{298.15} + \dfrac{\ln(R/R_{25})}{\beta}\right)^{-1} - 273.15$ |
| Pressure (`OIP`) | `linear_sensor()` | $p = p_0 + (U/k - U_0)\,\dfrac{p_1 - p_0}{U_1 - U_0}$, with $k$ = divider ratio |
| Battery (`BAT`) | Inline in `SENSORS[]` | $U_{bat} = U / k \cdot$ `BAT_CAL` |

- The ADC uses `analogReadMilliVolts()`. This function applies the eFuse calibration of the chip.
- An exponential filter smooths each value (`ADC_FILTER_ALPHA`).
- **Fault detection:** an open or shorted NTC gives no value. A pressure signal below half of the live zero (broken wire) gives no value. The firmware then does not send the key.

> [!IMPORTANT]
> The NTC values (`R25`, `BETA`) and the pressure range (`P0`, `P1`) in `config.h` are **placeholders**.
> Take the correct values from the data sheet of your sensor part number.
> To get the Beta value, use two points of the data sheet table: $\beta = \ln(R_1/R_2) \,/\, (1/T_1 - 1/T_2)$, with $T$ in kelvin.

### 7.2 Add a sensor

1. Add the pin and the calibration values to `src/config.h`. Use an ADC1 pin (GPIO0, 1, 3 or 4).
2. Add one line to `SENSORS[]` in `src/sensors.cpp`:

   ```cpp
   { "KEY", MY_SENSOR_PIN, [](float mv) { return /* millivolts -> value */; } },
   ```

3. If the display must show the value, add the key to `FIELDS[]` in the display firmware (`main/serialdata.c`).

To disable a sensor, set its pin to `-1`. The firmware then does not send its key.

---

## 8 Procedures

### 8.1 Build and flash the firmware

1. Install [PlatformIO](https://platformio.org/).
2. Connect the LOLIN C3 Mini with USB.
3. Build and flash:

   ```sh
   pio run -t upload
   ```

### 8.2 First start

1. In the display firmware, set `SERIAL_DEMO_MODE` to `0` (`main/config.h`). Flash the display.
2. Connect the wiring (refer to [3](#3-wiring)).
3. Set `GPS_BAUD` to the baud rate of your GPS module. Factory default: often 9600 (M8) or 38400 (M10).
4. Set `IMU_I2C_ADDR`, `IMU_FORWARD_AXIS`/`_SIGN` and `IMU_UP_AXIS`/`_SIGN` (refer to [9.3](#93-imu)).
5. Flash the firmware. Keep the vehicle still for 2 s after power-on.
6. Open the debug log (refer to [8.3](#83-read-the-debug-log)). Make sure that:
   - `BMI160 ready, pitch …` shows approximately the tilt of the mount.
   - A `TX SPD=…` line comes each second.
   - `GPS=1` comes when the GPS has a fix.

### 8.3 Read the debug log

The log goes to the USB CDC port of the C3 (Linux: `/dev/ttyACM0`).

```sh
pio device monitor -b 115200
```

Each second, the log shows the sent line, the pitch and the learned IMU bias:

```
[ 12345][I][main.cpp:113] send_line(): [bridge] TX SPD=48.3,GPS=1,OIL=92.4,OIP=3.1,WTR=88.0,BAT=14.1*2C
[ 12345][I][main.cpp:115] send_line(): [bridge] pitch 2.4 deg, accel bias 0.032 m/s^2
```

To see each NAV-PVT frame, set `-DCORE_DEBUG_LEVEL=4` in `platformio.ini`.

### 8.4 Check the IMU orientation

1. Drive slowly up a ramp. The pitch in the log must **increase**. If it decreases, change `IMU_UP_SIGN` or the axis.
2. Accelerate on a flat road. The speed must increase smoothly. If the speed jumps back at each GPS update, change `IMU_FORWARD_SIGN`.

### 8.5 Test on a PC

The parser, the filters, the protocol and the sensor math have no Arduino dependencies.

```sh
g++ -std=c++17 -Wall -Isrc test/host_test.cpp src/ubx.cpp -o /tmp/host_test && /tmp/host_test
```

Expected result: `host_test: all passed`.

---

## 9 Configuration

All settings are in `src/config.h`.

### 9.1 Display link and GPS

| Setting | Default | Description |
|:--------|:--------|:------------|
| `DISPLAY_UART_NUM` / `DISPLAY_TX_PIN` | 0 / 21 | UART to the display |
| `DISPLAY_BAUD` | 115200 | Must agree with `SERIAL_BAUD_RATE` of the display |
| `SEND_PERIOD_MS` | 100 | Line rate (10 Hz) |
| `GPS_UART_NUM` / `GPS_RX_PIN` / `GPS_TX_PIN` | 1 / 6 / 7 | UART to the GPS |
| `GPS_BAUD` | 115200 | Must agree with the baud rate stored in the GPS module |
| `GPS_CONFIGURE` | 1 | At start, enable NAV-PVT and set the rate. RAM only, M8 and M9/M10 commands |
| `GPS_RATE_MS` | 100 | Navigation rate. For an M8 with all GNSS, 200 ms is safer |
| `GPS_TIMEOUT_MS` | 1500 | Time without a valid fix before `GPS=0` |
| `GPS_MIN_FIX` | 3 | Minimum `fixType` (2 = 2D, 3 = 3D) |

### 9.2 Speed fusion

| Setting | Default | Description |
|:--------|:--------|:------------|
| `FUSION_ACCEL_NOISE` | 0.5 m/s² | IMU acceleration noise. Higher = trust the GPS more |
| `FUSION_BIAS_DRIFT` | 0.01 m/s²/√s | How fast the IMU bias can change |
| `FUSION_NO_IMU_NOISE` | 3.0 m/s² | Assumed vehicle acceleration without IMU |
| `FUSION_MIN_SACC` | 0.1 m/s | Lower limit for the GPS speed accuracy |

### 9.3 IMU

| Setting | Default | Description |
|:--------|:--------|:------------|
| `IMU_ENABLED` | 1 | 0 = no IMU, speed from GPS only |
| `IMU_PERIOD_MS` | 10 | Loop period. The BMI160 runs at 100 Hz |
| `IMU_SDA_PIN` / `IMU_SCL_PIN` | 8 / 10 | I2C pins |
| `IMU_I2C_ADDR` | 0x69 | 0x68 if SDO is connected to GND |
| `IMU_FORWARD_AXIS` / `IMU_FORWARD_SIGN` | 0 (X) / +1 | Sensor axis to the vehicle front |
| `IMU_UP_AXIS` / `IMU_UP_SIGN` | 2 (Z) / +1 | Sensor axis that points up |
| `IMU_CAL_SAMPLES` | 100 | Gyro bias samples at start (1 s) |
| `IMU_PITCH_TAU` | 5.0 s | Pitch filter time constant. Longer = trust the gyro more |

### 9.4 Analog sensors

| Setting | Default | Description |
|:--------|:--------|:------------|
| `ADC_FILTER_ALPHA` | 0.2 | Smoothing per read. 1 = no filter |
| `NTC_VREF_MV` | 3300 | Supply of the NTC pull-ups |
| `BOSCH_TEMP_PIN`, `BOSCH_TEMP_PULLUP_OHM` | 0, 1000 Ω | Oil temperature input |
| `BOSCH_NTC_R25`, `BOSCH_NTC_BETA` | 2057 Ω, 3500 | NTC data (**placeholder**) |
| `BOSCH_PRESS_PIN`, `BOSCH_PRESS_DIV` | 1, 0.5 | Oil pressure input and divider ratio |
| `BOSCH_PRESS_V0` / `BOSCH_PRESS_V1` | 0.5 V / 4.5 V | Output voltage at `P0` / `P1` |
| `BOSCH_PRESS_P0` / `BOSCH_PRESS_P1` | 0 / 10 bar | Pressure range (**placeholder**) |
| `WATER_TEMP_PIN`, `WATER_PULLUP_OHM` | 3, 1000 Ω | Coolant temperature input |
| `WATER_NTC_R25`, `WATER_NTC_BETA` | 2057 Ω, 3500 | NTC data (**placeholder**) |
| `BAT_PIN`, `BAT_DIV` | 4, 15/115 | Battery input and divider ratio |
| `BAT_CAL` | 1.00 | Trim factor: multimeter value / displayed value |
| `DEBUG_ENABLED` | 1 | Debug log on USB CDC |

---

## 10 Troubleshooting

| Problem | Possible cause | Remedy |
|:--------|:---------------|:-------|
| The display shows the demo sweep | Display in demo mode | Set `SERIAL_DEMO_MODE 0` in the display firmware |
| The display shows no values | Wrong wiring or no common GND | Connect C3 GPIO21 to display IO17, and GND to GND |
| `GPS=0` all the time | Wrong `GPS_BAUD` | Set the baud rate of the module. Try 9600 and 38400 |
| `GPS=0` all the time | No sky view | Put the antenna outside. The first fix can take some minutes |
| Log: `BMI160 not found at 0x69` | Other I2C address | Set `IMU_I2C_ADDR 0x68` |
| The speed drifts at standstill without GPS | The vehicle moved during the start | Restart with the vehicle still |
| The speed falls during acceleration | `IMU_FORWARD_SIGN` wrong | Change the sign |
| The pitch decreases on an uphill ramp | `IMU_UP_SIGN` or axis wrong | Change the sign or the axis |
| The board does not start | Divider on GPIO2 | Remove it. Use GPIO0, 1, 3 or 4 |
| Temperature wrong by a constant value | Placeholder NTC data | Set `R25` and `BETA` from the data sheet |
| Battery voltage wrong | Resistor tolerance | Set `BAT_CAL` = multimeter value / displayed value |

---

## 11 Project structure

```
.
├── platformio.ini          Board and build flags (LOLIN C3 Mini, Arduino)
├── src/
│   ├── config.h            All pins, rates and calibration values
│   ├── main.cpp            Setup, 10 ms loop, GPS configuration, line output
│   ├── ubx.h / ubx.cpp     UBX frame parser and NAV-PVT structure
│   ├── fusion.h            Kalman filter: speed and IMU bias
│   ├── pitch.h             Complementary pitch filter, gravity removal
│   ├── imu.cpp             BMI160 driver (I2C): accel, gyro, bias calibration
│   ├── sensors.h / .cpp    Analog sensor table, conversion math, filter
│   └── protocol.h          Display line format and checksum
└── test/
    └── host_test.cpp       PC test of parser, filters, protocol and sensor math
```

**Related project:** [VDO_ESP32S3_Display](https://github.com/Reutertu3/VDO_ESP32S3_Display) is the display firmware that receives the data.

---

## 12 License

Copyright 2026 M. Reuter.

The source code of this project is licensed under the [Apache License, Version 2.0](LICENSE).
