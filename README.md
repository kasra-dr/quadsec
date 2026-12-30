# QuadESC

Bench-test firmware for a quadcopter ESC/sensor rig on ESP32-S3. Serial-command driven. Not flight firmware.

## Safety

- PROPELLERS OFF for all bench testing.
- Never drive motors directly from GPIO. ESCs only.
- ESC arming is time-based only. Confirm arming tones by ear before any test.
- PID gains are illustrative and unvalidated on a real frame.
- GPS and ToF are diagnostics only. They never feed motor control.
- `PWM_FAULT` latches. Disconnect the battery and reset the board.

## Hardware

- ESP32-S3, Arduino-ESP32 Core 3.x
- 4x conventional unidirectional ESC, 50 Hz PWM
- IMU: MPU6050 / MPU6500 / MPU925x (I2C, auto-probed at 0x68 / 0x69 / 0x71)
- GPS: NMEA UART, 9600 baud
- Range sensor: VL53L0X (I2C 0x29) or GY-53 (UART)

## Pinout

| Function | GPIO |
|---|---|
| M1 FL (CW) | 5 |
| M2 FR (CCW) | 6 |
| M3 RR (CW) | 7 |
| M4 RL (CCW) | 11 |
| I2C SDA | 8 |
| I2C SCL | 9 |
| GPS RX / TX | 18 / 21 |
| ToF RX / TX | 16 / 17 |

Frame convention: X forward, Y left, Z up. IMU mounted level in this orientation. X mixer.

## Libraries

- TinyGPSPlus
- Adafruit_VL53L0X (+ Adafruit BusIO)
- Wire, WiFi and WiFiUdp (bundled)

## Build

1. Sketch must stay in a folder named `quadsec/`.
2. Arduino IDE > Board: ESP32S3 Dev Module.
3. USB CDC On Boot: Enabled.
4. Upload, open Serial Monitor at 115200, line ending: Newline.

## Serial Protocol

- 115200 baud, newline-terminated, case-insensitive.
- Max line length 79 chars. Overflow triggers a stop.
- `!` acts immediately at character level. No newline needed.
- Serial status and sensor logs every 2 s while enabled. UDP diagnostics also print every 2 s during network publishing.

## Commands

### Core

| Command | Action |
|---|---|
| `A` / `ARM` | 1000 us for 4 s, then READY |
| `STOP` / `S` / `D` | Idle all ESCs, disarm |
| `!` | Emergency stop, immediate |
| `STATUS` | State report and PWM readback |
| `PING` | Replies `PONG` |
| `LOG 0` / `LOG 1` | Serial status logging off / on |
| `HELP` / `H` | Command list |

### Manual and Motor Test

Start from READY. Power argument is 0-100 percent, mapped to 1000-2000 us (command range, not a validated safe operating range).

| Command | Action |
|---|---|
| `T` | All motors 1150 us, 10 s |
| `1` | All motors 1150 us, 10 s |
| `2` | All motors 1250 us, 10 s |
| `3` | All motors 1400 us, 10 s |
| `M <1-4> <pct>` | Single motor, 10 s |
| `ALL <pct>` | All motors, 10 s |
| `PULSE <1000-2000>` | All motors, direct us, 10 s |
| `UP <0-5>` / `DOWN <0-5>` | Step throttle in percentage points, 10 s |
| `+` / `-` | Step 2.5 points (25 us), 10 s |

### Stabilized

| Command | Action |
|---|---|
| `CAL` | Gyro bias + level check. DISARMED or READY only |
| `STAB` | Enter stabilized at zero throttle. Needs READY + CAL + level |
| `SET <thr> <roll> <pitch> <yaw>` | thr 0-30, roll/pitch +/-10 deg, yaw +/-30 deg/s |
| `BENCH <thr> <roll> <pitch> <yaw>` | Same, 10 s cutoff |
| `K` | Keepalive. 1 s timeout otherwise stops |

### Sensors

Idle only: DISARMED, READY, or PWM_FAULT.

| Command | Action |
|---|---|
| `SENS INIT` | Init GPS + IMU |
| `IMU INIT` / `GPS INIT` | Init individually |
| `SCAN` | I2C bus scan |
| `TOF I2C` | VL53L0X at 0x29 |
| `TOF UART 9600` / `TOF UART 115200` | GY-53 continuous mode |
| `TOF OFF` | Disable range sensor |
| `SENS` / `IMU` / `GPS` / `TOF` | Print current readings |
| `SENS LOG 0` / `SENS LOG 1` | Periodic sensor dump off / on |

## Wi-Fi Sensor Telemetry

The ESP32-S3 exposes read-only sensor telemetry through a Wi-Fi access point and UDP broadcast. Network telemetry is intended for idle bench diagnostics with motor power disconnected.

| Setting | Value |
|---|---|
| SSID | `DroneTelemetry` |
| ESP32 address | `192.168.4.1` |
| Broadcast address | `192.168.4.255` |
| Local UDP source port | `5006` |
| Wi-Fi channel / max clients | 6 / 4 |
| Destination UDP port | `5008` |
| Nominal publish rate | 10 Hz |
| Payload | JSON |

Telemetry includes MPU6050 acceleration, angular velocity, roll, pitch and temperature, NEO-6M GPS fix and position data, and ToF distance. Unavailable readings are represented by `null`. Absolute yaw is unavailable.

### Desktop GUI and Receiver

1. Open `quadsec.ino` in Arduino IDE. `Telemetry.h` is included automatically in the firmware build.
2. Upload the firmware. With motor power disconnected, send `STOP`, `SENS INIT` and the appropriate ToF initialization command through Serial Monitor.
3. Connect the receiving computer to `DroneTelemetry` using the password configured in the firmware.
4. From the repository root, run (Python with Tkinter required):

```bash
cd gui
python -m pip install -r requirements.txt
python gui.py
```

The GUI displays acceleration, gyroscope, gravity-based roll/pitch and ToF plots, GPS information, temperature and connection status. It writes `telemetry.csv` in the working directory, overwriting it on each launch. An independent receiving node can run:

```bash
python receiver.py
```

The receiver is not required by the GUI. Run the two programs on separate receiving nodes, or run only one at a time on the same computer. To change the destination port, keep the firmware, GUI and receiver port settings consistent. Allow inbound UDP on that port in the host firewall.

Serial output is independent of UDP delivery. An offline GUI or a receiver waiting without output indicates that network reception has not been established. UDP reception has been confirmed with `receiver.py`; GUI rendering on the target system remains to be verified. Network publishing is limited to DISARMED and READY.

## Modes

`DISARMED` > `ARMING` > `READY` > `MANUAL` / `MOTOR_TEST` / `ARMED` (reported as STABILIZED).
`PWM_FAULT` is a latched fault state.

## Limits

| Parameter | Value |
|---|---|
| Output range | 1000-2000 us (manual command range); stabilized output capped at 40% |
| `SET` collective cap | 30% |
| Control loop | 250 Hz target |
| ESC output rate | 50 Hz |
| Throttle ramp | `RAMP_PER_SEC` |
| Stabilized link timeout | 1000 ms |
| Tilt fault threshold | 40 deg |
| Minimum control throttle | 6% |
| Control deadline guard | 20 ms |

## Known Issues

- Wi-Fi clients must remain connected to the ESP32 access point even though it provides no internet access. Check `Clients` in the UDP serial log.

- **ESC resets at high throttle.** Raising the output cap past roughly 1560 us causes 2-3 of 4 ESCs to brown out. Each motor peaks near 4 A, so four motors demand roughly 16 A. A 5 V / 2 A power-bank module cannot supply this. Power delivery is a suspected cause; the exact cause has not been verified.
- Required fix is hardware: LiPo with an adequate discharge rating, a UBEC for the logic rail, and bulk capacitance on the ESC rail. Add real current sensing before pushing throttle limits.
- Software ramp limiting and soft start only reduce inrush. They do not raise the available current.
- PID gains need bench tuning per frame.
- Yaw is rate-only. No absolute heading reference.

## Repository Layout

```
quadsec/
  quadsec.ino          ESP32-S3 sketch
  Telemetry.h          Wi-Fi telemetry module
  gui/
    gui.py             Desktop telemetry visualization
    receiver.py        Independent UDP receiver
    requirements.txt   Python dependencies
    telemetry.csv      Generated telemetry log
  .gitignore
  README.md
  LICENSE
```

## License

MIT. See `LICENSE`.
