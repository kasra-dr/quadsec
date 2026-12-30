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
- Wire (bundled)

## Build

1. Sketch must stay in a folder named `quadsec/`.
2. Arduino IDE > Board: ESP32S3 Dev Module.
3. USB CDC On Boot: Enabled.
4. Upload, open Serial Monitor at 115200, line ending: Newline.

## Serial Protocol

- 115200 baud, newline-terminated, case-insensitive.
- Max line length 79 chars. Overflow triggers a stop.
- `!` acts immediately at character level. No newline needed.
- Telemetry every 2 s while enabled.

## Commands

### Core

| Command | Action |
|---|---|
| `A` / `ARM` | 1000 us for 8 s, then READY |
| `STOP` / `S` / `D` | Idle all ESCs, disarm |
| `!` | Emergency stop, immediate |
| `STATUS` | One-line state report |
| `PING` | Replies `PONG` |
| `LOG 0` / `LOG 1` | Telemetry off / on |
| `HELP` / `H` | Command list |

### Manual and Motor Test

Require READY. Power argument is 0-40 percent, mapped to 1000-1400 us.

| Command | Action |
|---|---|
| `T` | All motors 1150 us, 2 s |
| `1` | All motors 1150 us, 10 s |
| `2` | All motors 1250 us, 10 s |
| `3` | All motors 1400 us, 10 s |
| `M <1-4> <pct>` | Single motor, 2 s |
| `ALL <pct>` | All motors, 2 s |
| `PULSE <1000-1400>` | All motors, direct us, 10 s |
| `UP <0-5>` / `DOWN <0-5>` | Step throttle in percentage points, 10 s |
| `+` / `-` | Step 2.5 points (25 us), 10 s |

### Stabilized

| Command | Action |
|---|---|
| `CAL` | Gyro bias + level check. DISARMED or READY only |
| `STAB` | Enter stabilized at zero throttle. Needs READY + CAL + level |
| `SET <thr> <roll> <pitch> <yaw>` | thr 0-30, roll/pitch +/-10 deg, yaw +/-30 deg/s |
| `BENCH <thr> <roll> <pitch> <yaw>` | Same, hard 2 s cutoff |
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

## Modes

`DISARMED` > `ARMING` > `READY` > `MANUAL` / `MOTOR_TEST` / `ARMED` (reported as STABILIZED).
`PWM_FAULT` is a latched fault state.

## Limits

| Parameter | Value |
|---|---|
| Output range | 1000-1400 us (0-40%) |
| `SET` collective cap | 30% |
| Control loop | 250 Hz target |
| ESC output rate | 50 Hz |
| Throttle ramp | `RAMP_PER_SEC` |
| Stabilized link timeout | 1000 ms |
| Tilt fault threshold | 40 deg |
| Minimum control throttle | 6% |
| Control deadline guard | 20 ms |

## Known Issues

- **ESC resets at high throttle.** Raising the output cap past roughly 1560 us causes 2-3 of 4 ESCs to brown out. Each motor peaks near 4 A, so four motors demand roughly 16 A. A 5 V / 2 A power-bank module cannot supply this. This is a supply problem, not a firmware bug.
- Required fix is hardware: LiPo with an adequate discharge rating, a UBEC for the logic rail, and bulk capacitance on the ESC rail. Add real current sensing before pushing throttle limits.
- Software ramp limiting and soft start only reduce inrush. They do not raise the available current.
- PID gains need bench tuning per frame.
- Yaw is rate-only. No absolute heading reference.

## Repository Layout

```
final_drone/final_drone.ino   sketch
docs/                         wiring and bench notes
```

## License

MIT. See `LICENSE`.
