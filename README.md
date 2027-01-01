# talon-flight-edge

[![CI](https://github.com/mueezahmed455/talon-flight-edge/actions/workflows/ci.yml/badge.svg)](https://github.com/mueezahmed455/talon-flight-edge/actions/workflows/ci.yml)

Pure C++20 flight-edge core components for host verification:

- **MAVLink v2-style frame codec** (`include/mavlink_frame.hpp`, `src/mavlink_frame.cpp`): `0xFD` start byte, 10-byte header, payload (0–255 bytes), and X.25 CRC-16 (`CRC-16/MCRF4XX`, init `0xFFFF`, reflected poly `0x8408` / `0x1021`, no final XOR) with `CRC_EXTRA` byte. Rejects empty buffers, bad start bytes, truncated frames, oversized payloads, and CRC mismatches.
- **Complementary attitude filter** (`include/fusion.hpp`): blends gyro angular rate and accelerometer tilt into bounded roll (`[-pi, pi]`) and pitch (`[-pi/2, pi/2]`) with `alpha` clamping, finite input checks, zero-acceleration guard, and `dt > 0` validation.
- **Heartbeat supervisor & geofence failsafe** (`include/safety.hpp`): ray-casting point-in-polygon geofence with max altitude cap, plus a failsafe state machine (`OK`, `LOST_LINK -> RTL`, `GEOFENCE_BREACH -> RTL`, `LOW_BATTERY -> LAND`, explicit operator reset after `LANDED`).

## Scope

This repository implements and verifies the MAVLink v2-style frame codec + X.25 CRC, complementary attitude fusion filter, heartbeat-supervised failsafe state machine (`ARMED -> LOST_LINK -> RTL`), and polygon/altitude geofence on the host. Real Pixhawk UART (`/dev/ttyAMA0`) I/O and the Hailo-8L NPU perception pipeline are hardware integrations not run here.

## Build & Run

Requires a C++20 compiler (`g++`). Zero external dependencies.

```sh
make all
./build/demo
make test
make clean
```
