# Edge C2 Controller for ArduRover SITL

A Docker Compose–based command-and-control (C2) service that mediates
autonomous waypoint commands between an `auto_stub` and a flight controller
(ArduRover SITL), implemented as an explicit state machine and controlled
live via QGroundControl. Built for an applied "C++ for Military Tech"
course, shared publicly with the course's permission.

## What it does

A state-machine C2 service watches the FC's armed/disarmed state and flight
mode, blocks or forwards waypoints accordingly, logs every state transition
and action, and runs entirely inside Docker Compose alongside the SITL
instance.

## Prerequisites
* **Docker** and **Docker Compose** installed (Linux / WSL2 recommended).

* **QGroundControl (QGC)** for manual interaction (Arm / mode switching).

* Local clone of the repository (assume path repository/homework_12).

## Quick start (local)

Run these commands from the repository root.

### 1. Start SITL (ArduRover)

```bash
cd repository/homework_12
docker compose -f sim/compose.sitl.yml up -d --build
```
Verify SITL started and UDP ports:
```bash
docker compose -f sim/compose.sitl.yml ps
docker exec fc_sim sh -lc 'tail -n 80 /tmp/Rover.log'
# look for lines like: UDP connection 127.0.0.1:14550 and UDP connection 127.0.0.1:14551
```

### 2. Start edge stack (auto_stub + c2_service)

```bash
cd repository/homework_12/edge
docker compose up -d --build
docker compose ps
```
`auto_stub` should become healthy.

`c2_service` becomes healthy after the first MAVLink HEARTBEAT (it creates /tmp/c2_healthy).

### 3. Open QGroundControl (QGC)

* Connect QGC to UDP 127.0.0.1:14550.

* Use QGC to Arm the vehicle and switch modes between Guided, Hold, and Manual to test C2 behavior.

## How C2 behaves (summary)

* State machine states: `DISARMED`, `ARMED_HOLD`, `ARMED_GUIDED`, `ARMED_MANUAL`.

* Sources: `FcLink::is_armed()` and `FcLink::flight_mode()`.

* Actions:

In **DISARMED**: block waypoints; wait for Arm.

In **ARMED_HOLD**: block waypoints; call fc.hold() once on entry.

In **ARMED_GUIDED**: forward waypoints — parse JSON and call fc.go_to_ned(north, east).

In **ARMED_MANUAL**: block waypoints; do not interfere with manual control.

Expected JSON from auto_stub:

```json
{"north_m": 50.0, "east_m": 0.0}
```
* Log lines produced by C2:

   - On state change: `[C2] state: PREV -> NEW`

   - When forwarding a waypoint: `[C2] fwd: north=X east=Y`

   - When blocking a waypoint: `[C2] blocked: waypoint in STATE`


## Note on commit history

This repository was migrated from a private repository. The commit dates
approximate the period of the actual work on the project (June-September 2026,
as part of the "C++ for Military Tech" course) and are not exact timestamps.