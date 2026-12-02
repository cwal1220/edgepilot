# GPS

[← Documentation](README.md)

The board has no GPS of its own, and neither the Panda nor the K7's CAN carries
a position. `gpsd` takes fixes from a GPS source and publishes them, and
`recordd` logs them with the rest of the drive. It is for logging only; no
control reads it. The source today is the driver's iPhone: in the car the board
is on the iPhone's hotspot, and the edgepilot GPS app (repository
`edgepilot-gps-ios`) sends every fix over that link.

```mermaid
flowchart TB
    gps(["iPhone GPS"]) --> app["edgepilot GPS app<br>connects to the chosen board"]
    app -- "TCP :8766, one JSON line per fix" --> link["gpsd<br>phone source"]
    link --> shm["/dev/shm/edgepilot_gps_location<br>GpsLocation"]
    shm --> recordd["recordd<br>GpsLocation record"]
    recordd --> route["route event log"]
    classDef proc fill:#f6f8fa,stroke:#8b949e,color:#1f2328
    classDef external fill:#fff3e8,stroke:#f0883e,color:#1f2328
    class app,link,shm,recordd,route proc
    class gps external
```

`gpsd` is the only process that writes the GPS channel, because a latest-value
channel has a single writer. A GPS module (a u-blox on UART4, say) would be a
second source inside `gpsd` with its own `source` value in the record, not a
process of its own.

For the phone, the board is the server and the app connects to it. The app
keeps a list of board addresses, each an IPv4 address and a port, and sends to
the one chosen: two presets on port 8766, the hotspot (`172.20.10.2`, the
address the board has had on the iPhone's hotspot) and home Wi-Fi
(`192.168.219.107`), and any address the user adds. On the hotspot the board's
address comes from DHCP, so another device that joins first can move it; then
add the new one. (The iPhone itself is always `172.20.10.1` on its hotspot, but
at home its address changes, so the board would not find it.)

## The iPhone app

The app lives in its own repository, `edgepilot-gps-ios` (beside this one),
with its install steps. It is a SwiftUI app for iOS 17 and later:

- one switch, `보드로 보내기` (send to the board), and the list of board
  addresses with `주소 추가` (add address) for an IPv4 address and port;
- location at navigation accuracy with **While Using** access, going on in the
  background (screen off, a navigation app in front);
- a TCP connection to the chosen board with keep-alive, a retry 3 s after a
  failure, the last fix at once on a new connection, and a heartbeat every
  5 s;
- a button that opens the chosen board's web console (port 8080) in Safari.

Background GPS costs a lot of battery: keep the phone on the car charger. The
app's `FixMessage.swift` writes the lines below and `src/gps/phone_line.h`
reads them; a change to the protocol goes into both repositories together.

## The line protocol

One JSON object per line, UTF-8, ending in `\n`. Version 1:

| Key | Meaning |
| --- | --- |
| `v` | protocol version, 1 |
| `seq` | the app's fix number, counting from 1 since the switch went on |
| `t` | the fix time, Unix milliseconds (UTC), from `CLLocation.timestamp` |
| `lat`, `lon` | WGS84 degrees |
| `alt`, `vacc` | altitude above sea level and its accuracy, metres |
| `hacc` | horizontal accuracy, metres |
| `spd`, `sacc` | speed and its accuracy, m/s |
| `crs`, `cacc` | course from true north, clockwise, and its accuracy, degrees |
| `sim` | iOS says the position was made in software (Simulator, a fake location) |

As in `CLLocation`, a negative value means the phone does not know it: the
board clears that value's flag (speed, course or altitude), and drops a fix
whose `hacc` is negative. A heartbeat is `{"v":1,"hb":<Unix ms>}`.

## Board

`gpsd` (`src/gps`) is started by the manager except in rehearsal mode. Its
phone source, `PhoneLink` (`phone_link.h`):

- listens on TCP port 8766 on every address (`EDGEPILOT_GPS_PHONE_PORT`
  changes the port; add the board in the app with the same one) and keeps one
  connection: a new one from the phone (after a network change, say) replaces
  the old;
- closes a connection that sends no line for 15 s, and the app connects again;
- hands each fix to `gpsd`, which publishes it to
  `/dev/shm/edgepilot_gps_location` as a `GpsLocation` stamped with the time
  the board received it (`CLOCK_BOOTTIME`);
- every 60 s and at the end of a connection logs the fix count and rate, the
  heartbeats, the fixes missed by sequence number, the lines it could not use,
  and the last accuracy and speed.

`upload_to_board.sh` uploads `gpsd` with the other binaries. The manager skips
it while it is not installed.

## The GPS record

`recordd` logs each new fix as record type 9, `GpsLocation` (72 B), from
recording version 15 ([Recording](recording.md#record-types)):

| Field | Type | Meaning |
| --- | --- | --- |
| `timestamp_ns` | uint64 | when the board received it, `CLOCK_BOOTTIME` (the record time) |
| `fix_unix_ms` | int64 | the source's fix time, Unix milliseconds (UTC) |
| `latitude_deg`, `longitude_deg` | double | WGS84 |
| `altitude_m`, `vertical_accuracy_m` | float | valid with `kGpsAltitudeValid` |
| `horizontal_accuracy_m` | float | metres |
| `speed_mps`, `speed_accuracy_mps` | float | valid with `kGpsSpeedValid` |
| `course_deg`, `course_accuracy_deg` | float | valid with `kGpsCourseValid` |
| `flags` | uint32 | `kGpsSpeedValid`, `kGpsCourseValid`, `kGpsAltitudeValid`, `kGpsSimulated` |
| `sequence` | uint32 | the source's fix number (the app's `seq`) |
| `source` | uint32 | where the fix came from: `kGpsSourcePhone` (0) |

The version 15 recordings made before `source` existed hold 0 there, which
reads as the phone, as they all are.

In Python, `recording_reader.iter_states(route, RECORD_GPS_LOCATION)` gives
them as `GPS_LOCATION` rows. The two clocks tie the GPS to the rest of the
route: `timestamp_ns` is on the board's clock like every other record, and
`fix_unix_ms` is the source's GPS time; their difference is the transfer delay
plus the offset between the clocks.

A phone fix reaches the board late: on the first road test the GPS speed
matched the car's speed best when moved 0.9 s earlier. At 70 km/h the record
time trails the position by about 17 m, so use `fix_unix_ms` where that
matters.

## Tests

- `gtest_phone_line`: the line parser, including unknown values and the lines
  it drops.
- `gtest_phone_link`: the TCP server over loopback: a line split across reads,
  a bad line that keeps the connection, a new connection replacing the old, and
  the 15 s silence and a line over 4 KiB closing it.
- `gtest_recording`: `StateRecorder` writes the GPS snapshot like the other
  states, and the readers take version 14 and 15 files but not older or newer
  ones.
- `check_recording_reader.py`: the Python `GPS_LOCATION` layout, flags and
  source values against `ipc_messages.h`.
- Road test on 2026-12-02 (route `2026-12-02--02-23-14-603`, 12 minutes, the
  board on the hotspot): 709 fixes in 708 s, 1.00 Hz with the longest gap
  1.3 s, no missed sequence number, horizontal accuracy 8.0 m median; the GPS
  speed against the car's within 1.2 km/h RMS once moved 0.9 s earlier, and
  7.57 km by GPS against 7.35 km by wheel speed.

## Related

- [Runtime](runtime.md#gpsd): `gpsd` among the other processes
- [Recording](recording.md): the event log and its versions
- [Runtime options](runtime-options.md#gps): `EDGEPILOT_GPS_PHONE_PORT`
