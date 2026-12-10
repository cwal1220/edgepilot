# GPS

[← Documentation](README.md)

The board has no GPS of its own, and neither the Panda nor the K7's CAN carries
a position. A small GPS module on the board's front header sends NMEA over
UART2; `gpsd` reads it, publishes one fix a second, and sets the board's clock
from it. `recordd` logs the fixes with the rest of the drive and the HUD shows
them. No control reads them.

```mermaid
flowchart TB
    module(["ATGM336H<br>GPS module"]) -- "UART2 /dev/ttyS2<br>9600 8N1 NMEA, 1 Hz" --> gpsd
    gpsd --> shm["/dev/shm/edgepilot_gps_location<br>GpsLocation"]
    gpsd --> clock["system clock<br>and RTC"]
    shm --> recordd["recordd<br>GpsLocation record"]
    shm --> overlayd["overlayd<br>GPS icon and card"]
    recordd --> route["route event log"]
    classDef proc fill:#f6f8fa,stroke:#8b949e,color:#1f2328
    classDef external fill:#fff3e8,stroke:#f0883e,color:#1f2328
    class gpsd,shm,clock,recordd,overlayd,route proc
    class module external
```

`gpsd` is the only process that writes the GPS channel, because a latest-value
channel has a single writer.

## The module

The module is an ATGM336H-5N31 (GPS and BeiDou, CASIC firmware
`URANUS5 V5.3.0.0`) on a small adapter, plugged into the left 2×6 header:

| Module pin | Board header pin |
| --- | --- |
| VCC | `3V3` |
| GND | `GND` |
| RX | `U2T` (pad B0, UART2 TX) |
| TX | `U2R` (pad B1, UART2 RX) |
| PPS | not wired |

The pads have fixed functions, so TX and RX cannot be swapped in software. The
module's defaults are kept: 9600 8N1, one fix a second. It powers up with the
board and needs a clear view of the sky; indoors it finds nothing.

## gpsd

`gpsd` (`src/gps`) is started by the manager except in rehearsal mode. It:

- opens `/dev/ttyS2` raw at 9600 8N1 (`EDGEPILOT_GPS_PORT` names another tty);
- sends `$PCAS03` once at start to cut the module's output to GGA, RMC and GST.
  The default output (eight sentences, with a satellite list per
  constellation) can need more than the second that 9600 bps carries once many
  satellites are in view. The setting lives in the module's RAM and is gone
  after a power cut, so `gpsd` sends it every time it starts;
- groups each second's burst of sentences into one fix (`NmeaAssembler`,
  `gps/nmea.h`): RMC gives the fix state, position, speed, course and date;
  GGA the altitude; GST the position error. A pause of 100 ms ends a burst, and
  so does a sentence that comes twice;
- publishes every burst to `/dev/shm/edgepilot_gps_location` as a
  `GpsLocation`, stamped with the time the burst's first byte arrived
  (`CLOCK_BOOTTIME`). A burst without a fix is published too, with
  `kGpsNoFix`, as upstream publishes `gpsLocationExternal` with `hasFix`
  false;
- logs the first fix, each clock step, 5 s without any byte from the module,
  and every 60 s the bursts, the fixes, the lines with a bad checksum and the
  last horizontal error.

## The board clock

`gpsd` sets the system clock from the GPS the way upstream's `timed.py` does:
only from a fix, only when the fix time is between 2025-02-21 and 2035-01-01
(upstream's `MIN_DATE` and `MAX_DATE`), and only when the clock is off by more
than a threshold. It also writes the new time to the RTC (`rtc0`, a PCF8563).

| | Upstream `timed.py` | `gpsd` |
| --- | --- | --- |
| Step when off by more than | 10 s | 1 s |
| Main time source | NTP | the GPS (NTP when the hotspot has internet) |

Upstream steps only when the clock is badly wrong because NTP keeps it right.
Here the GPS is the source in the car, and 1 s is above the jitter of the NMEA
arrival time, so the GPS and `systemd-timesyncd` (NTP, when the network has
internet) never chase each other.

Without the PPS wire, the burst's first byte stands for the fix second, so the
board clock trails GPS time by the module's output delay, which cannot be
measured without PPS.

### At boot

The RTC keeps no time across a power cut: after one, the vendor script
`/opt/scripts/rtc-time-sync.sh` logs `RTC time could not be validated` and
leaves the clock alone. So at boot `systemd-timesyncd` sets the clock back to
the time it last saved, the modification time of
`/var/lib/systemd/timesync/clock`, and the clock stays behind until NTP (35 to
96 s after boot over the hotspot) or the first GPS fix sets it. On 2026-12-09
it started 9.6 hours behind, at the previous night's time.

The board's `timesyncd` (systemd 249) saves that time only when NTP sets the
clock, so without the hotspot every boot would start from the same old time.
`gpsd` saves it as well, once a minute while a fix agrees with the clock (the
interval systemd 250 and later use on their own), so the next boot starts
within a minute of the last power-off.

`recordd` names a route after the clock when recording starts, which is
usually before the clock is set, and renames the route when the clock moves
([Route layout](recording.md#route-layout)).

## HUD

The status pill at the top right shows a satellite. It is white while the
module sends data, with signal arcs from its antenna lit when it has a fix and
dimmed while it searches. When no burst has arrived for 3 s it turns grey with
a slash through it, like the OBD connector and the Wi-Fi fan beside it when
their links are down. A tap on the pill opens the Wi-Fi card with a GPS card
under it:

- with a fix: `FIX` and the horizontal error (from GST) in the header, then the
  latitude and longitude to five decimals (about 1 m);
- without one: `NO FIX` and `Searching`;
- with no data: `OFFLINE` and `No data`.

See [HUD](hud.md#top-of-the-screen).

## The GPS record

`recordd` logs each published burst as record type 9, `GpsLocation` (72 B),
from recording version 15 ([Recording](recording.md#record-types)):

| Field | Type | Meaning |
| --- | --- | --- |
| `timestamp_ns` | uint64 | when the burst's first byte arrived, `CLOCK_BOOTTIME` (the record time) |
| `fix_unix_ms` | int64 | the fix time, Unix milliseconds (UTC); 0 until the module knows the time |
| `latitude_deg`, `longitude_deg` | double | WGS84; 0 with `kGpsNoFix` |
| `altitude_m`, `vertical_accuracy_m` | float | above sea level, valid with `kGpsAltitudeValid` |
| `horizontal_accuracy_m` | float | √(σ<sub>lat</sub>² + σ<sub>lon</sub>²) from GST, metres; 0 when unknown |
| `speed_mps`, `speed_accuracy_mps` | float | valid with `kGpsSpeedValid`; the module gives no speed accuracy |
| `course_deg`, `course_accuracy_deg` | float | valid with `kGpsCourseValid`; no course accuracy |
| `flags` | uint32 | `kGpsSpeedValid`, `kGpsCourseValid`, `kGpsAltitudeValid`, `kGpsSimulated`, `kGpsNoFix` |
| `sequence` | uint32 | `gpsd` counts bursts from 1 |
| `source` | uint32 | `kGpsSourceNmea` (1), the module |

Routes from 2026-12-02 to 2026-12-10 hold fixes from an iPhone app instead
(repository `edgepilot-gps-ios`, beside this one), which the board no longer
reads: `source` 0 (`kGpsSourcePhone`; the first of those recordings were made
before `source` existed and hold 0 too), speed and course accuracy filled in,
`kGpsSimulated` possible, and no `kGpsNoFix`. Those fixes reached the board
about 0.9 s late, so use their `fix_unix_ms` where position matters.

In Python, `recording_reader.iter_states(route, RECORD_GPS_LOCATION)` gives
the records as `GPS_LOCATION` rows; drop the rows with `GPS_NO_FIX` before
using a position.

## Tests

- `gtest_nmea`: the checksum (against sentences the module sent), a fix burst
  with every field, south and west with missing fields, bursts without a fix,
  a repeated sentence ending a burst, bad lines, and when the clock steps.
- `gtest_hud_state`: a fix, a burst without one, and a stopped `gpsd` on the
  HUD.
- `gtest_recording`: `StateRecorder` writes the GPS snapshot like the other
  states, and the readers take version 14 and 15 files but not older or newer
  ones.
- `check_recording_reader.py`: the Python `GPS_LOCATION` layout, flags and
  source values against `ipc_messages.h`.
- Desk check on 2026-12-10, indoors with no satellite in view: after
  `$PCAS03` the module sent only GGA, RMC and GST, with empty fields, every
  second; `gpsd` published 60 bursts a minute as `kGpsNoFix` (one bad line,
  the partial first line at start), and the HUD showed the dimmed icon.
  A fix and the clock step still need a test outdoors.

## Related

- [Runtime](runtime.md#gpsd): `gpsd` among the other processes
- [Recording](recording.md): the event log and its versions
- [Runtime options](runtime-options.md#gps): `EDGEPILOT_GPS_PORT`
