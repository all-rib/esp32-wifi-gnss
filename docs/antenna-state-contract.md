# Antenna state contract: no data in flash, the tablet keeps it

Version 1.1 (2026-12-11; 1.0 the same day). 1.1: the black box is a 3-byte event log (`bb.events`
replaces `bb.record`), POST `/keep` names the antenna, unknown kinds, number format, atomic save. Shared by the firmware (`main/`, `components/`) and the tablet app.
A change to this file changes both sides; neither side changes it alone.

## Rule

The antenna writes its flash only for firmware images and the OTA boot/confirm/rollback state
(`otadata`). Everything else lives in RAM, with a validated copy in RTC memory where it must survive
deep sleep, a panic, a watchdog reset or a software restart. RTC memory is lost on power-on.

What the tablet owns (it pushes, the antenna applies):
- GNSS settings: `/gnss/settings`, unchanged on the wire. The antenna no longer stores them in NVS;
  it keeps them in RAM + RTC and boots with Kconfig defaults after a power-on until the tablet
  pushes them again.
- Filter and IMU settings: `/fusion/settings` (below).

What the antenna learns or records (it asks, the tablet keeps): `/keep` (below).

Health and live values: `/fusion/status` (below).

All four routes use text: one `name=value` per line, `\n` line ends (`\r\n` accepted), UTF-8 ASCII
subset. Unknown lines in a GET are ignored by the tablet (additive changes stay compatible).

## Identity

Every response of `/keep`, `/fusion/settings` and `/fusion/status` starts with
`mac=xx:xx:xx:xx:xx:xx`, the antenna's base MAC in the same format as `/info` (lower-case hex). The
tablet stores per base MAC, checks it against the joined AP's BSSID when Android gives one (AP MAC =
base MAC + 1 on the last byte), and never uses a cached identity for storage.

## `/keep`: the antenna asks the tablet to keep something

### Kinds

| kind | mode | payload | when the antenna offers it |
| --- | --- | --- | --- |
| `imu.mount` | replace | 1 byte version (1) + 9 float32 little-endian, rows forward/left/up in board axes = 37 B | the filter's mount converged and stayed in use 120 s; or `-` (forget) after a mount re-learn or a mount the health monitor dropped |
| `bb.events` | append | 1 byte version (1) + uint32 LE sequence number of the first event + N events of 3 bytes (uint16 LE seconds since power-on, mod 65536; uint8 event code, table below), N 1 to 64: at most 197 B | events not acknowledged yet: one item carries all of them, `rev` = sequence number of the newest |

`replace`: the tablet keeps one value per MAC; `-` deletes it. `append` (`bb.events`): the tablet
keeps every event, keyed by `boot` + event sequence number (the first event's number + its index),
at most the newest 2000 events per MAC.

Event codes (1 byte; the firmware's table is `components/supervisor/include/bb_events.h`; codes are
never reused, new ones are added at the end; a code the tablet does not know is shown as its number):

| code | event | code | event |
| --- | --- | --- | --- |
| 1 | boot after power-on | 14 | temperature back to normal |
| 2 | boot after panic | 15 | free heap low |
| 3 | boot after interrupt watchdog | 16 | free heap back |
| 4 | boot after task watchdog | 17 | tablet joined the Wi-Fi |
| 5 | boot after brownout | 18 | tablet left the Wi-Fi |
| 6 | boot after software restart | 19 | firmware update received, waiting for confirmation |
| 7 | wake from deep sleep | 20 | firmware update confirmed |
| 8 | safe mode entered | 21 | firmware update rolled back |
| 9 | GNSS silent | 22 | deep sleep entered |
| 10 | GNSS back | 23 | mount learned |
| 11 | IMU silent | 24 | mount dropped |
| 12 | IMU back | 25 | boot after abort |
| 13 | temperature high | 26 | boot after other reset |

### GET `/keep`

```
mac=94:51:dc:2d:17:b4
boot=5f3a9c21
now=8125
want=imu.mount
item=bb.events 7 0101000000050000011e0011...
```

- `boot`: 8 hex digits, random, made at power-on and kept in RTC: the same across deep sleep, panic
  and watchdog resets, new after a power-on.
- `now`: seconds since power-on, mod 65536 (same clock as the event times), so the tablet can put
  its own clock on the events: event time = tablet time - ((`now` - t) mod 65536) s. Events older
  than 18 h cannot be placed; the tablet reads `/keep` within seconds of connecting.
- `want=<kind>`: the antenna has no value for this kind (power-on) and asks the tablet to restore
  it. One line per kind. While a kind is wanted, the antenna never offers an `item` of that kind.
- `item=<kind> <rev> <payload>`: something to keep. `rev` is a decimal integer, 1 to 4294967295,
  growing per kind within one `boot`. `payload` is lower- or upper-case hex, or `-` for "forget"
  (`replace` kinds only). For a `replace` kind only the newest revision is offered.
- Limits: at most 8 `item` lines, payload at most 512 bytes (1024 hex digits), body at most 4096
  bytes.
- No `want` and no `item` lines = nothing to do.

### POST `/keep`

```
mac=94:51:dc:2d:17:b4
boot=5f3a9c21
ack=bb.events 7
put=imu.mount 01000000803f...
done=restore
```

- `mac=` and `boot=` come first and must match the antenna's own (`412` otherwise, nothing applied):
  a POST meant for another antenna, or for this one before a power-on, is refused.

- `ack=<kind> <rev>`: the tablet has written this item to its storage and the write completed.
  For `replace` kinds the antenna drops the item if `rev` matches the one it offers. For `bb.events`
  it drops every event up to sequence number `rev`; events that arrived after the GET stay and are
  offered again. An `ack` for an older or unknown `rev` is ignored (no error), so a repeated `ack`
  is harmless.
- `put=<kind> <payload>`: restore for a wanted kind. The antenna validates the payload (size,
  version, values) before using it; a bad payload is treated as "nothing to restore".
- `done=restore`: the tablet sent everything it has for the wanted kinds (possibly nothing). The
  antenna clears every `want`; kinds with no `put` keep their defaults.
- Every line is checked before any is applied: one bad line = `400` and nothing applied. `409`
  while the antenna is busy (retry later). Success = `200` with a GET-shaped body.

### Tablet rules

- Save first, then `ack`. The save is atomic and on disk (temp file, flush, rename) before the `ack`.
  If the save fails, no `ack`; the antenna keeps offering the item.
- A kind the tablet does not know is kept as a `replace` kind (newest payload per MAC), acknowledged,
  and sent back with `put` if the antenna ever wants it.
- An item with the same `boot` + `kind` + `rev` already saved is acknowledged without writing again;
  `bb.events` already saved (same `boot` + sequence number) are not stored twice.
- For `replace` kinds, a value from a newer `boot`/`rev` replaces the stored one; `-` deletes it.
- The tablet reads `/keep` only when the antenna says there is something: `keep_pending` > 0 or
  `keep_want=1` (in `/info`, in the `/gnss/settings` status lines and in `/fusion/status`).
- `404` on `/keep`: old firmware, nothing to keep; the tablet does not ask again on this connection.

### Antenna rules

- Pending items live in RAM + RTC; a power-on loses the ones not acknowledged. `keep_pending`
  counts them.
- Events live in a ring of 64 in RTC RAM (3 bytes each, plus their sequence numbers), never in
  flash, until acknowledged. A full ring drops its oldest event and `keep_dropped` counts it. A
  power-on loses them: without the tablet there is no way to read them anyway.
- `/blackbox` (bench tool) shows the same ring and the counters; no other black box data is kept.
- After a power-on, `imu.mount` starts wanted. The filter runs on GNSS (and learns a mount again)
  until a `put` arrives; a learned mount that converges before the restore wins and is offered as
  an item once the `want` is closed.
- A mount re-learn asked while `imu.mount` is wanted closes the `want`: a `put` for it is ignored,
  so the old mount does not come back, and `-` is offered at once so the tablet forgets it too
  (added 2026-12-15; the tablet side is unchanged).

## `/fusion/settings`: tablet-owned filter and IMU settings

Same contract as `/gnss/settings` (developer guide, "GNSS settings contract"):

- `GET`: `mac=`, status lines (`fusion=on|off|no_imu`, `force_raw=0|1`, `restart_pending=0|1`), then
  one `name=value` line per catalog entry with the value in use.
  Numbers: the antenna prints `%.6g` (exponent allowed); the tablet sends plain decimals (no
  exponent, at most 6 significant digits) and treats a read-back within a relative 1e-5 as equal.
- `POST`: any subset of `name=value` lines, or exactly one `cmd=` line. All lines are validated
  first (name in the catalog, value a number inside its `min`..`max`); one bad line = `400` and
  nothing applied. `409` while busy. Success = `200` with the GET body read back after applying.
- Values apply at a filter restart, which the antenna does right after a successful POST of
  settings. The mount and the IMU are kept; the output goes back to RAW until the restarted filter
  agrees with GNSS (health monitor).
- Values live in RAM + RTC; after a power-on the antenna uses the catalog defaults until the tablet
  pushes its values again.

Commands (`cmd=`), executed by the fusion task (the I2C owner), answered after they run:

| cmd | effect |
| --- | --- |
| `mount_relearn` | forget the mount (RAM, RTC), offer `imu.mount -` on `/keep`, learn again |
| `raw_on` | send raw GNSS even when the filter is healthy (`force_raw=1`); not restored after a power-on |
| `raw_off` | back to automatic (`force_raw=0`) |
| `filter_restart` | restart the Kalman filter (state and covariance); mount and IMU kept |
| `imu_reinit` | run the IMU discovery and configuration again (0x68/0x69) |

### Catalog

Names, groups, units and ranges are those of the replay tool (`kalmann-tracker
tools/replay/replay.c`, `--list-params`), so a value tuned in a replay is typed as is. `health.*`
and `mount.*` are not in the replay; their range is 1/10 to 10 times the default. The tablet's copy
is `fusion.json` in the app (same role as `m10.json` for `gnss_m10.c`); both must list the same
entries.

| name | group | unit | default | min | max |
| --- | --- | --- | --- | --- | --- |
| `gnss.pos_scale` | GNSS trust | x | 1.5 | 0.015 | 150 |
| `gnss.vel_scale` | GNSS trust | x | 1.5 | 0.015 | 150 |
| `gnss.vdown_scale` | GNSS trust | x | 2 | 0.02 | 200 |
| `still_acc` | Standstill | m/s^2 | 0.08 | 0.01 | 1 |
| `still_gyro` | Standstill | deg/s | 0.5 | 0.05 | 5 |
| `still_hacc` | Standstill | x | 10 | 1 | 100 |
| `imu.rw_w` | Biases | rad/s/sqrt(s) | 0.0002 | 2e-06 | 0.02 |
| `imu.rw_a` | Biases | m/s^2/sqrt(s) | 0.002 | 2e-05 | 0.2 |
| `imu.bias_w0` | Biases | rad/s | 0.01 | 0.0001 | 1 |
| `imu.bias_a0` | Biases | m/s^2 | 0.3 | 0.003 | 30 |
| `car.q_v` | Motion noise (Q) | (m/s)^2/s | 0.01 | 0.0001 | 1 |
| `car.q_jerk` | Motion noise (Q) | (m/s^3)^2/Hz | 2 | 0.02 | 200 |
| `car.q_wdot` | Motion noise (Q) | (rad/s^2)^2/Hz | 0.1 | 0.001 | 10 |
| `car.q_theta` | Motion noise (Q) | rad^2/s | 1e-06 | 1e-08 | 0.0001 |
| `car.q_qdot` | Motion noise (Q) | (rad/s^2)^2/Hz | 0.001 | 1e-05 | 0.1 |
| `car.q_phi` | Motion noise (Q) | rad^2/s | 1e-06 | 1e-08 | 0.0001 |
| `car.q_pdot` | Motion noise (Q) | (rad/s^2)^2/Hz | 0.001 | 1e-05 | 0.1 |
| `car.q_scale` | Motion noise (Q) | x | 1 | 0.01 | 10 |
| `imu.sigma_yaw` | IMU noise (R) | rad/s | 0.03 | 0.0003 | 3 |
| `imu.sigma_fwd` | IMU noise (R) | m/s^2 | 0.3 | 0.003 | 30 |
| `imu.sigma_pitch` | IMU noise (R) | rad/s | 0.01 | 0.0001 | 1 |
| `imu.sigma_lat` | IMU noise (R) | m/s^2 | 0.3 | 0.003 | 30 |
| `health.fault_hold` | Health | s | 10 | 1 | 100 |
| `health.nis_tau` | Health | s | 2 | 0.2 | 20 |
| `health.nis_bad` | Health | x | 4 | 0.4 | 40 |
| `health.nis_ok` | Health | x | 2 | 0.2 | 20 |
| `health.recover_s` | Health | s | 3 | 0.3 | 30 |
| `health.reject_bad` | Health | count | 10 | 1 | 100 |
| `health.coast_max` | Health | s | 5 | 0.5 | 50 |
| `health.sigma_max` | Health | m | 3 | 0.3 | 30 |
| `health.bias_f_max` | Health | m/s^2 | 0.45 | 0.045 | 4.5 |
| `mount.v_min` | Mount | m/s | 2 | 0.2 | 20 |
| `mount.n_min` | Mount | count | 60 | 6 | 600 |

Not in the catalog: the replay's AUTO switches and their bars (`auto.*`, `gnss.hacc`, `gnss.sacc`,
`q.*`, `vib.*`: the device runs receiver accuracy, standstill, bias learning and the automatic
mount always on, `auto.q` and `auto.vib` off), learned states (`bias.*`, `mount.yaw/pitch/roll`:
the mount travels through `/keep`). Integer entries (`count`) reject a fractional value.

## `/fusion/status`: health and live values

`GET` only, cheap (no I2C or module access in the handler: it reads the last snapshot the fusion
task published, at most 1 s old). Lines, in this order:

```
mac=94:51:dc:2d:17:b4
age_ms=180
imu=mpu6050|mpu6500|bno055|none
imu_addr=0x68
imu_who_am_i=0x70
imu_rate_hz=199.8
imu_sample_age_ms=12
imu_samples=1234567
imu_overruns=0
imu_i2c_errors=2
imu_fifo_stalls=0
imu_recoveries=1
imu_temp_c=31.4
mode=raw|fused|estimated|nofix
force_raw=0
filter_running=1
gnss_accepted=5123
gnss_rejected=4
gnss_rejects_in_row=0
nis_avg=0.93
sigma_pos_m=0.41
sigma_hdg_deg=1.2
bias_w_dps=0.012
bias_f_ms2=0.08
still=0
mount=none|learning|learned|restored
mount_windows=37
mount_ypr_deg=1.5 -0.3 179.2
busy_max_ms=11
flash_writes=0
flash_writes_ota=0
keep_pending=0
keep_want=0
keep_dropped=0
```

- `age_ms`: age of the snapshot. Counters are since boot. A value the antenna does not know is
  `-` (for example `imu_temp_c=-` with no IMU, `mount_ypr_deg=-` with no mount).
- `flash_writes`: flash write or erase calls since boot outside the app slots and `otadata`
  (must stay 0); `flash_writes_ota`: inside them (OTA updates).
- `404`: old firmware. The tablet shows "not supported" and does not ask again on this connection.

## Additions to existing routes

- `/info`: `keep_pending=N`, `keep_want=0|1` lines (read once per connection by the tablet).
- `/gnss/settings` GET status lines: `keep_pending=N`, `keep_want=0|1`.
- `/gnss/settings` POST: no longer writes NVS; the wire format does not change.
