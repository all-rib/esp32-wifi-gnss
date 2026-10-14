# M10 configuration validation — 2026-10-09

Worktree: `AgroLine-Antenna-gnss`, branch `gnss-m10-config`, based on
`987dcae`. The implementation is still uncommitted. This continues Claude's
GNSS/BeiDou work; router support and generic device pages remain deferred.

## Continuation fixes

- Count valid physical UART GGA/RMC pairs before the output selection window,
  rather than counting filtered publications. HTTP mock uploads do not affect
  `fix_hz`. A short critical section protects counting and timer snapshots.
- Abort on an NVS save failure, leaving the prior effective choice intact and
  releasing the configuration busy flag.
- Reject missing or malformed GGA fix-quality fields.
- Change this worktree's ignored `sdkconfig` from a 500 ms selection window to
  zero, so the built firmware publishes every accepted fix. The tracked
  Kconfig default already specifies zero.
- Guard the unused selection timer declarations in immediate-publication mode.
- Document `/gnss/config` and add parser/rate/save regression checks to the
  existing host test runner.

## Software checks

`make -C tools/test` passed with address and undefined-behavior sanitizers.
The configuration simulator covers the UBX codec and read/write/read-back
procedure. The additional checks execute the source parser and counter with
queue/lock stubs: 10 Hz input, mock exclusion, invalid fixes, idle decay,
failed saves, busy requests, and a missing receiver link. They do not test
FreeRTOS scheduling or electrical communication.

The ESP-IDF build passed. The final application image is 876128 bytes and
fits the 1048576-byte slot. The image flashed to the replacement board has
SHA-256 `c3486582f3b535c91b438cef09f00bd5f9c9d486d36c89a1681a771ad10e24a1`.

## Hardware evidence

The original ESP repeatedly reported `Brownout detector was triggered` during
radio calibration and never reached GNSS configuration. A fresh 15-second
capture recorded 22 brownouts. This establishes the reset reason; the exact
supply or wiring cause has not been measured.

The replacement board is ESP32-D0WD-V3 rev3.1, MAC `a4:f0:0f:60:6e:10`,
with 4 MB flash. Its previous firmware identifies itself as Wroom32 1.1.2.
A complete flash backup was saved before programming. A 460800-baud read
failed; retrying at 115200 successfully read all 4194304 bytes.

The corrected firmware was flashed at 115200 baud and esptool verified the
written hash. It reached:

```text
SoftAP ready: SSID=esp32-stream channel=1 IP=192.168.4.1
ALL_TASKS_STARTED
UART2 locked at 115200 baud
module config (boot, beidou=1): no UBX response; 37 keys, 0 differed,
0 written, 0 unsupported, signals unchanged, rate 0 ms x 0
```

The post-flash capture contains no brownouts. Receiving NMEA confirms the
GNSS-to-ESP path. The ESP-to-GNSS path and configuration acknowledgement are
not yet established. No settings were confirmed or recorded as written by the
configuration procedure; it also attempted to enable UBX input/output in RAM
without receiving a reply.

Indoor reception is expected to be poor. It is not a configuration failure:
module acknowledgement/read-back can be tested without a positional fix.
Actual valid-fix rate and precision need suitable reception.

## Successful follow-up with only the ESP connected

After the user removed the USB-to-UART adapter, a fresh ESP reboot reported:

```text
ALL_TASKS_STARTED
UART2 locked at 115200 baud
module config (boot, beidou=1): ok; 37 keys, 0 differed, 0 written,
0 unsupported, signals unchanged, rate 100 ms x 1
```

The ESP received UBX replies and verified every table value. The receiver was
already at the requested settings, so this pass issued no configuration writes
and did not restart the GNSS engine. The configuration read-back establishes
a requested 10 Hz navigation rate; achieved valid-fix rate remains dependent
on reception. The capture contains no brownouts.

The earlier no-response result and this successful result are both preserved.
Removing the adapter and successful communication are observed in sequence;
electrical contention was not measured directly.

## Remaining checks

Exercise `GET` and `POST /gnss/config` for BeiDou on/off/default, verify the
saved choice through a reboot, and check the installed tablet control. These
HTTP/tablet checks have not passed yet.

The host has one Wi-Fi interface carrying its normal connection. The project's
hardware runner requires a dedicated interface, so it was not run against
that interface. The tablet currently has ADB over Wi-Fi; a USB connection was
requested so it can join the ESP without losing the test connection.

Raw logs, the original flash backup, tested image, hashes, and `result.json`
are under the ignored directory:

`build/hardware-tests/gnss-config-2026-10-09/`
