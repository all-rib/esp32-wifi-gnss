# AgroLine GNSS antenna: developer guide

This guide is the entry point for anyone (person or AI) starting on the antenna:
the ESP32 board with a u-blox M10 GNSS module that streams positions over Wi-Fi
to the AgroLine tablet app. It explains where the code lives, how the hardware is
wired, how the firmware and the app talk, how the antenna is updated over the
air, and which things must never change.

State as of 14 Oct 2026: firmware `1.3.2` (libre, branch `m10-settings-ota`),
tablet app on branches `beidou-toggle` and `antenna-ota`. Everything is
committed locally only; nothing is pushed or merged.

Details live in other documents; this one tells you which to read:

| Topic | Document |
| --- | --- |
| Firmware routes, tasks, build, OTA from a PC | [`README.md`](../README.md) in this repo |
| M10 high-performance (OTP) mode, and why we never burn it | [`docs/gnss/m10-high-performance-mode.md`](gnss/m10-high-performance-mode.md) |
| Tablet-side GNSS settings sync | `AgroLine/unity-gps/docs/antenna-gnss-config.md` |
| Tablet-side antenna firmware update | `AgroLine/unity-gps/docs/antenna-firmware-update.md` (branch `antenna-ota`) |
| App update, rollback, roll-forward | `AgroLine/unity-gps/docs/build-and-release.md` |
| Rules for AI agents | [`AGENTS.md`](../AGENTS.md) |

---

## 1. The system in one picture

```text
 ┌──────────────────────── antenna (on the tractor roof) ──────────────────────┐
 │                                                                             │
 │   u-blox M10 GNSS module ──UART 115200──► ESP32 ──Wi-Fi SoftAP──► tablet    │
 │   (NMEA out, UBX config in)              192.168.4.1             AgroLine   │
 │                                          SSID AgroLine-GNSS      Unity app  │
 └─────────────────────────────────────────────────────────────────────────────┘

  ESP32 firmware: reads NMEA, keeps the best of every N fixes, serves /stream,
  configures the module over UBX, accepts firmware updates (/flash).
  Tablet app: draws the route from /stream, owns the GNSS settings
  (/gnss/settings), and installs antenna firmware it carries (/flash).
```

The tablet is the **source of truth** for the module's settings. The antenna
firmware is an access layer: it validates, applies, stores and reapplies what
the tablet asked for.

## 2. Where everything lives

| Folder | Repo / remote | What it is | Branch that matters |
| --- | --- | --- | --- |
| `~/git/personal/esp32_wifi` | **libre** firmware, `all-rib/esp32-wifi-gnss` (`origin`); `smainex` remote = the official repo | The antenna firmware. **All new firmware work goes here.** | `m10-settings-ota` (on top of `info-route-and-gnss-docs`) |
| `~/git/personal/esp32_wifi-platform` | libre, worktree | Deferred platform work (router library, register descriptors, /device pages) | `platform` |
| `~/git/public/Smainex/AgroLine` | AgroLine app, `wagnerpintodelima/AgroLine` | Unity tablet app (`unity-gps/`) | `beidou-toggle` (GNSS sync, may be merged), `antenna-ota` (firmware updates + APK resume; **never merged**) |
| `~/git/public/Smainex/AgroLine-Antenna-Bluetooth` | official antenna firmware | Product firmware; parked router-uplink WIP | `wip/router-uplink` |
| `~/git/public/Smainex/AgroLine-Antenna-gnss` | official firmware, worktree | **Old** uncommitted copy of the M10 work. Superseded by libre; do not continue it. | `gnss-m10-config` |

The libre and official firmware share history (libre has `smainex` as a remote).
Libre moved the GNSS code into `components/gnss/` and says "device" where the
official repo says "antenna"; otherwise a patch from one usually applies to the
other.

## 3. Hardware

| Part | Detail |
| --- | --- |
| Board | ESP32-D0WD-V3, 4 MB flash, dual core. Bench unit MAC `a4:f0:0f:60:6e:10` (SoftAP / BSSID `a4:f0:0f:60:6e:11`). |
| GNSS | u-blox M10 (MAX-M10S class). Ships at 10 Hz, 115200 baud, all constellations in its own saved config. |
| LED | GPIO2: five blinks at boot, then toggles on every packet sent to a stream client. |
| Power | USB on the bench. A first board browned out on weak USB power; brownout detection is at level 0 (2.43 V). |

Wiring (the only one that matters):

```text
  M10 TX  ───────►  ESP32 GPIO16  (firmware "UART2" RX)
  M10 RX  ◄───────  ESP32 GPIO17  (firmware "UART2" TX)
  GND     ────────  GND
```

- Naming trap: the code's `UART2_PORT` is hardware `UART_NUM_1`, and its
  "UART1 probe" (GPIO9 RX / GPIO10 TX, `UART_NUM_2`) is a diagnostic probe. The
  boot log line `UART1: probing at ... baud` repeating is normal.
- To sniff the module with a USB-UART adapter (CP2102), connect **adapter RX to
  M10 TX and GND only**. Never connect adapter TX to the M10 RX line: it fights
  the ESP32's TX and the module stops answering UBX. That cost a whole day once.
- USB serial ports swap names on replug. Identify a port by listening, not by
  name: `tools/serial_log.py /dev/ttyUSB0 --identify` (ESP32 console, NMEA, or
  noise).
- Indoors the module gets an intermittent fix (HDOP around 6). Test position
  quality outdoors.

## 4. The firmware (libre)

### Layout

```text
main/
  app_main.c        boot order, NVS init, task start
  wifi_ap.c         SoftAP (SSID/password from Kconfig)
  http_stream.c     all HTTP routes except OTA and /log; /stream workers
  ota_update.c      /flash, /flash/status, /flash/confirm, /flash/rollback; rollback timer
  log_stream.c      /log (ring buffer of every ESP_LOG line)
  app_version.c     "<a.b.c>+<ELF SHA prefix>-<flavor>"
  generic_task.c    LED
components/gnss/
  gnss.c            UART baud scan, NMEA parsing, best-of-N selection, config task, NVS set
  gnss_m10.c/.h     the 37-key M10 catalog: IDs, types, defaults, allowed ranges
  ubx.c/.h          UBX framing; refuses CFG-OTP (class 0x06 id 0x41)
  gnss_config_text.c/.h   text format of /gnss/settings and /gnss/config
tools/
  test/             host tests (plain C + Python), no ESP-IDF needed
  hardware_ota_test.py    flashes two builds and runs a real OTA over Wi-Fi
  serial_log.py     log the console without resetting the board
sdkconfig.defaults  bench defaults;  sdkconfig.field  field network
```

### Boot sequence

1. Log hook (`/log` captures everything from here).
2. **OTA state**: if this image is new and unconfirmed, start the 180 s rollback
   timer and make the task watchdog reset instead of warn (see §7).
3. NVS, LED, SoftAP, GNSS init, HTTP server, worker tasks.
4. GNSS init task scans UART baud rates (4800 … 115200) until a valid NMEA
   sentence arrives, then the config task reads the M10 and applies the stored
   set: `module config (boot): ok; 37 keys, 0 differed`.

### HTTP routes (all on `http://192.168.4.1`)

| Route | Use |
| --- | --- |
| `GET /stream` | Live NMEA (GGA+RMC pairs) as `application/octet-stream`; the tablet reads this |
| `GET /view` | Same bytes as `text/plain`, for a browser |
| `GET /log` | Firmware log, recent history then live |
| `GET /info` | `mac`, `mac_ap`, `version` |
| `GET/POST /gnss/settings` | Tablet-driven M10 settings (contract below) |
| `GET/POST /gnss/config` | Legacy BeiDou-only route, for old app builds |
| `POST /write` | Mock GNSS input (replaces UART data while active) |
| `GET /gnss/loopback` | UART loopback self-test (TX wired to RX) |
| `POST /flash`, `GET /flash/status`, `POST /flash/confirm`, `POST /flash/rollback` | OTA (§7) |

### GNSS pipeline

- **Selection**: the firmware publishes the lowest-HDOP pair out of every N
  consecutive GGA+RMC pairs, N = the **filtering index** (`ESP-FILTERING_INDEX`,
  1–20, default 3). `/stream` rate = module rate / N (10 Hz / 3 ≈ 3.3 Hz).
  Groups are counted in pairs, not time, so they stay aligned with the module.
- **No-fix pairs are forwarded**, so the tablet sees "connected, no signal"
  instead of silence; a real fix always wins a group (no-fix carries HDOP 99.99).
- **HDOP filtering is the tablet's job.** `GNSS_MAX_HDOP_TENTHS` exists but is 0
  (off): dropping fixes makes `/stream` silent and the tablet reconnects after
  ~4 s.
- `fix_hz` (in `/gnss/settings`) counts real fixes per second before selection.
  10 Hz with BeiDou B1C is above the datasheet's 8 Hz at the default CPU clock;
  watch `fix_hz` outdoors.

### GNSS settings contract (`/gnss/settings`)

- `GET`: status lines `module=ok|configuring|not_responding`, `rate_hz=`,
  `fix_hz=`, then one `NAME=value` per catalog key (u-blox key names, e.g.
  `CFG-RATE-MEAS=100`), plus `ESP-FILTERING_INDEX=`. Unknown key on the module:
  `NAME=unsupported`. Module silent: `503` and no key lines. Busy: `409`.
- `POST`: `NAME=value` lines (any subset) or `reset`. All lines are validated
  first (`400` and nothing applied on a bad one); then merged into the stored
  set (NVS `gnss`/`settings`), written to the module (only keys that differ),
  and read back (`200`, or `503` if the module did not confirm).
- Writes go to the module's **RAM layer only**. Its own saved config (BBR,
  flash) is never touched; the ESP reapplies the stored set at every boot.
- `module=ok` means the module answered, even if it refused a value (refused keys
  read back different). The tablet relies on that to never repeat a refused
  write but to retry a write the module never received.
- Allowed values are in `README.md` ("GNSS settings sync") and enforced by
  `gnss_m10_value_accept()`.

### Networks and build profiles

| Profile | SSID | Password | Build |
| --- | --- | --- | --- |
| bench (default) | `esp32_wifi` | `esp32stream` | `make build` |
| field | `AgroLine-GNSS` | `agroline123` | `make build PROFILE=field` (own `build-field/` and sdkconfig) |

The tablet app knows both (plus the old bench name `esp32-stream`) in
`AntennaWifiLease.KnownNetworks`.

### Versioning

`PROJECT_VER` (`a.b.c`) in the top-level `CMakeLists.txt`, currently `1.3.3`.
The device reports `1.3.3+dc42507f5-main`: version, first 9 hex of the ELF
SHA-256 (identifies the exact build), flavor. **Raise it for every release**:
the app offers an update only when its bundled image has a higher `a.b.c`.

## 5. Build, flash and test the firmware

ESP-IDF v6.0.1 is installed at `~/.espressif`; the Makefile activates it per
command.

```sh
make build                         # bench build -> build/esp32_wifi_stream.bin
make build PROFILE=field           # field network -> build-field/
make flash PORT=/dev/ttyUSB0       # bootloader + partition table + otadata + factory app
make -C tools/test                 # host tests (UBX, catalog, settings text, pipeline)
make menuconfig                    # change Kconfig values for this checkout
```

- `sdkconfig` is **not tracked**. Changing a Kconfig default does not change an
  existing `sdkconfig`; edit the value there or use `menuconfig`.
- Log the console without resetting the board:
  `~/.espressif/tools/python/v6.0.1/venv/bin/python tools/serial_log.py /dev/ttyUSB0 esp.log`.
  Stop it before `make flash` (one program per port).
- `make flash` boots the **factory** slot and clears the OTA selection. Use it
  for the first install of a board, or to recover one over USB.
- `make test-hardware*` targets run `tools/hardware_ota_test.py` (USB flash,
  join the SoftAP from the PC, OTA, confirm). See `README.md`.

## 6. The tablet app side (AgroLine Unity)

Repo `~/git/public/Smainex/AgroLine`, project `unity-gps/`, Unity
`6000.2.12f1` at `/opt/games/unity/6000.2.12f1/Editor/Unity`.

| File (under `unity-gps/Assets/`) | Role |
| --- | --- |
| `BlueUnity/Scripts/BluetoothConnectionExample/WifiManager.cs` | Reads `/stream`, finds the antenna (192.168.1.1 / 192.168.4.1), runs the GNSS settings sync, Antena settings rows |
| `Scripts/AntennaGnssConfig.cs` + `Resources/GnssSettings/m10.json` | Desired M10 settings (38 entries: 37 keys + filtering index), response parser, diff |
| `Scripts/AntennaFirmwareUpdater.cs` | Antenna firmware update flow (branch `antenna-ota`) |
| `Scripts/AntennaFirmwareImage.cs` | Parses the bundled image and `/flash/status` |
| `Scripts/AntennaWifiLease.cs` + `BootRelayFileProvider.androidlib/.../AntennaWifiRequest.java` | Keeps the tablet on the antenna Wi-Fi during an update |
| `Resources/AntennaFirmware/esp32_wifi_stream.bytes` | The firmware image the app installs (a renamed `build/esp32_wifi_stream.bin`) |
| `Scripts/UI/AppUpdateFlow.cs`, `Scripts/SessionCacheSync.cs`, `Scripts/ResumableDownload.cs`, `Scripts/RollbackPackageStore.cs` | The app's own update (APK), resume, rollback |

Settings section "3 - Antena" (rows are registered once and never swapped):
Endereço da Antena, Habilitar BeiDou, Frequência GNSS (Hz), Índice de
Filtragem, Estado do GNSS, Firmware da Antena, Atualizar Firmware da Antena.

Build, test, install:

```sh
cd ~/git/public/Smainex/AgroLine/unity-gps
tools/run_unity_tests.sh editmode            # ~5 min; 6 known failures, see AGENTS.md
# APK (signed with the production key by the build itself):
/opt/games/unity/6000.2.12f1/Editor/Unity -batchmode -quit -projectPath "$PWD" \
  -executeMethod BuildScript.BuildProject -logFile /tmp/unity-build.log
adb install -r build/<name>.apk              # -r keeps the app's data
adb logcat -s Unity                          # app log, including [AntennaFirmwareUpdater]
```

The build **always** writes `build/AgroLine.apk`, which is also where the
current release APK is kept on this machine: move the release aside first, rename
the output afterwards, put the release back. Production certificate SHA-256:
`542f561b4d8e430107a356a3321ce706375857335f943ddd4b06119ec97b4ce1`
(`apksigner verify --print-certs`).

The bench tablet (GKL089, Android 11) is reached over Wi-Fi adb at
`192.168.1.81:<port>`; the port changes every time wireless debugging is turned
on. While the tablet is on the antenna's network, adb is offline: read
`adb logcat` after it comes back to the office Wi-Fi.

## 7. Over-the-air (OTA) firmware update

### Flash layout and what it guarantees

```text
 factory (1 MB)  ← written only over USB (make flash). Never by OTA.
 ota_0   (1 MB)  ┐ OTA writes the one that is not running; they alternate.
 ota_1   (1 MB)  ┘
 otadata         which slot boots + per-image state; two sectors, power-loss safe
 nvs             stored GNSS set, BeiDou choice, Wi-Fi calibration
```

- An update writes only the inactive OTA slot and `otadata`. The bootloader,
  the partition table and `factory` are never touched, so **there is always a
  bootable image**: if both OTA slots are lost, `factory` boots.
- A cut upload changes nothing: the boot slot is switched only after the whole
  image is written, its checksum matches and ESP-IDF validated it.
- A new image boots **pending**. It must be confirmed within 180 s or the device
  reboots, and the bootloader goes back to the previous image. A crash or reset
  of a pending image also rolls back.
- The rollback timer starts first thing at boot, and while pending the task
  watchdog **resets** instead of warning, so a new image that hangs also rolls
  back.
- While an image is pending, new uploads are refused (`409`): the previous image
  is the rollback target and must not be overwritten.

### The sequence

```text
 app/PC                                   antenna
   │ GET /flash/status ─────────────────► version, running slot, next_slot, pending?
   │ POST /flash (image, X-Firmware-SHA256)
   │ ───────────────────────────────────► write next_slot, verify, select it
   │ ◄─────────────────────────── 200 "rebooting into pending image"
   │                                       restart (0.75 s), boot new image (~0.6 s)
   │                                       rollback timer 180 s starts
   │ (tablet rejoins Wi-Fi)
   │ GET /flash/status ─────────────────► new version, pending=yes, running=next_slot
   │ POST /flash/confirm ───────────────► image marked valid, timer stopped
   │ GET /flash/status ─────────────────► pending=no  => done
```

From a PC on the antenna's Wi-Fi:

```sh
sha=$(sha256sum build/esp32_wifi_stream.bin | cut -d' ' -f1)
curl -H "X-Firmware-SHA256: $sha" --data-binary @build/esp32_wifi_stream.bin http://192.168.4.1/flash
curl http://192.168.4.1/flash/status            # wait for the new version, pending=yes
curl -X POST http://192.168.4.1/flash/confirm
```

### How the app does it (`AntennaFirmwareUpdater`, branch `antenna-ota`)

- **When**: automatically once per app session when a connected antenna has an
  older `a.b.c`; from the home screen update button when there is no internet
  (on the antenna's Wi-Fi that is normal); or from "Atualizar Firmware da
  Antena" (which also offers to reinstall the same version).
- **Identity**: the app reads version and ELF SHA-256 from the bundled image's
  ESP-IDF app descriptor. It confirms only when `/flash/status` shows that exact
  ELF prefix **running from the slot it wrote** (a reinstall of the same image
  answers with the same version from the old slot until the restart).
- **Keeping the tablet on the antenna**: when the antenna's access point
  disappears, Android joins another saved network and does not come back. The
  app therefore holds an app-owned Wi-Fi request (`WifiNetworkSpecifier`)
  pinned to the antenna's SSID and BSSID:
  - The first request for an antenna shows Android's "allow AgroLine to
    connect" dialog; Android stores the approval per access point, so later
    requests connect without asking.
  - During the restart the app makes a fresh request 5 s after the upload and
    every 10% of the window (~18 s) while the antenna is silent. Without a BSSID
    it asks only once, so Android cannot spam the dialog.
  - Android 8/9 cannot do this; the update still runs and the dialog tells the
    operator to rejoin by hand.
- **Failures**: every recoverable one (no answer, Wi-Fi, upload, rejected,
  timeout) offers "Tentar de novo". If the app is closed after the upload, the
  next connection finds its own image pending and confirms it.
- **Bench result** (14 Oct 2026, 1.3.1 → 1.3.2): upload 883 KB in 7.1 s, new
  image up at 0.6 s, tablet back at 7.2 s, confirmed at 8.2 s.

### Releasing new antenna firmware through the app

1. Change the firmware in libre; raise `PROJECT_VER`.
2. Build the profile the tablets use: `make build PROFILE=field` for field
   tablets (`make build` only for the bench).
3. Copy the image into the app:
   `cp build-field/esp32_wifi_stream.bin <AgroLine>/unity-gps/Assets/Resources/AntennaFirmware/esp32_wifi_stream.bytes`
4. Run the EditMode tests, build the APK, install, and update one antenna on the
   bench before shipping.

### Security

The SHA-256 header only detects a damaged transfer. Anyone on the antenna's
Wi-Fi can install any image. Signed-image verification (ESP-IDF signed apps) is
not enabled yet.

## 8. The app's own update (APK)

- Check → download → install, with **Tentar de novo / Ver log / Cancelar** on
  every failure.
- The download has **no timeout**; a **Cancelar** button stops it and keeps
  what was downloaded. The partial file (`package_<checksum>.zip.part`) survives
  failures and app restarts; the next attempt asks the server for the rest with
  `Range: bytes=<size>-`. The SHA-256 from the server checks the whole file; a
  mismatch is the only thing that throws the partial file away. Whether the
  server honours `Range` is not known yet; if not, the download simply restarts.
- The previous APK is kept (`PersistentData/_BootRelayRollback/`, exactly one).
  Android refuses to install a lower version over a higher one, so the rollback
  control (developer mode) copies it to `Download/AgroLine/` and shows the steps:
  uninstall AgroLine (this **erases routes and settings**), then open the APK from
  the Files app.
- The normal way to undo a bad release is to **roll forward**: publish the old
  code again with a higher version (`docs/build-and-release.md`).

## 9. What you can change, and what you must not

### Free to change

- Tablet desired values in `m10.json` (within the allowed ranges), UI texts,
  filtering index, GNSS rate 1–10 Hz.
- Firmware features in libre, with a `PROJECT_VER` bump.
- Kconfig values for your own checkout (`sdkconfig`, `menuconfig`).
- GNSS Kconfig defaults (they only apply until a tablet has sent its set).

### Change only together with the other side

| If you change… | …also change | Why |
| --- | --- | --- |
| Catalog keys in `gnss_m10.c` | `m10.json` and `AntennaGnssConfig.CatalogSize` | Both sides must list the same keys |
| `/gnss/settings` format | `AntennaGnssConfig` parser | Contract between firmware and app |
| Field or bench SSID/password | `AntennaWifiLease.KnownNetworks` | Otherwise the app cannot rejoin the antenna after an update, and the update is refused |
| `CONFIG_OTA_CONFIRM_TIMEOUT_SECONDS` (180) | `AntennaFirmwareUpdater.ConfirmWindowSeconds` | The app's countdown and retries are sized to it |
| `/flash*` routes or `/flash/status` format | `AntennaFirmwareImage` / `AntennaFlashStatus` | Old field antennas and old apps must keep working |
| Project name `esp32_wifi_stream`, target chip | `AntennaFirmwareImage.ExpectedProjectName` | The app refuses other images |
| Anything in the firmware | `PROJECT_VER` | Otherwise the app never offers it |

### Never

- **Never send UBX CFG-OTP (class `0x06`, id `0x41`).** It burns the M10's
  one-time-programmable memory (high-performance mode) permanently. `ubx.c`
  refuses to encode it; keep it that way.
- Never write the module's BBR or flash configuration layers; RAM only.
- Never bundle a bench image (`esp32_wifi`) into an app for field tablets, or the
  reverse: the antenna would come back on another network, the tablet could not
  rejoin it, and the update would roll back.
- Do not try to change the partition table or bootloader over OTA. It is not
  possible; it needs a USB reflash of every unit.
- Do not disable rollback (`CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`), let the
  firmware confirm itself, or remove the "no upload while pending" guard.
- Sign APKs with the production key only, never the debug key.
- Do not merge `antenna-ota` into AgroLine, and do not push anything without
  Allan. `sdkconfig.field` contains the field password: keep it out of any
  public remote.
- Do not commit `unity-gps/Assets/Resources/Generated/*` from feature branches
  (every build rewrites them).

## 10. Troubleshooting

| Symptom | Cause / fix |
| --- | --- |
| Module never answers UBX ("not_responding") | A USB-UART adapter's TX is on the M10 RX line. Adapter RX + GND only. |
| Serial output is garbage at 115200 | Wrong device (ports swap) or a floating RX line. `serial_log.py --identify`. |
| `make flash`: "multiple access on port" | A logger has the port; stop it. |
| Kconfig change has no effect | `sdkconfig` already holds the old value; edit it or `menuconfig`. |
| Satellites stuck at 12 in the app | GGA's `numSV` is capped at 12 by the NMEA spec; GNS reports up to 99. |
| `fix_hz` below `rate_hz` | Too many constellations for the rate (BeiDou B1C + 10 Hz), or poor sky. |
| Antenna update rolled back | The tablet did not get back within 180 s. `adb logcat -s Unity` shows the reconnect attempts. |
| App update "failed" on the antenna's Wi-Fi | That network has no internet; the button now checks the antenna firmware instead. |
| Unity build killed but still running | Unity ignores SIGTERM in batch mode: `kill -9` it and its `bee_backend` children. |
| adb shows the tablet `offline` | It is on the antenna's network, or wireless debugging restarted on a new port. |

## 11. Open items

- Confirm only after a health check (NMEA on `/stream`) and add an app button
  for `/flash/rollback`.
- Detect a failed Android install of a downloaded APK instead of offering it
  again.
- Brownout level (raise to about 2.7 V?) and a rule that `factory` is always a
  known-good field build.
- Signed antenna firmware.
- Find out whether the update server honours `Range` (the update log shows the
  download mode: `Append` = resumed, `Restart` = ignored).
- Not yet run on the tablet: resume after closing the app mid-update, rollback
  copy to Downloads, APK cancel/resume against the real server.
- `README.md`'s task table does not list the GNSS config task yet.
- The old M10 copy in the official firmware worktree (`AgroLine-Antenna-gnss`)
  can be dropped once nothing more is needed from it.

## Glossary

| Term | Meaning |
| --- | --- |
| SoftAP | The Wi-Fi access point the ESP32 creates |
| BSSID | MAC address of an access point; pins "this exact antenna" |
| OTA slot | `ota_0` / `ota_1`, where updates are written |
| Pending | A new image that has booted but not been confirmed yet |
| ELF SHA prefix | First hex digits of the build's ELF hash; identifies one exact build |
| RAM layer | The M10's volatile configuration; lost on module power-off, reapplied by the ESP |
| Filtering index | N in "publish the best of every N fixes" |
| Roll forward | Undo a bad release by publishing the old code with a higher version |


## Motion-based power policy (bench candidate 1.3.4, 2026-12-08)

`CONFIG_POWER_SAVE` enables DFS 160/80 MHz before Wi-Fi starts (no automatic light sleep).
With MPU-6050 fusion and recent IMU samples, the supervisor requests REST after 300 seconds
without motion: M10 backup, MPU accelerometer at 20 Hz, no gyro/FIFO traffic, navigation fusion
paused. The AP and HTTP remain available. At 1200 seconds total without motion, the MPU arms
its motion interrupt, then ext0 on GPIO32 wakes the ESP from deep sleep. Deep sleep disconnects
Wi-Fi/HTTP. The normal boot path wakes the M10 before baud scan and reapplies its RAM set.
Builds without MPU fusion, or with no recent motion samples, stay ACTIVE. The motion detector
is separate from navigation standstill: 5 Hz high-pass, provisional 48 mg RMS (CONFIG_POWER_MOTION_RMS_MG), 100 ms windows
in ACTIVE and 200 ms in REST, requiring 500 ms sustained in ACTIVE (five windows), 600 ms in REST (three).
`peak_mg`, `last_motion_mg` and `motion_events` expose the trigger diagnostics. Engine vibration and tablet rejoin have not been validated.

`main/power_save.c` owns policy; the existing supervisor task calls its tick once a second.
GNSS config and fusion tasks execute asynchronous power requests on their own UART/I2C buses.
A failed transition restores the peripherals and leaves the network accessible. Uploading OTA,
pending confirmation, and a requested rollback inhibit sleep. The final sleep commit excludes
OTA admission atomically. Connected stream clients do not keep the antenna awake by default;
the internal NVS `power/hold_client` option enables that behavior when set to 1.

- `GET /power`: plain `key=value` text, like `/info`.
- `GET /power/status`: JSON for a receiver on the PC: state, reason, idle/uptime seconds,
  motion source/level, GNSS backup, OTA hold, error, firmware identity, AP MAC and wake cause.
- No page assets, styling, charts or current sensor are embedded in this feature.
- The existing PC server in kalmann-tracker (`tools/signal_live.py`, :8766) receives telemetry;
  its `/api/power` retains the last value with age/availability during sleep. A plain status
  line appears in its page and in the existing tuning page (:8765). NMEA recording is independent.

Build with `python3 tools/power/build.py --profile mpu` (or `stock`, `bno`). The MPU profile has
fault injection off and the normal 600-second reset-controller stability window. Default
output: `build-power/esp32_wifi_stream.bin`. This candidate is experimental; older probe current
measurements do not establish the integrated image's current or wake/rejoin behavior.

Bench observation, 2026-12-08, candidate `1.3.4+80b5ea012-power`: natural REST at300-305 s
idle; input95mA (Allan). Deep sleep at1207s idle, input13mA; AP/HTTP offline. After Allan
moved the unit, reset cause DEEPSLEEP and wake=motion confirmed; same AP rejoined automatically,
M10 settings reapplied by9.316s uptime, local telemetry/NMEA back by13s uptime. Position fix,
tractor idle discrimination, long false-wake behavior and tablet reconnect remain unverified.
Supply voltage was not reconfirmed for these current readings; they are supply input current.
