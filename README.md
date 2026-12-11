# ESP32 SoftAP byte stream

New here? Start with [`docs/developer-guide.md`](docs/developer-guide.md): the
whole system (hardware, tablet app, OTA, what must not change). AI agents:
[`AGENTS.md`](AGENTS.md).

ESP-IDF SoftAP with GNSS read and mock-input endpoints:

```text
GET  http://192.168.4.1/stream
GET  http://192.168.4.1/view
GET  http://192.168.4.1/log
GET  http://192.168.4.1/info
GET  http://192.168.4.1/gnss/settings
POST http://192.168.4.1/gnss/settings
GET  http://192.168.4.1/gnss/config      (legacy)
POST http://192.168.4.1/gnss/config      (legacy)
POST http://192.168.4.1/write
POST http://192.168.4.1/flash
GET  http://192.168.4.1/flash/status
POST http://192.168.4.1/flash/confirm
POST http://192.168.4.1/flash/rollback
```

The implementation is reduced from the ESP-IDF `wifi/getting_started/softAP`
and `protocols/http_server/async_handlers` examples, the FreeRTOS
`basic_freertos_smp_usage` queue example, the FreeRTOS software timer API, and
the GPIO blink example. The OTA path is reduced from ESP-IDF's
`system/ota/native_ota_example`. GNSS parsing and UART2 baud scanning are
adapted from my personal usb-serial-mocking repository.

The `/stream` endpoint sends selected original NMEA bytes directly as HTTP chunks
with content type `application/octet-stream`. A browser cannot render that MIME
type inline and downloads it instead. `/view` sends the exact same bytes from
the same bounded worker pool but with content type `text/plain`, so a browser
tab displays it live instead of downloading it; use `/stream` for a file/program
to consume and `/view` to watch it in a browser. The `/write` endpoint
temporarily replaces UART2 parser input with an uploaded GNSS mock stream.

`/info` answers device identity as `key=value` lines, the same shape as
`/flash/status`: `mac` (the factory base MAC, matching `esptool read_mac` and
the per-device hardware-test logs), `mac_ap` (the SoftAP address, base+1) and
`version`. A client joined to the SoftAP already sees `mac_ap` as its BSSID; the
route exists so it can also learn the base MAC, which no radio ever advertises,
and confirm that the device answering is the access point it is associated with.

`/log` tails the same formatted output `idf.py monitor` prints over USB serial.
`esp_log_set_vprintf()` installs a hook that copies every `ESP_LOGx` line into a
4 KB ring buffer and still forwards to the original handler, so the serial
console is unaffected. One worker drains that ring buffer per connected
`/log` client; a new line wakes the worker instead of polling. Only one `/log`
client is supported at a time, matching the single mock GNSS writer above. A
client that connects after boot still receives whatever recent history (up to
4 KB) is still held in the ring buffer before it continues live.

## Task layout

ESP-IDF already runs on FreeRTOS and creates internal Wi-Fi, HTTP daemon, and
timer-service tasks. This application adds these unpinned tasks:

| Task | Initialization function | Responsibility |
| --- | --- | --- |
| `wifi_stack` | `wifi_ap_stack_init()` | Processes SoftAP station join and leave events received through a FreeRTOS queue. |
| `gnss_init` | `gnss_stack_init()` | Initializes UART2 and scans baud rates until a checksum-valid NMEA sentence is found. It then launches `gnss_uart` and deletes itself. |
| `gnss_uart` | `gnss_init_task()` | Drains locked UART2 input. Its bytes are ignored while an HTTP GNSS override is active. |
| `gnss_filter` | `gnss_stack_init()` | Selects the lowest-HDOP candidate in each timer window and overwrites a one-item publication queue. |
| `http_stack` | `http_stream_stack_init()` | Drains the latest publication queue, updates a shared snapshot, and wakes stream workers. |
| `http_worker` | `http_stream_stack_init()` | Owns one asynchronous `/stream` or `/view` response. Two instances run by default and both URIs draw from the same bounded pool. |
| `http_write` | `http_stream_stack_init()` | Owns the single asynchronous `/write` upload and forwards its bytes into the GNSS parser. |
| `ota_worker` | `ota_update_stack_init()` | Receives one asynchronous `/flash` upload, verifies it, writes the inactive OTA slot, and selects it for the next boot. |
| `log_worker` | `log_stream_start_task()` | Owns the single asynchronous `/log` response and tails the ring buffer filled by the `esp_log_set_vprintf()` capture hook. |
| `relay` | `relay_link_stack_init()` | Sends the section relay byte on RS485 every 200 ms (and at once on a change) and reads the board's reply. See [Section relays](#section-relays). |
| `relay_udp` | `relay_link_start_udp_task()` | Receives the tablet's section commands on UDP port 5005 and answers each with the link's status. |
| `generic` | `generic_stack_init()` | Event-driven LED template task. GPIO2 blinks five times at startup, remains off while idle, and toggles after each packet successfully sent to an HTTP client. |

The HTTP daemon stays available while endless responses run in worker tasks.
Two `/stream` clients are accepted by default; an additional request receives
`503 Service Unavailable`. Each worker tracks its last-sent sequence number.
A slow client skips obsolete points and receives the newest available point
instead of accumulating a backlog.

## GNSS input

UART2 reads the external UART device on the same pins as the reference bridge:

```text
UART2 TX: GPIO17
UART2 RX: GPIO16
```

The scanner probes `4800`, `9600`, `19200`, `34800`, `38400`, `57600`, and
`115200` baud until it sees a checksum-valid NMEA sentence. It then starts the
steady-state UART reader and the M10 configuration task.

The ESP publishes the lowest-HDOP pair of every **N consecutive** GGA/RMC
pairs, N being the **filtering index** (`ESP-FILTERING_INDEX`, 1..20). The
tablet sets it at runtime through `/gnss/settings`, like the u-blox keys; it
is stored with the set in NVS and never touches the module.
`GNSS_SELECTION_PAIRS` (3) is only the default. `/stream` runs at the module's
navigation rate / N: 10 Hz with N = 3 → ~3.3 Hz, with N = 5 → 2 Hz, while the
module keeps computing at its full rate. Groups are counted in
pairs, not time, so they stay aligned with the module's epochs. No-fix pairs
(GGA quality 0, RMC status V) are forwarded unchanged: the tablet recognises an
antenna by its NMEA and shows "connected, no GNSS signal" from them.
Quality filtering by HDOP is the tablet's job (its own configurable filter).
`GNSS_MAX_HDOP_TENTHS` can make the firmware discard real fixes above a limit,
but it is 0 (off) by default: discarding leaves `/stream` silent while the fix
stays poor, and the tablet treats ~4 s of silence as a lost antenna and
reconnects. `fix_hz` counts only pairs where both GGA and RMC report a fix,
before selection (it reflects the module, not the stream). No-fix pairs count
as samples in a group, so the stream never goes silent; a real fix always wins
over them because they carry HDOP 99.99. Setting `GNSS_SELECTION_WINDOW_MS`
above zero replaces the count with a timer window (a 500 ms window caps
output at 2 Hz, and a timer drifts against the module's epochs).

The publication queue has length one and intentionally overwrites stale data.
The HTTP dispatcher fans that newest value out to both stream workers, so one
client cannot consume data that another client still needs.

### GNSS module configuration

`components/gnss/gnss_m10.c` is the **catalog** of the 37 u-blox M10 keys this firmware
may read and write: key ID, size, u-blox name, allowed values and a firmware
default. The **desired values belong to the tablet** (see "GNSS settings sync"
below). The device stores the last set the tablet applied in NVS (`gnss` /
`settings`, key-ID/value pairs) and reapplies it at every boot, so the module
is configured before a tablet connects. Until a tablet has sent a set, the
firmware defaults apply: 115200 baud, 10 Hz, GPS, Galileo, QZSS and BeiDou B1C,
with GLONASS, SBAS and unused output messages off.

Every pass reads the module's RAM, writes only the keys that differ (output
messages, then baud, then navigation, then all signal keys together) and reads
everything back. Writes go to the RAM layer only: never BBR, flash or the OTP
message, so a module power cycle returns it to its own saved configuration and
the ESP reapplies the set. The requested rate is not proof of the achieved fix
rate; check `fix_hz`.

### GNSS settings sync (tablet-driven)

`GET /gnss/settings` reads every catalog key from the module now, plus the
ESP-side `ESP-FILTERING_INDEX` (always reported, even when the module is
silent; a POST that changes only it does not touch the module):

```text
module=ok
rate_hz=10
fix_hz=9.8
CFG-UART1INPROT-UBX=1
...
CFG-RATE-MEAS=100
...
CFG-SIGNAL-QZSS_L1CA_ENA=1
```

A key the module firmware does not know reads `NAME=unsupported`. If the
module does not answer: `503` with `module=not_responding` and no key lines.
During a configuration pass: `409`.

`module=ok` means the module answered, even if it refused a value: refused
keys simply read back different. `module=not_responding` means it was silent,
so nothing was written and a client may send the same set again. The tablet
relies on that distinction to retry silent writes but never repeat refused
ones.

`POST /gnss/settings` takes `NAME=value` lines (any subset of the catalog), or
the single line `reset`:

```sh
curl --data-binary $'CFG-SIGNAL-BDS_ENA=0\nCFG-RATE-MEAS=200' http://192.168.4.1/gnss/settings
curl --data-binary 'reset' http://192.168.4.1/gnss/settings
```

Every line is validated before anything is applied (`400` names the first bad
line). The values are merged into the stored set, saved in NVS, applied, and
the response carries the read-back in the GET format: `200` when every posted
key reads back equal, `503` when the set was saved but the module did not
confirm, `409` during another pass. `reset` erases the stored set so the
firmware defaults apply again.

| Keys | Allowed values |
| --- | --- |
| `*_ENA`, `*INPROT*`, `*OUTPROT*`, `CFG-NAVSPG-INIFIX3D` | 0, 1 |
| `CFG-MSGOUT-*` (output rate per epoch) | 0..255 |
| `CFG-UART1-BAUDRATE` | 9600, 19200, 38400, 57600, 115200, 230400 |
| `CFG-RATE-MEAS` (ms) | 25..10000 |
| `CFG-RATE-NAV` | 1..127 |
| `CFG-NAVSPG-DYNMODEL` | 0, 2..12 |
| `CFG-NAVSPG-FIXMODE` | 1..3 |
| `CFG-NAVSPG-INFIL_MINELEV` (degrees, signed) | -90..90 |
| `CFG-NAVSPG-OUTFIL_PDOP` (x0.1) | 1..1000 |
| `CFG-NAVSPG-OUTFIL_PACC` (m) | 1..10000 |
| `ESP-FILTERING_INDEX` (ESP-side, best of N pairs) | 1..20 |

A baud change is applied with switch-and-confirm (NMEA plus read-back at the
new rate). A change to any `CFG-SIGNAL-*` key restarts the module's GNSS
engine; `/stream` pauses for 1-2 s. The tablet app keeps its desired values in
`unity-gps/Assets/Resources/GnssSettings/m10.json` and runs read → compare →
write differences → read back on every antenna connect.

### Legacy BeiDou route

`/gnss/config` predates `/gnss/settings` and is kept for older app builds; it
maps onto `CFG-SIGNAL-BDS_ENA` in the stored set. `GET /gnss/config` returns
plain `key=value` lines:

```text
beidou=1
beidou_saved=0
rate_hz=10
fix_hz=9.8
module=ok
```

`rate_hz` comes from the module's verified navigation period. `fix_hz` counts
valid physical UART fixes over the preceding 10 seconds, before output
selection; HTTP mocks are excluded. The first 10 seconds include the initial
zero history. It remains zero without valid fixes, even if the receiver emits
NMEA at 10 Hz. `module` is `ok`, `configuring`, or `not_responding`.

Save the BeiDou choice in the ESP's NVS and apply it to the module:

```sh
curl --data-binary 'beidou=0' http://192.168.4.1/gnss/config
curl --data-binary 'beidou=1' http://192.168.4.1/gnss/config
curl --data-binary 'beidou=default' http://192.168.4.1/gnss/config
```

`default` sets `CFG-SIGNAL-BDS_ENA` back to `GNSS_M10_BEIDOU_DEFAULT` in the
stored set. The module's own persistent configuration is not changed; the ESP
reapplies the stored set on boot. A signal change restarts the GNSS engine,
so valid stream output pauses while it reacquires a fix.

A confirmed update returns 200. A saved choice whose module did not confirm
returns 503 with the status body. Invalid bodies return 400; concurrent
configuration returns 409; persistence failures return a server error. Bodies
are limited to 64 bytes. Firmware without this route returns 404, which makes
the tablet hide the BeiDou control.

Host checks for UBX, configuration, body parsing, and valid-fix counting:

```sh
make -C tools/test
```

These checks do not establish UART wiring, module acknowledgements, achieved
navigation rate, or tablet behavior on physical hardware.

For a serial-only bench test, build a separate diagnostic image:

```sh
source ~/.espressif/tools/activate_idf_v6.0.1.sh
cmake -S . -B build/gnss-serial-selftest -G Ninja \
  -DGNSS_SERIAL_SELFTEST=ON -DSTREAM_APP_VERSION_FLAVOR=gnss-serial-selftest
ninja -C build/gnss-serial-selftest
```

`tools/test/gnss_serial_selftest.c` is linked only when that option is on.
On a board already flashed with this project's partition layout, program its
application image at `0x10000` and watch the USB serial console. It saves BeiDou
off, reboots and verifies it, saves on, reboots and verifies it, then restores
the original saved choice or firmware-default selection and verifies another
reboot. Success prints `GNSS_SERIAL_SELFTEST_PASS`. A failed check prints
`GNSS_SERIAL_SELFTEST_FAIL` and attempts to restore the original choice.
The test requests software reboots itself; do not power-cycle it mid-test.

Restore the regular image from `build/esp32_wifi_stream.bin` afterward.
`GNSS_SERIAL_SELFTEST` defaults to OFF and must stay off for release images.
This exercises the GNSS API used by HTTP; it does not establish HTTP transport
or tablet UI behavior.

### GNSS mock input

`POST /write` accepts one GNSS mock upload at a time. While a writer is active,
UART2 continues to be drained to avoid a hardware-buffer overflow, but its
bytes are ignored. Uploaded bytes pass through the same checksum validation,
GGA/RMC pairing, timer-based HDOP filter, and latest-value publication queue as
device bytes. When the upload ends, the best remaining uploaded candidate is
published before UART2 parser ownership resumes.

ESP-IDF's HTTP server does not support chunked request bodies. Upload a finite
mock file so curl sends a `Content-Length` header:

```sh
curl --data-binary @mock.nmea http://192.168.4.1/write
```

For a replay closer to a `4800`-baud device, limit the upload to roughly
`480` bytes per second:

```sh
curl --limit-rate 480 --data-binary @mock.nmea http://192.168.4.1/write
```

Keep one `/stream` request open in another terminal to observe the selected
output. A second simultaneous `/write` request receives `409 Conflict`.

### Direct UART mock input (no Wi-Fi)

`POST /write` requires joining the ESP32's SoftAP, which drops the host off
its normal network for the duration of the upload. On a bench where GPIO16
(UART2 RX) is wired directly to the same USB-serial adapter used for
flashing/console (`/dev/ttyUSB0` by default), a mock route can instead be
fed straight into the real device line, with no Wi-Fi involved:

```sh
path/to/mock_gps_serial.sh \
    -p /dev/ttyUSB0 -f 10 -y \
    path/to/route.gps
```

This is genuinely indistinguishable from a real device to the firmware:
bytes land on UART2 RX and go through the normal `gnss_init_task` baud scan,
`nmea_parser_feed()`, GGA/RMC pairing, and HDOP filter — none of the `/write`
override machinery in `http_stream.c` is involved. Match `-p`'s baud to one
of `UART2_BAUD_SCAN_RATES` in `gnss.c` (`mock_gps_serial.sh` defaults to
`115200`, the fastest of the six); the scanner cycles through all of them
every ~4.15 s and will lock onto whichever rate the script is actually
writing at. No device needs to be connected for this path — the scan loop
runs forever in its own task regardless, and SoftAP/HTTP startup never waits
on it.

`-f` sets the movement-cycle rate in Hz (one flush per `$G.RMC` line); use
`-f 10` to replay `teste.gps`/`route5_gnss.gps` at their recorded 0.1 s
cadence, or omit `-f` for the script's default 0.9 Hz pacing. `-t <seconds>`
switches to a fixed per-line delay instead. Press Enter while it's running
to pause/resume.

Because this shares the same cable as flashing and the boot/log console, do
not run `make monitor` or `idf.py monitor` at the same time as the mock
script — both want exclusive access to `/dev/ttyUSB0`.

## Section relays

The tablet switches the implement's sections through this antenna: it sends the
sections it wants on as a UDP datagram, the antenna passes them to the relay
board as one RS485 byte and tells the tablet what the board answered. The
tablet paints a section only once the board says its valve is on.

- **RS485:** hardware `UART_NUM_2`, GPIO25 TX / GPIO26 RX / GPIO27 DE (the
  UART's RTS in RS485 half-duplex mode: high only while a byte goes out), 9600
  8N1. Transceiver, DE + /RE wiring and the DE pull-down belong to the board
  design (3.3 V transceiver, or a level shift on RO: GPIO26 is not 5 V tolerant).
- **Byte, both ways:** bits 0-6 = sections 1-7 (bit 0 = the driver's left).
  `0xxxxxxx` = command (valves we want on), `1xxxxxxx` = the board's reply
  (valves it actuated). A received byte with bit 7 = 0 is never taken as a
  reply, so an echo of our own command cannot look like a valve that switched.
- **Repeat:** the byte goes out every 200 ms even when it is `0x00` (the board
  switches its relays off by itself after silence, and its replies are how the
  tablet learns that a board is there), and at once when the command changes.
- **Fail-safe:** `0x00` at boot before Wi-Fi starts, one second after the last
  accepted datagram, and while an OTA image is written (through its restart).
- **UDP, port 5005** (`main/relay_proto.h`): tablet -> antenna `'S'`, version 1,
  seq, mask, XOR of the four; antenna -> tablet `'R'`, version 1, seq, byte sent
  to the board, board mask, flags (1 board answered within 600 ms, 2 OTA hold,
  4 watchdog), board reply age in 10 ms (255 = never), XOR of the seven. A
  datagram whose seq is not newer than the last accepted one is ignored until
  the watchdog has dropped the command.
- **Status:** `curl http://192.168.4.1/relays` (byte sent, command, board
  mask and age, counters).
- **Bench:** `tools/relay_send.py 1 2` stands in for the tablet (sections 1 and
  2) and prints every answer; Ctrl+C and the relays go off within a second.
  Host tests: `make -C tools/test`.

## LED indication

GPIO2 blinks five times during startup and then remains off until an HTTP
stream client connects. Every packet successfully sent to a connected client
toggles the LED state. With two connected clients, a GNSS publication can cause
two quick toggles because each client receives its own copy.

## OTA firmware update

This board was detected as an `ESP32-D0WD-V3` with `4 MB` of flash. The project
uses ESP-IDF's standard two-slot OTA partition table: a factory application,
`ota_0`, and `ota_1`. Each application slot is `1048576` bytes. The current
build occupies `882400` bytes and leaves `166176` bytes of slot headroom.

The firmware version is `PROJECT_VER` (`a.b.c`) in the top-level
`CMakeLists.txt`. `GET /flash/status`, `GET /info` and the boot log report it as
`<a.b.c>+<ELF SHA-256 prefix>-<flavor>`, for example `1.3.0+9048d9a02-main`.
The AgroLine tablet app offers an update only when the image it carries has a
higher `a.b.c` than the device, so raise the version for every release.

Flash this layout over USB once before trying remote updates:

```sh
make flash-monitor
```

That command writes the bootloader, partition table, empty OTA selection data,
and factory application. Afterward, build and upload the complete application
image:

```sh
make build
sha256=$(sha256sum build/esp32_wifi_stream.bin | awk '{print $1}')
curl -H "X-Firmware-SHA256: $sha256" \
     --data-binary @build/esp32_wifi_stream.bin \
     http://192.168.4.1/flash
```

Upload only `build/esp32_wifi_stream.bin` to `/flash`. It is the bootable
application image for one OTA slot. Do not upload the `.elf`, bootloader,
partition table, `ota_data_initial.bin`, or a merged serial-flash image.

The ESP32 writes the inactive OTA slot and reboots into it. Reconnect to its
Wi-Fi network and confirm the new image within `180` seconds:

```sh
curl http://192.168.4.1/flash/status
curl -X POST http://192.168.4.1/flash/confirm
```

If confirmation does not arrive, the ESP32 reboots and ESP-IDF's bootloader
rolls back to the previous working image.

The confirmation timer starts first thing in `app_main`, before NVS, Wi-Fi and
GNSS init, so an image that hangs in any of them still rolls back. While an
image is unconfirmed, the task watchdog resets the chip instead of only
printing a warning, which also covers an image that hangs a core and with it
the timer. A crash or reset of an unconfirmed image is a rollback too: the
bootloader marks it aborted on the next boot. Confirmation restores the normal
warn-only watchdog.

An OTA update only ever writes the inactive `ota_0`/`ota_1` slot and the OTA
selection data. The bootloader, the partition table and the `factory` image are
never touched, so `factory` always boots if both OTA slots are lost. Keep the
`factory` image a known-good build for the network the device is deployed on.

### Slot sequence and automatic rollback

The device always keeps the previously confirmed image available while testing
the new image. It does not always roll back specifically to `ota_0`:

| Situation | New image boots from | If not confirmed within 180 seconds |
| --- | --- | --- |
| First OTA update after the USB factory flash | `ota_0` | Reboot and return to `factory` |
| Next update after confirming `ota_0` | `ota_1` | Reboot and return to `ota_0` |
| Next update after confirming `ota_1` | `ota_0` | Reboot and return to `ota_1` |

The OTA slots continue alternating. A manual reset or power loss before
`POST /flash/confirm` has the same rollback effect: on the next boot, the
bootloader rejects the unconfirmed image and starts the previous confirmed
firmware.

### Manual rollback

A working OTA image can also request an immediate rollback:

```sh
curl -X POST http://192.168.4.1/flash/rollback
```

If remote recovery is unavailable, connect USB and erase only the OTA
selection state. The factory application remains intact:

```sh
make factory-reset
```

`POST /flash` requires a fixed `Content-Length` and an
`X-Firmware-SHA256` header. It rejects oversized bodies, concurrent uploads,
checksum mismatches, and malformed ESP-IDF images without changing the next
boot slot. Flash writes can briefly delay `/stream` delivery.

The SHA-256 header detects corrupted uploads but does not authenticate who
built the firmware. This is suitable for development on the controlled SoftAP.
A production device should enable ESP-IDF signed-app verification and protect
the signing key before exposing remote updates more broadly.

## Build and flash

The top-level Makefile activates this machine's ESP-IDF installation inside
each command. From the project root, use:

```sh
make build
make flash
make monitor
make factory-reset
```

`make monitor` opens the interactive console and exits with `Ctrl+]`.
`make flash-monitor` flashes and then opens the console. `/dev/ttyUSB0` is the
default serial device. `make factory-reset` clears OTA boot selection over USB
and returns to the factory image. Override the port when necessary:

```sh
make flash PORT=/dev/ttyUSB1
make monitor PORT=/dev/ttyUSB1 BAUD=115200
```

### Single merged image (simplest)

A factory flash actually needs four pieces written at four fixed flash
offsets: the bootloader, the partition table, the OTA selection data, and the
application image. `make merge-bin` flattens all four into one image,
`build/merged-binary.bin`, with everything already placed at the right offset
inside it, so the whole device image is written starting at a single address,
`0x0`:

```sh
make merge-bin
make flash-merged PORT=/dev/ttyUSB1
```

`make flash-merged` depends on `merge-bin` and runs the equivalent manual
command for you:

```sh
esptool.py --chip esp32 -p /dev/ttyUSB1 write-flash 0x0 build/merged-binary.bin
```

This is the simplest path: one file, one address, one write.

### Four separate images (manual)

`make flash` writes the same four pieces individually, in one `esptool`
session, instead of one pre-merged image. Each piece has a fixed address that
must match the project's partition table and ESP-IDF's bootloader offset:

| Piece | File | Address |
| --- | --- | --- |
| Bootloader | `build/bootloader/bootloader.bin` | `0x1000` |
| Partition table | `build/partition_table/partition-table.bin` | `0x8000` |
| OTA selection data | `build/ota_data_initial.bin` | `0xd000` |
| Application image | `build/esp32_wifi_stream.bin` | `0x10000` |

The equivalent manual `esptool.py` invocation writes all four offsets in one
call:

```sh
esptool.py --chip esp32 -p /dev/ttyUSB1 write-flash \
    0x1000  build/bootloader/bootloader.bin \
    0x8000  build/partition_table/partition-table.bin \
    0xd000  build/ota_data_initial.bin \
    0x10000 build/esp32_wifi_stream.bin
```

Use this form when re-flashing only one piece (for example, just the app
image after a code change while keeping the existing partition table and OTA
state):

```sh
esptool.py --chip esp32 -p /dev/ttyUSB1 write-flash 0x10000 build/esp32_wifi_stream.bin
```

`build/flasher_args.json` always lists the current build's exact files and
offsets if the partition table or bootloader size ever changes.

Run `make help` to list wrapper targets. The project currently builds for the
classic `esp32` target.

## Hardware OTA test

The hardware integration runner builds two firmware identities, flashes the
factory-test image over USB UART, checks the UART boot log, connects the host to
the ESP32 Wi-Fi AP, uploads the main image through `/flash`, waits for the OTA
boot log, confirms the pending image through `/flash/confirm`, sends a paced
mock GNSS route through `/write`, and finally makes a best-effort check for
live GNSS data.

The full test needs:

```text
USB UART: /dev/ttyUSB0-99 or /dev/ttyACM0-99
SoftAP:   esp32_wifi / esp32stream by default
HTTP:     http://192.168.4.1/flash
```

Build the two test images without touching hardware:

```sh
make test-hardware-builds
```

Run only the local UART portion, stopping before Wi-Fi/OTA:

```sh
make test-hardware-boot
```

Verify the device over Wi-Fi without performing an OTA update. This flashes
the factory image, connects the host to the ESP32 AP, and confirms the device
is emitting NMEA:

```sh
make test-hardware-wifi
```

The `GNSS WiFi` step passes when `GET /log` replays the firmware's
`UART2 locked at <N> baud` line, which is printed for any checksum-valid NMEA
sentence, so a device with **no fix yet still passes**. If `GET /stream`
additionally carries data — which only happens once the device has a real
positional fix — the step notes that as a bonus. This is the `--skip-ota` path
of the runner (`test-hardware-boot` now also passes `--skip-wifi` to keep its
UART-only meaning).

Run the full test when the host can be moved to the ESP32 Wi-Fi network:

```sh
make test-hardware
```

If you connect the host Wi-Fi yourself and do not want the runner to touch
`wpa_supplicant`/DHCP, use:

```sh
make test-hardware-manual-wifi
```

`make test-harware` is kept as a typo alias for the same target.

The runner prints only step status by default. Normal build, flash, serial,
network, and HTTP details go under `build/hardware-tests/logs/` and are shown
only when a step fails.

While a step is running in an interactive terminal, the runner refreshes one
temporary line such as `Upload: Working.. (UART flash) 34s`. Force or disable
that line with `TEST_PROGRESS=always` or `TEST_PROGRESS=off`.

```text
Build: success
Serial-available: success (/dev/ttyUSB0)
Upload: success
First-boot: success (version:763dd27-dirty+49a60c0cf6bd-factory-test)
Network available: success and connected
OTA flash: success
Second-boot: success (version:763dd27-dirty+83de7f45b5aa-main)
Binary confirmation: success
GNSS mocking: success
real GNSS: warning (no GNSS data available)
```

By default the full target stops the host `wpa_supplicant`/DHCP stack for
`wlan0`, starts a temporary `wpa_supplicant` for `esp32_wifi`, obtains DHCP,
and then verifies `http://192.168.4.1/flash/status`. That requires root or
passwordless `sudo`; if the host is already connected manually, run the Python
runner with `--no-manage-wifi`.

The runner auto-discovers `/dev/ttyUSB*` and `/dev/ttyACM*` devices and probes
them with `esptool`. Override the port, HTTP base URL, Wi-Fi interface, or AP
credentials when needed:

```sh
make test-hardware PORT=/dev/ttyUSB1 TEST_BASE_URL=http://192.168.4.1
make test-hardware TEST_WIFI_IFACE=wlan0 TEST_WIFI_SSID=esp32_wifi TEST_WIFI_PASSWORD=esp32stream
```

The same runner is exposed through generated Ninja targets:

```sh
ninja -C build hardware-test-builds
ninja -C build hardware-test-boot
ninja -C build hardware-test-manual-wifi
ninja -C build hardware-test
```

For Ninja, pass runtime overrides through the environment:

```sh
ESP_TEST_PORT=/dev/ttyUSB1 ESP_TEST_BASE_URL=http://192.168.4.1 ninja -C build hardware-test
```

The firmware prints deterministic UART markers:

```text
version:<a.b.c>+<esp-idf-elf-sha-prefix>-factory-test
version:<a.b.c>+<esp-idf-elf-sha-prefix>-main
ALL_TASKS_STARTED
```

`PROJECT_VER` in the top-level `CMakeLists.txt` sets the three-part firmware
version in both the ESP-IDF image descriptor and `/flash/status`. Increase it
when shipping a newer image; the ELF SHA distinguishes different builds of the
same version after installation.

The firmware identity uses ESP-IDF's configured embedded ELF SHA prefix, so the
test does not need a preliminary hash build. The OTA upload still uses the final
binary SHA-256 in the `X-Firmware-SHA256` header.

### ESP-IDF commands

The equivalent explicit ESP-IDF workflow is:

```sh
source ~/.espressif/tools/activate_idf_v6.0.1.sh
idf.py menuconfig
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

### Native Ninja commands

ESP-IDF uses CMake to generate Ninja targets. For direct Ninja usage, configure
the `build` directory once from an activated terminal:

```sh
source ~/.espressif/tools/activate_idf_v6.0.1.sh
cmake -S . -B build -G Ninja
```

Then use Ninja directly from the project root:

```sh
ninja -C build
ESPPORT=/dev/ttyUSB0 ninja -C build flash
ESPPORT=/dev/ttyUSB0 ninja -C build serial-monitor
```

Alternatively, enter the generated directory first:

```sh
cd build
ninja
ESPPORT=/dev/ttyUSB0 ninja flash
ESPPORT=/dev/ttyUSB0 ninja serial-monitor
```

The normal Ninja build command is just `ninja`; there is no separate
`ninja build` action. The generated `flash` target rebuilds changed sources
before programming the ESP32. `ESPPORT` can be omitted when automatic serial
port detection is sufficient.

Use the project-local `serial-monitor` target for the interactive console.
ESP-IDF v6.0.1 also generates a target named `monitor`, but its CMake wrapper
returns immediately in this local setup instead of keeping the terminal
attached. Exit `serial-monitor` with `Ctrl+]`.

The firmware has two Wi-Fi networks, one per build profile:

| Profile | SSID | Password | Build |
| --- | --- | --- | --- |
| bench (default) | `esp32_wifi` | `esp32stream` | `make build` |
| field | `AgroLine-GNSS` | `agroline123` | `make build PROFILE=field` |

The field profile applies `sdkconfig.field` on top of `sdkconfig.defaults` and
builds in `build-field/` with its own `sdkconfig`, so it never changes the bench
configuration. Every `make` target takes `PROFILE=field`, for example
`make flash PROFILE=field`. The AgroLine tablet app knows both networks and
rejoins them by itself after an OTA restart.

An ignored local `sdkconfig` can override the bench values. The credentials,
station count, HTTP client count, and GNSS selection options can be changed
under `ESP32 stream configuration` and `GNSS library` in `menuconfig`.

After connecting to the AP:

```sh
curl --no-buffer http://192.168.4.1/stream
```

Open two terminals and run the `curl` command in both to test fan-out. Both
clients should receive the same selected NMEA pairs as they become available.
