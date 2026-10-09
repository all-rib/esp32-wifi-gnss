# ESP32 SoftAP byte stream

ESP-IDF SoftAP with GNSS read and mock-input endpoints:

```text
GET  http://192.168.4.1/stream
GET  http://192.168.4.1/view
GET  http://192.168.4.1/log
GET  http://192.168.4.1/info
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

The scanner probes `4800`, `9600`, `19200`, `38400`, `57600`, and `115200`
baud until the `gnss_init` task sees a checksum-valid NMEA sentence. It then
launches the steady-state UART reader and starts the filter timer. The filter
pairs each valid GGA sentence with the following valid RMC sentence and ranks
pairs by the GGA HDOP value. Every `500 ms` by default, it publishes the best
new pair seen in that window. A window without a new valid pair publishes
nothing, so a `1 Hz` device still produces at most `1 Hz` output.

The publication queue has length one and intentionally overwrites stale data.
The HTTP dispatcher fans that newest value out to both stream workers, so one
client cannot consume data that another client still needs.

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

## LED indication

GPIO2 blinks five times during startup and then remains off until an HTTP
stream client connects. Every packet successfully sent to a connected client
toggles the LED state. With two connected clients, a GNSS publication can cause
two quick toggles because each client receives its own copy.

## OTA firmware update

This board was detected as an `ESP32-D0WD-V3` with `4 MB` of flash. The project
uses ESP-IDF's standard two-slot OTA partition table: a factory application,
`ota_0`, and `ota_1`. Each application slot is `1048576` bytes. The current
build occupies `857856` bytes and leaves `190720` bytes of slot headroom.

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
Wi-Fi network and confirm the new image within `60` seconds:

```sh
curl http://192.168.4.1/flash/status
curl -X POST http://192.168.4.1/flash/confirm
```

If confirmation does not arrive, the ESP32 reboots and ESP-IDF's bootloader
rolls back to the previous working image.

### Slot sequence and automatic rollback

The device always keeps the previously confirmed image available while testing
the new image. It does not always roll back specifically to `ota_0`:

| Situation | New image boots from | If not confirmed within 60 seconds |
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
SoftAP:   esp32-stream / esp32stream by default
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
`wlan0`, starts a temporary `wpa_supplicant` for `esp32-stream`, obtains DHCP,
and then verifies `http://192.168.4.1/flash/status`. That requires root or
passwordless `sudo`; if the host is already connected manually, run the Python
runner with `--no-manage-wifi`.

The runner auto-discovers `/dev/ttyUSB*` and `/dev/ttyACM*` devices and probes
them with `esptool`. Override the port, HTTP base URL, Wi-Fi interface, or AP
credentials when needed:

```sh
make test-hardware PORT=/dev/ttyUSB1 TEST_BASE_URL=http://192.168.4.1
make test-hardware TEST_WIFI_IFACE=wlan0 TEST_WIFI_SSID=esp32-stream TEST_WIFI_PASSWORD=esp32stream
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
version:<git-describe>+<esp-idf-elf-sha-prefix>-factory-test
version:<git-describe>+<esp-idf-elf-sha-prefix>-main
ALL_TASKS_STARTED
```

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

The Kconfig default Wi-Fi credentials are:

```text
SSID:     esp32-stream
Password: esp32stream
```

An ignored local `sdkconfig` can override those values. This workspace currently
uses `esp32-stream` / `esp32stream`, which is why CMake may report a
default-value mismatch during configuration. The credentials, station count,
HTTP client count, and GNSS timer window can be changed under
`ESP32 stream configuration` in `menuconfig`.

After connecting to the AP:

```sh
curl --no-buffer http://192.168.4.1/stream
```

Open two terminals and run the `curl` command in both to test fan-out. Both
clients should receive the same selected NMEA pairs as they become available.
