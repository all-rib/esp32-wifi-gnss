# Notes for AI agents

Start with [`README.md`](README.md): it covers the routes, the GNSS pipeline,
the flash layout, OTA and the tests. This file is the short list of rules and
working habits that saved (or would have saved) time in earlier sessions.

## Hard rules

- **Commit locally only.** Do not push, pull, fetch or merge unless Allan asks.
  SSH asks for the key passphrase in a GUI dialog that hangs the command; print
  the command and ask him to run it with the `!` prefix instead.
- **Never send UBX CFG-OTP (class 0x06, id 0x41).** It permanently burns the
  M10's OTP memory. `ubx.c` refuses it; do not add a bypass. Write only the RAM
  configuration layer, never BBR or flash.
- Clients depend on the `/stream`, `/info`, `/gnss/settings` and
  `/flash/status` formats, the catalog keys in `gnss_m10.c`, the 180 s OTA
  confirm window and the project name `esp32_wifi_stream`. Change them only
  together with the clients.
- Raise `PROJECT_VER` in `CMakeLists.txt` for every firmware release.
- An optional feature that is not ready for every build (the router uplink, for
  example) goes behind a Kconfig switch with `default n`, its code inside
  `#ifdef CONFIG_<FEATURE>` blocks.
- Commits and tags are GPG-signed. When pinentry times out, ask Allan to cache
  the passphrase: `! echo ok | gpg --clearsign -u "$(git config user.signingkey)" >/dev/null`.

## Hardware habits

- Identify a serial port by listening, not by its name (names swap on replug):
  `~/.espressif/tools/python/v6.0.1/venv/bin/python tools/serial_log.py /dev/ttyUSB0 --identify`.
- Log the console with `tools/serial_log.py <port> <file>` in the background; it
  does not reset the board. Stop it before `make flash`.
- A USB-UART adapter on the GNSS line must have **only RX and GND** connected.
  If the module stops answering UBX, check this first.
- Flashing the bench board over USB (`make flash PORT=...`) is fine when the
  task needs it; it boots the factory slot and clears the OTA selection.
- The hardware test needs a dedicated Wi-Fi interface:
  `make test-hardware TEST_WIFI_IFACE=wlan1`. It never touches the host's main
  network.
- Test position quality outdoors; indoors the fix is intermittent.

## Talking with Allan

- He mixes Portuguese and English.
- Hardware words he uses: "ESP32" (the board), "GNSS module" (the M10), "adapter"
  (the USB-UART converter). Give wiring as explicit pin-to-pin lines.
- He wants things to work without manual steps for the final user; treat any
  "the operator has to do X by hand" as a defect to design out.
