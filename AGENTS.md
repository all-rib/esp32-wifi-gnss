# Notes for AI agents

Read [`docs/developer-guide.md`](docs/developer-guide.md) first: it maps the
repos, the hardware, the firmware, the tablet app and the OTA flow. This file is
the short list of rules and working habits that saved (or would have saved)
time in earlier sessions.

## Model choice and section control

Follow [`docs/ai/model-policy.md`](docs/ai/model-policy.md) when choosing a
model or reasoning effort. For section-control work, then read
[`docs/section-control/status.md`](docs/section-control/status.md); it points
to the plan and records the next bounded task. Keep these records concise.

## Where to work

- Antenna firmware changes go in **this repo** (libre, `~/git/personal/esp32_wifi`),
  branch `m10-settings-ota` or a branch on top of it. Not in
  `~/git/public/Smainex/AgroLine-Antenna-*`: that is the official repo, and its
  `AgroLine-Antenna-gnss` worktree is an old, superseded copy of the M10 work.
- Tablet app changes go in `~/git/public/Smainex/AgroLine/unity-gps`. GNSS
  settings sync is on `beidou-toggle`; antenna firmware updates and the APK
  resume/rollback are on `antenna-ota`, which is **never merged** into AgroLine.
  That repo has its own `CLAUDE.md`; follow it too.

## Hard rules

- **Commit locally only.** Do not push, pull, fetch or merge unless Allan asks.
  SSH asks for the key passphrase in a GUI dialog that hangs the command; print
  the command and ask him to run it with the `!` prefix instead.
- **Never send UBX CFG-OTP (class 0x06, id 0x41).** It permanently burns the
  M10's OTP memory. `ubx.c` refuses it; do not add a bypass. Write only the RAM
  configuration layer, never BBR or flash.
- Keep these in sync across firmware and app (see the guide, §9): catalog keys
  (`gnss_m10.c` ↔ `m10.json`), the `/gnss/settings` and `/flash/status` formats,
  Wi-Fi SSIDs/passwords (`sdkconfig*` ↔ `AntennaWifiLease.KnownNetworks`), the
  OTA confirm window (180 s in both), the project name `esp32_wifi_stream`.
- Raise `PROJECT_VER` in `CMakeLists.txt` for every firmware release.
- `sdkconfig.field` holds the field Wi-Fi password. Never put it on a public
  remote.
- Never sign an APK with the debug key. The AgroLine build signs with Allan's
  production key; verify with `apksigner verify --print-certs` (SHA-256
  `542f561b4d8e430107a356a3321ce706375857335f943ddd4b06119ec97b4ce1`).
- Do not commit `unity-gps/Assets/Resources/Generated/*` from feature branches.

## Hardware habits

- Identify a serial port by listening, not by its name (names swap on replug):
  `~/.espressif/tools/python/v6.0.1/venv/bin/python tools/serial_log.py /dev/ttyUSB0 --identify`.
- Log the console with `tools/serial_log.py <port> <file>` in the background; it
  does not reset the board. Stop it before `make flash`.
- A USB-UART adapter on the GNSS line must have **only RX and GND** connected.
  If the module stops answering UBX, check this first.
- Flashing the bench board over USB (`make flash PORT=...`) is fine when the
  task needs it; it boots the factory slot and clears the OTA selection.
- Test position quality outdoors; indoors the fix is intermittent.

## Tablet habits

- Wireless adb at `192.168.1.81:<port>`; the port changes whenever Allan turns
  wireless debugging on again. Ask for it.
- While the tablet is on the antenna's Wi-Fi (`esp32_wifi` on the bench), adb is
  `offline`. Watch the ESP32 serial log meanwhile, then read
  `adb logcat -s Unity` (all `[AntennaFirmwareUpdater]` lines) when the tablet is
  back on the office Wi-Fi (`Smainex`).
- Install with `adb install -r` (keeps data). Never uninstall without asking.

## Unity habits

- EditMode tests: `unity-gps/tools/run_unity_tests.sh editmode` (~5 min). Six
  failures existed before this work and are not ours:
  `HomeScreenAutomationTests.CloseButtonStyle_MakesButtonRedWithWhiteX`,
  `HomeScreenAutomationTests.UpdateButton_IsBuiltIntoTheTopLeftCornerOnlyOnce`,
  `ScriptInventoryAutomationTests.CSharpScripts_AreListedInTestingMatrix` (but add
  every new script to `docs/testing-script-matrix.md`),
  `SettingsAutomationTests.PaintbrushConfig_OffsetSettingsAreDeveloperModeOnly`,
  `SettingsAutomationTests.PaintbrushConfig_ToolOffsetInputAlwaysStoresBehindTractor`,
  `UpdatePackageCacheAutomationTests.TryReuseStagedUpdatePackage_WithANewerPackageOffered_DropsTheStaleApk`.
- `BuildScript.BuildProject` always writes `build/AgroLine.apk`, which is also
  where the current release APK sits. Move the release aside first
  (`mv -n build/AgroLine.apk build/AgroLine-v3.10.0.apk`), rename the new APK
  after the build, and move the release back.
- Unity compiles scripts at the start of a batch run. Editing a script while a
  build runs means the build does not have the edit; stop it and start again.
  Unity ignores SIGTERM in batch mode: `kill -9` it and its `bee_backend`
  children.
- `.meta` files are git-ignored in that repo.

## Testing an antenna update on the bench

1. Bump `PROJECT_VER`, `make build`, copy `build/esp32_wifi_stream.bin` to
   `AgroLine/unity-gps/Assets/Resources/AntennaFirmware/esp32_wifi_stream.bytes`.
2. Run the EditMode tests, build the APK, install it.
3. Start `tools/serial_log.py` on the ESP32 and watch for
   `receiving … firmware image`, `pending confirmation`, `running firmware confirmed`
   or `confirmation timed out`.
4. Ask Allan to join `esp32_wifi` and press the update button. Do not ask him to
   reconnect the Wi-Fi by hand: the app must do it.

## Talking with Allan

- He mixes Portuguese and English; the app's texts are Portuguese first.
- Hardware words he uses: "ESP32" (the board), "GNSS module" (the M10), "adapter"
  (the USB-UART converter). Give wiring as explicit pin-to-pin lines.
- He wants things to work without manual steps for the final client; treat any
  "the operator has to do X by hand" as a defect to design out.
