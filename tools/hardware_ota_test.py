#!/usr/bin/env python3
"""Quiet ESP32 hardware integration test.

The full test flashes a factory image over UART, moves the host onto the ESP32
AP, performs OTA, confirms the new image, verifies mocked GNSS routing, and
then makes a best-effort check for live GNSS data.

With --skip-ota the runner still brings up Wi-Fi but skips the OTA upload and
confirmation. Instead it confirms the device emits NMEA over Wi-Fi by reading
GET /log for the firmware's "UART2 locked at <N> baud" line (printed for any
checksum-valid sentence, so a no-fix device still passes); GET /stream data is
reported as a bonus that requires a real positional fix. Add --skip-wifi on top
to stop after the local UART checks.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import platform
from pathlib import Path
import queue
import re
import shlex
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
from dataclasses import dataclass
from typing import Callable, Iterable
from urllib import error, request
from urllib.parse import urlparse


PROJECT_BIN = "esp32_wifi_stream.bin"
NORMAL_BOOT_MARKER = "ALL_TASKS_STARTED"
DEFAULT_BASE_URL = "http://192.168.4.1"
DEFAULT_SERIAL_BAUD = 115200
WPA_CONFIG_NAME = "wifi-test-wpa.conf"
VERSION_HASH_RE = r"[0-9a-f]{8,64}"
GNSS_DEVICE_RE = re.compile(r"UART2 locked at (\d+) baud")
GNSS_LOOPBACK_YES_RE = re.compile(r"UART2 loopback: yes baud=(\d+)")
GNSS_LOOPBACK_NO_STR = "UART2 loopback: no"
UART1_DEVICE_RE = re.compile(r"UART1 locked at (\d+) baud")
UART1_LOOPBACK_YES_RE = re.compile(r"UART1 loopback: yes baud=(\d+)")
UART1_LOOPBACK_NO_STR = "UART1 loopback: no"
CHIP_MAC_RE = re.compile(r"chip MAC: ([0-9a-f]{2}(?::[0-9a-f]{2}){5})", re.IGNORECASE)
CHIP_INFO_RE = re.compile(r"chip: (\S+) rev=v(\d+\.\d+) cores=(\d+) features=(\S*)")
CHIP_FLASH_RE = re.compile(r"flash: (\d+MB (?:embedded|external))")
CHIP_HEAP_RE = re.compile(r"min free heap: (\d+) bytes")
TASKS_RE = re.compile(r"tasks: ([a-z0-9_,]+)")


class TestFailure(RuntimeError):
    def __init__(self, step: str, reason: str, log_path: Path | None = None) -> None:
        super().__init__(reason)
        self.step = step
        self.log_path = log_path


class StatusReporter:
    def __init__(self) -> None:
        progress = os.environ.get("ESP_TEST_PROGRESS", "auto").lower()
        if progress in ("0", "false", "no", "off"):
            self.progress_enabled = False
        elif progress in ("1", "true", "yes", "on", "always"):
            self.progress_enabled = True
        else:
            self.progress_enabled = sys.stdout.isatty()

        self._lock = threading.Lock()
        self._status_line_len = 0

    def working(self, step: str, detail: str | None = None) -> "BusyIndicator":
        return BusyIndicator(self, step, detail)

    def success(self, step: str, detail: str | None = None) -> None:
        self._line(step, "success", detail)

    def warning(self, step: str, detail: str) -> None:
        self._line(step, "warning", detail)

    def skipped(self, step: str, reason: str) -> None:
        self._line(step, "skipped", reason)

    def failure(self, step: str, detail: str, log_path: Path | None = None) -> None:
        self._line(step, "failed", detail)
        if log_path is not None:
            print(f"  log: {log_path}", flush=True)

    def _line(self, step: str, status: str, detail: str | None = None) -> None:
        with self._lock:
            self._clear_status_line_locked()

            if not detail:
                print(f"{step}: {status}", flush=True)
            elif detail.startswith("and "):
                print(f"{step}: {status} {detail}", flush=True)
            else:
                print(f"{step}: {status} ({detail})", flush=True)

    def _show_working(self, line: str) -> None:
        if not self.progress_enabled:
            return

        terminal_width = shutil.get_terminal_size((100, 20)).columns
        if terminal_width > 1 and len(line) >= terminal_width:
            line = line[: terminal_width - 2]

        with self._lock:
            padding = " " * max(0, self._status_line_len - len(line))
            sys.stdout.write(f"\r{line}{padding}")
            sys.stdout.flush()
            self._status_line_len = len(line)

    def _clear_status_line(self) -> None:
        with self._lock:
            self._clear_status_line_locked()

    def _clear_status_line_locked(self) -> None:
        if self.progress_enabled and self._status_line_len > 0:
            sys.stdout.write("\r" + (" " * self._status_line_len) + "\r")
            sys.stdout.flush()
            self._status_line_len = 0


class BusyIndicator:
    def __init__(self, reporter: StatusReporter, step: str, detail: str | None) -> None:
        self.reporter = reporter
        self.step = step
        self.detail = detail
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def __enter__(self) -> "BusyIndicator":
        if self.reporter.progress_enabled:
            self._thread = threading.Thread(target=self._run, daemon=True)
            self._thread.start()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        self.reporter._clear_status_line()

    def _run(self) -> None:
        frames = ("Working.", "Working..", "Working...")
        start = time.monotonic()
        index = 0

        while not self._stop.is_set():
            elapsed = int(time.monotonic() - start)
            detail = f" ({self.detail})" if self.detail else ""
            self.reporter._show_working(f"{self.step}: {frames[index]}{detail} {elapsed}s")
            index = (index + 1) % len(frames)
            self._stop.wait(0.5)

        self.reporter._clear_status_line()

@dataclass(frozen=True)
class FirmwareVariant:
    flavor: str
    build_dir: Path
    bin_path: Path
    sha256: str
    version_core: str

    def version_regex(self, prefix: str) -> re.Pattern[str]:
        return re.compile(
            rf"{re.escape(prefix)}{re.escape(self.version_core)}\+"
            rf"{VERSION_HASH_RE}-{re.escape(self.flavor)}"
        )


@dataclass
class BatchRunResult:
    run_num: int
    mac: str
    passed: bool
    version: str | None
    failure_step: str | None
    failure_detail: str | None
    uart0_ok: bool          # True when boot log was readable
    uart1_local: str        # "device", "loopback", "none", "skipped"
    gnss_local: str         # "device", "loopback", "none", "skipped"  (UART2)
    log_dir: Path
    chip: str = "unknown"       # e.g. "esp32 rev v3.1, 2 core(s), WiFi/BT/BLE"
    flash: str = "unknown"      # e.g. "4MB embedded"
    min_heap: str = "unknown"   # e.g. "273560 bytes"
    tasks: str = "unknown"      # e.g. "led,ota,gnss,http_stream,log_stream"
    port: str = ""              # serial port the run used
    started_at: float = 0.0     # epoch seconds; 0 when unknown
    duration: float = 0.0       # wall-clock seconds for the whole run


def project_root() -> Path:
    return Path(__file__).resolve().parents[1]


def command_text(command: Iterable[object]) -> str:
    return shlex.join(str(part) for part in command)


def append_log(log_path: Path, text: str) -> None:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with log_path.open("a", encoding="utf-8") as log_file:
        log_file.write(text)


def run_logged(
    command: list[str],
    *,
    cwd: Path,
    log_path: Path,
    step: str,
    env: dict[str, str] | None = None,
    timeout: float | None = None,
    check: bool = True,
) -> subprocess.CompletedProcess[str]:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with log_path.open("a", encoding="utf-8") as log_file:
        log_file.write(f"\n$ {command_text(command)}\n")
        log_file.flush()
        try:
            result = subprocess.run(
                command,
                cwd=cwd,
                env=env,
                timeout=timeout,
                text=True,
                stdout=log_file,
                stderr=subprocess.STDOUT,
                check=False,
            )
        except subprocess.TimeoutExpired as exc:
            log_file.write(f"\ncommand timed out after {timeout:.1f}s\n")
            raise TestFailure(
                step,
                f"command timed out after {timeout:.0f}s: {command_text(command)}",
                log_path,
            ) from exc

        if check and result.returncode != 0:
            raise TestFailure(
                step,
                f"command failed with exit code {result.returncode}: {command_text(command)}",
                log_path,
            )
        return result


def capture(command: list[str], *, cwd: Path, timeout: float | None = None) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        command,
        cwd=cwd,
        timeout=timeout,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )


def file_sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def image_version_core(path: Path) -> str:
    with path.open("rb") as image:
        header = image.read(80)
    if len(header) < 80 or header[32:36] != bytes.fromhex("3254cdab"):
        raise TestFailure("Build", f"image has no ESP-IDF app descriptor: {path}")
    version = header[48:80].split(b"\0", 1)[0].decode("ascii")
    if not re.fullmatch(r"[0-9]+\.[0-9]+\.[0-9]+", version):
        raise TestFailure("Build", f"image has no a.b.c firmware version: {path}")
    return version


def configured_wifi(root: Path) -> tuple[str, str]:
    """SSID and password the firmware under test is built with.

    The builds read the project sdkconfig, or only sdkconfig.defaults before
    the first configure; each repository sets its own network there, so this
    script names no network itself.
    """
    values: dict[str, str] = {}
    for name in ("sdkconfig.defaults", "sdkconfig"):
        try:
            text = (root / name).read_text()
        except OSError:
            continue
        for key, value in re.findall(r'^CONFIG_STREAM_WIFI_(SSID|PASSWORD)="(.*)"$', text, re.MULTILINE):
            values[key] = value.replace('\\"', '"').replace("\\\\", "\\")
    return values.get("SSID", ""), values.get("PASSWORD", "")


def configure_variant(root: Path, build_dir: Path, flavor: str, log_dir: Path) -> None:
    build_dir.parent.mkdir(parents=True, exist_ok=True)
    run_logged(
        [
            "cmake",
            "-S",
            str(root),
            "-B",
            str(build_dir),
            "-G",
            "Ninja",
            f"-DSTREAM_APP_VERSION_FLAVOR={flavor}",
        ],
        cwd=root,
        log_path=log_dir / f"build-{flavor}.log",
        step="Build",
    )


def ninja_build(root: Path, build_dir: Path, flavor: str, log_dir: Path) -> None:
    run_logged(
        ["ninja", "-C", str(build_dir)],
        cwd=root,
        log_path=log_dir / f"build-{flavor}.log",
        step="Build",
    )


def build_variant(root: Path, build_root: Path, flavor: str, log_dir: Path) -> FirmwareVariant:
    build_dir = build_root / flavor
    if not (build_dir / "build.ninja").exists():
        configure_variant(root, build_dir, flavor, log_dir)
    ninja_build(root, build_dir, flavor, log_dir)

    bin_path = build_dir / PROJECT_BIN
    if not bin_path.exists():
        raise TestFailure("Build", f"expected firmware binary was not produced: {bin_path}")

    return FirmwareVariant(
        flavor=flavor,
        build_dir=build_dir,
        bin_path=bin_path,
        sha256=file_sha256(bin_path),
        version_core=image_version_core(bin_path),
    )


def natural_key(path: str) -> list[object]:
    return [int(part) if part.isdigit() else part for part in re.split(r"(\d+)", path)]


def serial_candidates() -> list[str]:
    candidates: list[str] = []
    for prefix in ("/dev/ttyUSB", "/dev/ttyACM"):
        for index in range(100):
            path = f"{prefix}{index}"
            if os.path.exists(path):
                candidates.append(path)
    return sorted(candidates, key=natural_key)


def esptool_probe(port: str, baud: int, timeout: float, log_dir: Path) -> bool:
    command = [
        sys.executable,
        "-m",
        "esptool",
        "--chip",
        "esp32",
        "--port",
        port,
        "--baud",
        str(baud),
        "chip_id",
    ]
    result = run_logged(
        command,
        cwd=project_root(),
        log_path=log_dir / "serial-probe.log",
        step="Serial-available",
        timeout=timeout,
        check=False,
    )
    return result.returncode == 0


def discover_port(explicit_port: str | None, baud: int, probe_timeout: float, log_dir: Path) -> str:
    if explicit_port:
        if not os.path.exists(explicit_port):
            raise TestFailure("Serial-available", f"requested serial port does not exist: {explicit_port}")
        return explicit_port

    candidates = serial_candidates()
    log_path = log_dir / "serial-probe.log"
    append_log(log_path, f"serial candidates: {', '.join(candidates) or '<none>'}\n")
    if not candidates:
        raise TestFailure(
            "Serial-available",
            "no serial device found under /dev/ttyUSB0-99 or /dev/ttyACM0-99",
            log_path,
        )

    for candidate in candidates:
        if esptool_probe(candidate, baud, probe_timeout, log_dir):
            return candidate

    if len(candidates) == 1:
        return candidates[0]

    raise TestFailure(
        "Serial-available",
        "multiple serial devices exist and none probed as ESP32; rerun with PORT=/dev/ttyUSBn",
        log_path,
    )


def import_serial_module():
    try:
        import serial  # type: ignore
    except ImportError as exc:
        raise TestFailure(
            "Serial-available",
            "pyserial is required for UART log checks; run through the Makefile target",
        ) from exc
    return serial


class SerialCapture:
    def __init__(self, port: str, baud: int, log_path: Path) -> None:
        self.port = port
        self.baud = baud
        self.log_path = log_path
        self.serial = None

    def open(self) -> "SerialCapture":
        serial = import_serial_module()
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        try:
            self.serial = serial.Serial(port=None, baudrate=self.baud, timeout=0.2)
            self.serial.dtr = False
            self.serial.rts = False
            self.serial.port = self.port
            self.serial.open()
            self.serial.dtr = False
            self.serial.rts = False
        except Exception as exc:
            raise TestFailure("Serial-available", f"could not open {self.port}: {exc}", self.log_path) from exc
        return self

    def close(self) -> None:
        if self.serial is not None:
            self.serial.close()
            self.serial = None

    def __enter__(self) -> "SerialCapture":
        return self.open()

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def discard_input(self) -> None:
        assert self.serial is not None
        self.serial.reset_input_buffer()

    def reset_to_app(self) -> None:
        assert self.serial is not None
        self.serial.reset_input_buffer()
        self.serial.dtr = False
        self.serial.rts = True
        time.sleep(0.12)
        self.serial.rts = False
        time.sleep(0.25)

    def wait_for_boot(self, firmware: FirmwareVariant, timeout: float, step: str) -> tuple[str, str]:
        assert self.serial is not None
        deadline = time.monotonic() + timeout
        transcript = ""
        seen_marker = False
        version: str | None = None
        version_re = firmware.version_regex("version:")

        with self.log_path.open("ab") as log_file:
            while time.monotonic() < deadline:
                chunk = self.serial.read(4096)
                if not chunk:
                    continue

                log_file.write(chunk)
                log_file.flush()

                text = chunk.decode("utf-8", errors="replace")
                transcript = (transcript + text)[-200_000:]

                match = version_re.search(transcript)
                if match:
                    version = match.group(0).removeprefix("version:")

                if NORMAL_BOOT_MARKER in transcript:
                    seen_marker = True

                if version and seen_marker:
                    return version, transcript

        missing: list[str] = []
        if version is None:
            missing.append(f"version:<git>+<elf-sha>-{firmware.flavor}")
        if not seen_marker:
            missing.append(NORMAL_BOOT_MARKER)
        raise TestFailure(step, f"UART boot markers not found before timeout: {', '.join(missing)}", self.log_path)

    def wait_for_uart_locals(
        self,
        initial_transcript: str,
        timeout: float,
    ) -> tuple[tuple[str, int], tuple[str, int]]:
        """Read UART0 for both UART1 and UART2 probe results concurrently.

        Both probes run in parallel on the ESP32 so a single read loop captures
        both. Returns ((uart2_kind, uart2_baud), (uart1_kind, uart1_baud))
        where kind is "device", "loopback", or "none".
        """
        assert self.serial is not None

        def _check_uart2(text: str) -> tuple[str, int] | None:
            m = GNSS_DEVICE_RE.search(text)
            if m:
                return "device", int(m.group(1))
            m = GNSS_LOOPBACK_YES_RE.search(text)
            if m:
                return "loopback", int(m.group(1))
            if GNSS_LOOPBACK_NO_STR in text:
                return "none", 0
            return None

        def _check_uart1(text: str) -> tuple[str, int] | None:
            m = UART1_DEVICE_RE.search(text)
            if m:
                return "device", int(m.group(1))
            m = UART1_LOOPBACK_YES_RE.search(text)
            if m:
                return "loopback", int(m.group(1))
            if UART1_LOOPBACK_NO_STR in text:
                return "none", 0
            return None

        uart2_result = _check_uart2(initial_transcript)
        uart1_result = _check_uart1(initial_transcript)

        if uart2_result is not None and uart1_result is not None:
            return uart2_result, uart1_result

        deadline = time.monotonic() + timeout
        transcript = initial_transcript
        with self.log_path.open("ab") as log_file:
            while time.monotonic() < deadline:
                chunk = self.serial.read(4096)
                if chunk:
                    log_file.write(chunk)
                    log_file.flush()
                    transcript = (transcript + chunk.decode("utf-8", errors="replace"))[-200_000:]
                if uart2_result is None:
                    uart2_result = _check_uart2(transcript)
                if uart1_result is None:
                    uart1_result = _check_uart1(transcript)
                if uart2_result is not None and uart1_result is not None:
                    return uart2_result, uart1_result

        return uart2_result or ("none", 0), uart1_result or ("none", 0)


def flash_factory(root: Path, firmware: FirmwareVariant, port: str, baud: int | None, log_dir: Path) -> None:
    env = os.environ.copy()
    env["ESPPORT"] = port
    if baud:
        env["ESPBAUD"] = str(baud)
    run_logged(
        ["ninja", "-C", str(firmware.build_dir), "flash"],
        cwd=root,
        env=env,
        log_path=log_dir / "uart-flash.log",
        step="Upload",
    )


def http_request(
    base_url: str,
    path: str,
    *,
    method: str = "GET",
    data: bytes | None = None,
    headers: dict[str, str] | None = None,
    timeout: float = 10.0,
) -> tuple[int, str]:
    url = base_url.rstrip("/") + path
    req = request.Request(url, data=data, headers=headers or {}, method=method)
    try:
        with request.urlopen(req, timeout=timeout) as response:
            return response.status, response.read().decode("utf-8", errors="replace")
    except error.HTTPError as exc:
        return exc.code, exc.read().decode("utf-8", errors="replace")


def status_version_from_body(body: str, firmware: FirmwareVariant) -> str | None:
    match = firmware.version_regex("version=").search(body)
    if not match:
        return None
    return match.group(0).removeprefix("version=")


def wait_for_http_available(base_url: str, timeout: float, log_dir: Path) -> None:
    deadline = time.monotonic() + timeout
    log_path = log_dir / "network-status.log"
    last_error = ""

    while time.monotonic() < deadline:
        try:
            status, body = http_request(base_url, "/flash/status", timeout=5)
            append_log(log_path, f"\nHTTP {status} /flash/status\n{body}\n")
            if status == 200:
                return
            last_error = f"HTTP {status}: {body.strip()}"
        except OSError as exc:
            last_error = str(exc)
            append_log(log_path, f"\n{last_error}\n")
        time.sleep(1.0)

    raise TestFailure("Network available", f"could not reach {base_url.rstrip('/')}/flash/status: {last_error}", log_path)


def wait_for_status(
    base_url: str,
    timeout: float,
    *,
    log_dir: Path,
    step: str,
    expected_firmware: FirmwareVariant | None = None,
    expected_pending: str | None = None,
) -> str:
    deadline = time.monotonic() + timeout
    log_path = log_dir / "flash-status.log"
    last_error = ""

    while time.monotonic() < deadline:
        try:
            status, body = http_request(base_url, "/flash/status", timeout=5)
            append_log(log_path, f"\nHTTP {status} /flash/status\n{body}\n")
            if status != 200:
                last_error = f"HTTP {status}: {body.strip()}"
            elif expected_firmware and status_version_from_body(body, expected_firmware) is None:
                last_error = f"status did not report flavor {expected_firmware.flavor}: {body.strip()}"
            elif expected_pending and f"confirmation_pending={expected_pending}" not in body:
                last_error = f"status did not report confirmation_pending={expected_pending}: {body.strip()}"
            else:
                if expected_firmware:
                    version = status_version_from_body(body, expected_firmware)
                    if version:
                        return version
                return ""
        except OSError as exc:
            last_error = str(exc)
            append_log(log_path, f"\n{last_error}\n")

        time.sleep(1.0)

    raise TestFailure(step, f"could not verify /flash/status before timeout: {last_error}", log_path)


def upload_ota(base_url: str, firmware: FirmwareVariant, timeout: float, log_dir: Path) -> None:
    log_path = log_dir / "ota-upload.log"
    payload = firmware.bin_path.read_bytes()
    attempts = 3

    def wait_for_recovery(cause: str) -> None:
        # A SoftAP beacon loss drops the link for a few seconds while
        # wpa_supplicant re-associates; wait until the device answers again
        # before resending the whole image.
        try:
            wait_for_http_available(base_url, 30.0, log_dir)
        except TestFailure as wait_exc:
            raise TestFailure("OTA flash", f"device did not recover after {cause}: {wait_exc}", log_path) from wait_exc

    for attempt in range(1, attempts + 1):
        try:
            status, body = http_request(
                base_url,
                "/flash",
                method="POST",
                data=payload,
                headers={
                    "Content-Type": "application/octet-stream",
                    "X-Firmware-SHA256": firmware.sha256,
                },
                timeout=timeout,
            )
        except OSError as exc:
            append_log(log_path, f"POST /flash socket failure (attempt {attempt}/{attempts}): {exc}\n")
            if attempt == attempts:
                raise TestFailure("OTA flash", f"upload request failed after {attempts} attempts: {exc}", log_path) from exc
            wait_for_recovery(f"upload socket failure ({exc})")
            continue

        append_log(log_path, f"HTTP {status} POST /flash (attempt {attempt}/{attempts})\n{body}\n")
        if status == 200:
            return
        if status == 409 and attempt < attempts:
            # An upload broken mid-transfer can occupy the OTA worker until it
            # notices the dead socket; give it a moment and try again.
            wait_for_recovery(f"HTTP {status}")
            continue
        raise TestFailure("OTA flash", f"OTA upload failed with HTTP {status}: {body.strip()}", log_path)


def confirm_ota(base_url: str, timeout: float, log_dir: Path) -> None:
    log_path = log_dir / "ota-confirm.log"
    try:
        status, body = http_request(base_url, "/flash/confirm", method="POST", data=b"", timeout=timeout)
    except OSError as exc:
        raise TestFailure("Binary confirmation", f"confirmation request failed: {exc}", log_path) from exc

    append_log(log_path, f"HTTP {status} POST /flash/confirm\n{body}\n")
    if status != 200:
        raise TestFailure("Binary confirmation", f"OTA confirmation failed with HTTP {status}: {body.strip()}", log_path)


def root_command(command: list[str]) -> list[str]:
    if os.geteuid() == 0:
        return command
    return ["sudo", "-n", *command]


def require_root_access(root: Path, log_dir: Path) -> None:
    if os.geteuid() == 0:
        return
    if shutil.which("sudo") is None:
        raise TestFailure(
            "Network available",
            "Wi-Fi management requires root; rerun with sudo -E or preconnect and use --no-manage-wifi",
        )
    result = run_logged(
        ["sudo", "-n", "true"],
        cwd=root,
        log_path=log_dir / "network.log",
        step="Network available",
        check=False,
    )
    if result.returncode != 0:
        raise TestFailure(
            "Network available",
            "Wi-Fi management requires passwordless sudo/root; rerun with sudo -E or preconnect and use --no-manage-wifi",
            log_dir / "network.log",
        )


def shell_quote_wpa(value: str) -> str:
    return value.replace("\\", "\\\\").replace('"', '\\"')


def write_wpa_config(path: Path, ssid: str, password: str, ctrl_dir: Path) -> None:
    if len(password) < 8:
        raise TestFailure("Network available", "WPA2 password must be at least 8 characters")

    ctrl_dir.mkdir(parents=True, exist_ok=True)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        f"ctrl_interface={ctrl_dir}\n"
        "update_config=0\n"
        "network={\n"
        f'    ssid="{shell_quote_wpa(ssid)}"\n'
        f'    psk="{shell_quote_wpa(password)}"\n'
        "    key_mgmt=WPA-PSK\n"
        "}\n",
        encoding="utf-8",
    )
    path.chmod(0o600)


def _proc_cmdlines() -> "Iterable[tuple[int, str]]":
    for proc in Path("/proc").iterdir():
        if not proc.name.isdigit():
            continue
        try:
            raw = (proc / "cmdline").read_bytes()
        except OSError:
            continue
        yield int(proc.name), raw.replace(b"\0", b" ").decode("utf-8", "replace").strip()


def _kill_stale_wpa(wpa_pid: Path, log_path: Path, root: Path) -> None:
    """Kill wpa_supplicant processes this harness started previously.

    They are identified by our PID file or by our unique config file name in
    their command line (a crashed run can leave one behind without a PID file).
    Never touches the system supplicant.
    """
    pids: set[int] = set()
    if wpa_pid.exists():
        try:
            pids.add(int(wpa_pid.read_text().strip()))
        except (ValueError, OSError):
            pass
    for pid, cmdline in _proc_cmdlines():
        if "wpa_supplicant" in cmdline and WPA_CONFIG_NAME in cmdline:
            pids.add(pid)
    for pid in sorted(pids):
        run_logged(root_command(["kill", str(pid)]), cwd=root, log_path=log_path, step="Network available", check=False)
    if pids:
        time.sleep(0.3)
    try:
        wpa_pid.unlink(missing_ok=True)
    except OSError:
        pass


def require_safe_interface(iface: str, esp_host: str, root: Path, log_dir: Path) -> None:
    """Refuse to manage an interface the host's own network stack depends on."""
    log_path = log_dir / "network.log"
    sys_net = Path("/sys/class/net")
    if not (sys_net / iface).exists():
        wireless = sorted(entry.parent.name for entry in sys_net.glob("*/wireless"))
        raise TestFailure(
            "Network available",
            f"Wi-Fi interface does not exist: {iface} (wireless interfaces: {', '.join(wireless) or '<none>'})",
        )
    if not (sys_net / iface / "wireless").exists():
        raise TestFailure("Network available", f"{iface} is not a Wi-Fi interface")

    default_routes = capture(["ip", "route", "show", "default"], cwd=root).stdout or ""
    append_log(log_path, f"\n$ ip route show default\n{default_routes}")
    if re.search(rf"\bdev {re.escape(iface)}\b", default_routes):
        raise TestFailure(
            "Network available",
            f"refusing to manage {iface}: it holds the default route (this host's main network); use a dedicated test interface",
        )
    if esp_host in re.findall(r"\bvia (\S+)", default_routes):
        raise TestFailure(
            "Network available",
            f"refusing to route {esp_host} through {iface}: it is this host's default gateway; check --base-url",
        )
    iface_flag = re.compile(rf"-i\s*{re.escape(iface)}(\s|$)")
    for _, cmdline in _proc_cmdlines():
        if "wpa_supplicant" in cmdline and WPA_CONFIG_NAME not in cmdline and iface_flag.search(cmdline):
            raise TestFailure(
                "Network available",
                f"refusing to manage {iface}: another wpa_supplicant is attached to it ({cmdline})",
            )


def derive_client_ip(esp_host: str) -> str:
    octets = esp_host.split(".")
    octets[-1] = "254" if octets[-1] != "254" else "253"
    return ".".join(octets)


def wait_for_carrier(iface: str, timeout: float, log_path: Path) -> None:
    carrier = Path("/sys/class/net") / iface / "carrier"
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            if carrier.read_text().strip() == "1":
                return
        except OSError:
            pass  # reads as EINVAL while the interface is down
        time.sleep(0.5)
    raise TestFailure(
        "Network available",
        f"{iface} did not associate with the AP within {timeout:.0f}s",
        log_path,
    )


def disconnect_wifi(
    iface: str,
    wpa_pid: Path,
    esp_host: str,
    log_dir: Path,
    root: Path,
) -> None:
    log_path = log_dir / "network-teardown.log"
    _kill_stale_wpa(wpa_pid, log_path, root)
    run_logged(
        root_command(["ip", "route", "del", f"{esp_host}/32", "dev", iface]),
        cwd=root, log_path=log_path, step="Network teardown", check=False,
    )
    run_logged(root_command(["ip", "addr", "flush", "dev", iface]), cwd=root, log_path=log_path, step="Network teardown", check=False)
    run_logged(root_command(["ip", "link", "set", iface, "down"]), cwd=root, log_path=log_path, step="Network teardown", check=False)


def connect_wifi(
    root: Path,
    iface: str,
    ssid: str,
    password: str,
    base_url: str,
    log_dir: Path,
    timeout: float,
) -> "Callable[[], None]":
    log_path = log_dir / "network.log"
    if not iface:
        raise TestFailure(
            "Network available",
            "no Wi-Fi interface specified; set TEST_WIFI_IFACE/--wifi-interface (e.g. wlan1), or preconnect and use --no-manage-wifi",
        )
    for required in ("ip", "wpa_supplicant"):
        if shutil.which(required) is None:
            raise TestFailure("Network available", f"required network command is missing: {required}", log_path)

    host, _, _ = parse_base_url(base_url)
    if not re.fullmatch(r"\d{1,3}(?:\.\d{1,3}){3}", host):
        raise TestFailure("Network available", f"static addressing requires an IPv4 base URL host, got: {host}")

    require_safe_interface(iface, host, root, log_dir)
    require_root_access(root, log_dir)

    wpa_config = log_dir / WPA_CONFIG_NAME
    wpa_pid = log_dir / "wifi-test-wpa.pid"
    # Not under log_dir: the ctrl socket path must stay below the 108-byte
    # sockaddr_un limit, and log_dir can be arbitrarily deep.
    wpa_ctrl = Path(tempfile.gettempdir()) / "esp-test-wpa-ctrl"
    wpa_log = log_dir / "wifi-test-wpa.log"
    write_wpa_config(wpa_config, ssid, password, wpa_ctrl)

    _kill_stale_wpa(wpa_pid, log_path, root)

    run_logged(root_command(["ip", "link", "set", iface, "up"]), cwd=root, log_path=log_path, step="Network available")
    if shutil.which("iw"):
        # A power-saving client sleeps through SoftAP beacons and gets dropped
        # mid-transfer (CTRL-EVENT-BEACON-LOSS); keep the test radio awake.
        run_logged(
            root_command(["iw", "dev", iface, "set", "power_save", "off"]),
            cwd=root, log_path=log_path, step="Network available", check=False,
        )
    run_logged(root_command(["ip", "addr", "flush", "dev", iface]), cwd=root, log_path=log_path, step="Network available", check=False)
    run_logged(
        root_command([
            "wpa_supplicant",
            "-B",
            "-D", "nl80211",
            "-i", iface,
            "-c", str(wpa_config),
            "-P", str(wpa_pid),
            "-f", str(wpa_log),
        ]),
        cwd=root,
        log_path=log_path,
        step="Network available",
    )

    try:
        wait_for_carrier(iface, timeout, wpa_log)

        # Static address on the ESP's /24. No DHCP client runs at any point, so
        # the host's own dhcpcd/resolv.conf/default route are never involved.
        # .254 sits outside the SoftAP DHCP pool, which assigns from .2 upward.
        client_ip = derive_client_ip(host)
        run_logged(
            root_command(["ip", "addr", "replace", f"{client_ip}/24", "dev", iface]),
            cwd=root, log_path=log_path, step="Network available",
        )
        # Host route ensures traffic to the ESP goes via this interface even when
        # the home network shares the same /24 (e.g. home router also at 192.168.x.1).
        run_logged(
            root_command(["ip", "route", "replace", f"{host}/32", "dev", iface]),
            cwd=root, log_path=log_path, step="Network available",
        )
    except TestFailure:
        disconnect_wifi(iface, wpa_pid, host, log_dir, root)
        raise

    return lambda: disconnect_wifi(iface, wpa_pid, host, log_dir, root)


def ensure_network(args: argparse.Namespace, root: Path, log_dir: Path) -> "Callable[[], None] | None":
    teardown = None
    if not args.no_manage_wifi:
        teardown = connect_wifi(
            root,
            args.wifi_interface,
            args.wifi_ssid,
            args.wifi_password,
            args.base_url,
            log_dir,
            args.network_timeout,
        )
    wait_for_http_available(args.base_url, args.http_timeout, log_dir)
    return teardown


def parse_base_url(base_url: str) -> tuple[str, int, str]:
    parsed = urlparse(base_url)
    if parsed.scheme != "http" or not parsed.hostname:
        raise TestFailure("Network available", f"unsupported base URL: {base_url}")
    base_path = parsed.path.rstrip("/")
    return parsed.hostname, parsed.port or 80, base_path


def http_path(base_path: str, path: str) -> str:
    joined = f"{base_path}{path}" if base_path else path
    return joined or "/"


def stream_until(
    base_url: str,
    path: str,
    predicate: Callable[[str], bool],
    timeout: float,
    log_path: Path,
    step: str,
) -> str:
    host, port, base_path = parse_base_url(base_url)
    deadline = time.monotonic() + timeout
    buffer = b""

    log_path.parent.mkdir(parents=True, exist_ok=True)
    try:
        with socket.create_connection((host, port), timeout=5) as sock, log_path.open("ab") as log_file:
            sock.settimeout(1.0)
            request_line = (
                f"GET {http_path(base_path, path)} HTTP/1.1\r\n"
                f"Host: {host}\r\n"
                "Connection: close\r\n"
                "\r\n"
            )
            sock.sendall(request_line.encode("ascii"))
            while time.monotonic() < deadline:
                try:
                    data = sock.recv(4096)
                except socket.timeout:
                    continue

                if not data:
                    break

                log_file.write(data)
                log_file.flush()
                buffer = (buffer + data)[-200_000:]
                text = buffer.decode("utf-8", errors="replace")
                if predicate(text):
                    return text
    except OSError as exc:
        raise TestFailure(step, f"stream request failed: {exc}", log_path) from exc

    raise TestFailure(step, "expected stream data was not observed before timeout", log_path)


def run_stream_thread(
    base_url: str,
    predicate: Callable[[str], bool],
    timeout: float,
    log_path: Path,
    step: str,
) -> tuple[threading.Thread, queue.Queue[object]]:
    result_queue: queue.Queue[object] = queue.Queue(maxsize=1)

    def target() -> None:
        try:
            result_queue.put(stream_until(base_url, "/stream", predicate, timeout, log_path, step))
        except TestFailure as exc:
            result_queue.put(exc)

    thread = threading.Thread(target=target, daemon=True)
    thread.start()
    return thread, result_queue


def nmea_sentence(payload: str) -> bytes:
    checksum = 0
    for byte in payload.encode("ascii"):
        checksum ^= byte
    return f"${payload}*{checksum:02X}\r\n".encode("ascii")


def make_mock_route() -> tuple[list[bytes], set[str]]:
    now = time.gmtime()
    base_seconds = (now.tm_hour * 3600 + now.tm_min * 60 + now.tm_sec) % 86400
    date = time.strftime("%d%m%y", now)
    points = [
        ("3723.2475", "12158.3416", "1.4"),
        ("3723.2480", "12158.3420", "1.0"),
        ("3723.2485", "12158.3425", "0.6"),
    ]
    chunks: list[bytes] = []
    expected: set[str] = set()

    for index, (lat, lon, hdop) in enumerate(points):
        seconds = (base_seconds + index) % 86400
        timestamp = f"{seconds // 3600:02d}{(seconds // 60) % 60:02d}{seconds % 60:02d}"
        gga = nmea_sentence(
            f"GPGGA,{timestamp},{lat},N,{lon},W,1,08,{hdop},545.4,M,46.9,M,,"
        )
        rmc = nmea_sentence(
            f"GPRMC,{timestamp},A,{lat},N,{lon},W,000.5,084.4,{date},003.1,W"
        )
        chunks.append(gga + rmc)
        expected.add(gga.decode("ascii").strip())
        expected.add(rmc.decode("ascii").strip())

    return chunks, expected


def post_paced_body(
    base_url: str,
    path: str,
    chunks: list[bytes],
    interval: float,
    timeout: float,
    log_path: Path,
) -> str:
    host, port, base_path = parse_base_url(base_url)
    body_len = sum(len(chunk) for chunk in chunks)
    deadline = time.monotonic() + timeout
    response = b""

    log_path.parent.mkdir(parents=True, exist_ok=True)
    try:
        with socket.create_connection((host, port), timeout=5) as sock, log_path.open("ab") as log_file:
            sock.settimeout(1.0)
            headers = (
                f"POST {http_path(base_path, path)} HTTP/1.1\r\n"
                f"Host: {host}\r\n"
                "Content-Type: application/octet-stream\r\n"
                f"Content-Length: {body_len}\r\n"
                "Connection: close\r\n"
                "\r\n"
            )
            sock.sendall(headers.encode("ascii"))
            for index, chunk in enumerate(chunks):
                sock.sendall(chunk)
                if interval > 0 and index < len(chunks) - 1:
                    time.sleep(interval)

            while time.monotonic() < deadline:
                try:
                    data = sock.recv(4096)
                except socket.timeout:
                    continue
                if not data:
                    break
                response += data
                log_file.write(data)
                log_file.flush()
                text = response.decode("utf-8", errors="replace")
                if "GNSS mock stream accepted" in text:
                    return text
    except OSError as exc:
        raise TestFailure("GNSS mocking", f"mock upload failed: {exc}", log_path) from exc

    raise TestFailure("GNSS mocking", "mock upload did not receive the expected HTTP response", log_path)


def run_gnss_mock(base_url: str, log_dir: Path, stream_timeout: float, upload_timeout: float) -> set[str]:
    chunks, expected = make_mock_route()

    def has_mock_sentence(text: str) -> bool:
        return any(sentence in text for sentence in expected)

    stream_thread, stream_result = run_stream_thread(
        base_url,
        has_mock_sentence,
        stream_timeout,
        log_dir / "gnss-mock-stream.log",
        "GNSS mocking",
    )
    time.sleep(0.75)
    post_paced_body(base_url, "/write", chunks, interval=0.35, timeout=upload_timeout, log_path=log_dir / "gnss-mock-upload.log")

    stream_thread.join(stream_timeout + 2.0)
    try:
        result = stream_result.get_nowait()
    except queue.Empty as exc:
        raise TestFailure("GNSS mocking", "mock stream reader did not finish before timeout", log_dir / "gnss-mock-stream.log") from exc

    if isinstance(result, TestFailure):
        raise result
    return expected


def run_real_gnss(base_url: str, log_dir: Path, ignored_mock_sentences: set[str], timeout: float) -> None:
    nmea_re = re.compile(r"\$(?:GP|GN|GL|GA|GB)[A-Z]{3},[^\r\n]*\*[0-9A-Fa-f]{2}")

    def has_non_mock_nmea(text: str) -> bool:
        for match in nmea_re.finditer(text):
            if match.group(0) not in ignored_mock_sentences:
                return True
        return False

    stream_until(
        base_url,
        "/stream",
        has_non_mock_nmea,
        timeout,
        log_dir / "gnss-real-stream.log",
        "real GNSS",
    )


def stream_has_nmea(base_url: str, log_dir: Path, timeout: float) -> bool:
    """Return True if /stream produces any NMEA sentence within the timeout.

    /stream only carries GGA+RMC pairs whose GGA HDOP field parses as a number,
    so this becomes true only once the device has a real positional fix. A
    no-fix device emits GGA with an empty HDOP field, which the firmware filter
    drops, so absence here does not mean the device is dead.
    """
    nmea_re = re.compile(r"\$(?:GP|GN|GL|GA|GB)[A-Z]{3},[^\r\n]*\*[0-9A-Fa-f]{2}")
    try:
        stream_until(
            base_url, "/stream", lambda t: nmea_re.search(t) is not None,
            timeout, log_dir / "wifi-nmea-stream.log", "GNSS WiFi",
        )
        return True
    except TestFailure:
        return False


def run_wifi_nmea_check(
    base_url: str,
    log_dir: Path,
    log_timeout: float,
    stream_timeout: float,
    reporter: StatusReporter,
) -> bool:
    """Confirm the device emits NMEA over WiFi, with no OTA involved.

    Primary signal: GET /log replays the "UART2 locked at <N> baud" line the
    firmware prints for any checksum-valid NMEA sentence, so a device with no
    fix still passes. Bonus signal: GET /stream carries data only once there is
    a real positional fix. Returns True when either proves the device is alive;
    /stream data alone still passes because live NMEA cannot exist without it.
    """
    def has_lock(text: str) -> bool:
        return GNSS_DEVICE_RE.search(text) is not None

    lock_baud: str | None = None
    try:
        text = stream_until(
            base_url, "/log", has_lock, log_timeout,
            log_dir / "wifi-nmea-log.log", "GNSS WiFi",
        )
        match = GNSS_DEVICE_RE.search(text)
        lock_baud = match.group(1) if match else "?"
    except TestFailure:
        lock_baud = None

    has_fix = stream_has_nmea(base_url, log_dir, stream_timeout)

    if lock_baud is not None:
        detail = (f"NMEA at {lock_baud} baud + /stream fix data" if has_fix
                  else f"NMEA at {lock_baud} baud (no fix yet; /stream idle)")
        reporter.success("GNSS WiFi", detail)
        return True

    if has_fix:
        reporter.warning("GNSS WiFi", "/stream has fix data but no /log lock line (log ring may have scrolled off)")
        return True

    reporter.failure("GNSS WiFi", "no /log lock line and no /stream data — device not emitting NMEA")
    return False


def run_loopback_check(base_url: str, log_dir: Path, timeout: float) -> bool:
    """Call GET /gnss/loopback; return True when the firmware confirms echo."""
    log_path = log_dir / "gnss-loopback.log"
    try:
        status, body = http_request(base_url, "/gnss/loopback", timeout=timeout)
        append_log(log_path, f"HTTP {status} /gnss/loopback\n{body}\n")
        return status == 200 and "loopback=yes" in body
    except OSError as exc:
        append_log(log_path, f"loopback check error: {exc}\n")
        return False


def run_gnss_with_loopback_fallback(
    base_url: str,
    label: str,
    mock_sentences: set[str],
    gnss_timeout: float,
    loopback_timeout: float,
    log_dir: Path,
    reporter: StatusReporter,
) -> bool:
    """Check for real GNSS; fall back to loopback. Return False only if both fail."""
    try:
        run_real_gnss(base_url, log_dir, mock_sentences, gnss_timeout)
        reporter.success(label)
        return True
    except TestFailure:
        pass

    if run_loopback_check(base_url, log_dir, loopback_timeout):
        reporter.warning(label, "loopback only — no real device present")
        return True

    reporter.failure(label, "no GNSS data and loopback check failed")
    return False


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Build and run ESP32 UART/OTA/GNSS hardware tests")
    parser.add_argument("--build-root", type=Path, default=project_root() / "build" / "hardware-tests")
    parser.add_argument("--factory-flavor", default="factory-test")
    parser.add_argument("--ota-flavor", default="main")
    parser.add_argument("--build-only", action="store_true")
    parser.add_argument("--skip-ota", action="store_true")
    parser.add_argument("--skip-wifi", action="store_true")
    parser.add_argument("--skip-gnss", action="store_true")
    parser.add_argument("--no-manage-wifi", action="store_true")
    parser.add_argument("--port", default=os.environ.get("ESP_TEST_PORT") or os.environ.get("PORT"))
    parser.add_argument("--baud", type=int, default=int(os.environ.get("ESP_TEST_BAUD", DEFAULT_SERIAL_BAUD)))
    parser.add_argument("--base-url", default=os.environ.get("ESP_TEST_BASE_URL", DEFAULT_BASE_URL))
    parser.add_argument(
        "--wifi-interface",
        default=os.environ.get("ESP_TEST_WIFI_IFACE") or None,
        help="dedicated Wi-Fi interface for the test AP; required unless --skip-wifi/--no-manage-wifi (no default on purpose)",
    )
    built_ssid, built_password = configured_wifi(project_root())
    parser.add_argument("--wifi-ssid", default=os.environ.get("ESP_TEST_WIFI_SSID") or built_ssid)
    parser.add_argument("--wifi-password", default=os.environ.get("ESP_TEST_WIFI_PASSWORD") or built_password)
    parser.add_argument("--boot-timeout", type=float, default=float(os.environ.get("ESP_TEST_BOOT_TIMEOUT", 45)))
    parser.add_argument("--http-timeout", type=float, default=float(os.environ.get("ESP_TEST_HTTP_TIMEOUT", 120)))
    parser.add_argument("--upload-timeout", type=float, default=float(os.environ.get("ESP_TEST_UPLOAD_TIMEOUT", 180)))
    parser.add_argument("--probe-timeout", type=float, default=float(os.environ.get("ESP_TEST_PROBE_TIMEOUT", 12)))
    parser.add_argument("--network-timeout", type=float, default=float(os.environ.get("ESP_TEST_NETWORK_TIMEOUT", 45)))
    parser.add_argument("--mock-stream-timeout", type=float, default=float(os.environ.get("ESP_TEST_MOCK_STREAM_TIMEOUT", 20)))
    parser.add_argument("--mock-upload-timeout", type=float, default=float(os.environ.get("ESP_TEST_MOCK_UPLOAD_TIMEOUT", 30)))
    parser.add_argument("--gnss-local-timeout", type=float, default=float(os.environ.get("ESP_TEST_GNSS_LOCAL_TIMEOUT", 12)))
    parser.add_argument("--uart1-local-timeout", type=float, default=float(os.environ.get("ESP_TEST_UART1_LOCAL_TIMEOUT", 12)))
    parser.add_argument("--real-gnss-timeout", type=float, default=float(os.environ.get("ESP_TEST_REAL_GNSS_TIMEOUT", 20)))
    parser.add_argument("--batch", action="store_true", help="Flash and test each connected ESP until Ctrl+C, then print a summary")
    parser.add_argument("--log-dir", type=Path)
    return parser.parse_args()


def run_device_test(
    args: "argparse.Namespace",
    root: Path,
    factory: FirmwareVariant,
    ota: FirmwareVariant,
    port: str,
    log_dir: Path,
    run_num: int,
    reporter: StatusReporter,
) -> BatchRunResult:
    """Flash and test one ESP. Returns a result record regardless of outcome."""
    result = BatchRunResult(
        run_num=run_num, mac="unknown", passed=False,
        version=None, failure_step=None, failure_detail=None,
        uart0_ok=False, uart1_local="none", gnss_local="none", log_dir=log_dir,
    )

    def record_failure(step: str, detail: str) -> None:
        if result.failure_step is None:
            result.failure_step = step
            result.failure_detail = detail

    # ── Flash ────────────────────────────────────────────────────────────────
    with reporter.working("Upload", "UART flash"):
        try:
            flash_factory(root, factory, port, args.baud, log_dir)
            reporter.success("Upload")
        except TestFailure as exc:
            reporter.failure(exc.step, str(exc), exc.log_path)
            record_failure(exc.step, str(exc))
            return result
    # ── Tasks + UART probes ──────────────────────────────────────────────────
    tasks_ok = False
    uart1_local_kind: str = "none"
    uart1_local_baud: int = 0
    gnss_local_kind: str = "none"
    gnss_local_baud: int = 0
    serial_log: SerialCapture | None = None
    try:
        # Opened once and held open until the end of the OTA flow: opening the
        # serial port glitches DTR/RTS and resets the ESP32 (observed as a ROM
        # reset loop on CP2102), which takes the SoftAP down mid-test. The
        # reset_to_app() right after absorbs that reset and leaves the control
        # lines in a known-good state for the rest of the run.
        serial_log = SerialCapture(port, args.baud, log_dir / "serial-capture.log").open()
        serial_log.reset_to_app()
        with reporter.working("First-boot", "UART log"):
            factory_version, boot_transcript = serial_log.wait_for_boot(
                factory, args.boot_timeout, "First-boot"
            )
        mac_match = CHIP_MAC_RE.search(boot_transcript)
        if mac_match:
            result.mac = mac_match.group(1)
        chip_match = CHIP_INFO_RE.search(boot_transcript)
        if chip_match:
            model, revision, cores, features = chip_match.groups()
            result.chip = f"{model} rev v{revision}, {cores} core(s), {features or 'no listed features'}"
        flash_match = CHIP_FLASH_RE.search(boot_transcript)
        if flash_match:
            result.flash = flash_match.group(1)
        heap_match = CHIP_HEAP_RE.search(boot_transcript)
        if heap_match:
            result.min_heap = human_bytes(int(heap_match.group(1)))
        tasks_match = TASKS_RE.search(boot_transcript)
        if tasks_match:
            result.tasks = tasks_match.group(1)
        result.version = factory_version
        reporter.success("First-boot", f"version:{factory_version}")
        result.uart0_ok = True
        reporter.success("UART0", "boot log received")
        tasks_ok = True

        if not args.skip_gnss:
            probe_timeout = max(args.gnss_local_timeout, args.uart1_local_timeout)
            with reporter.working("UART probe", "UART1 + UART2"):
                (gnss_local_kind, gnss_local_baud), (uart1_local_kind, uart1_local_baud) = \
                    serial_log.wait_for_uart_locals(boot_transcript, probe_timeout)
    except TestFailure as exc:
        reporter.failure(exc.step, str(exc), exc.log_path)
        record_failure(exc.step, str(exc))

    result.gnss_local = gnss_local_kind if not args.skip_gnss else "skipped"
    result.uart1_local = uart1_local_kind if not args.skip_gnss else "skipped"

    if tasks_ok and not args.skip_gnss:
        # UART2 (GNSS)
        if gnss_local_kind == "device":
            reporter.success("UART2 (GNSS)", f"device locked at {gnss_local_baud} baud")
        elif gnss_local_kind == "loopback":
            reporter.warning("UART2 (GNSS)", f"loopback at {gnss_local_baud} baud — no real device")
        else:
            reporter.failure("UART2 (GNSS)", "no device and no loopback on UART2")
            record_failure("UART2 (GNSS)", "no device and no loopback on UART2")
        # UART1
        if uart1_local_kind == "device":
            reporter.success("UART1", f"device locked at {uart1_local_baud} baud")
        elif uart1_local_kind == "loopback":
            reporter.warning("UART1", f"loopback at {uart1_local_baud} baud — no real device")
        else:
            reporter.failure("UART1", "no device and no loopback on UART1")
            record_failure("UART1", "no device and no loopback on UART1")
    elif args.skip_gnss:
        reporter.skipped("UART2 (GNSS)", "--skip-gnss")
        reporter.skipped("UART1", "--skip-gnss")
    elif not tasks_ok:
        reporter.skipped("UART2 (GNSS)", "tasks failed")
        reporter.skipped("UART1", "tasks failed")

    # ── WiFi ─────────────────────────────────────────────────────────────────
    wifi_ok = False
    wifi_teardown: "Callable[[], None] | None" = None
    if not tasks_ok:
        reporter.skipped("Network available", "tasks failed")
    elif args.skip_wifi:
        reporter.skipped("Network available", "--skip-wifi")
    else:
        with reporter.working("Network available", args.wifi_ssid if not args.no_manage_wifi else "manual Wi-Fi"):
            try:
                wifi_teardown = ensure_network(args, root, log_dir)
                wait_for_status(
                    args.base_url, args.http_timeout, log_dir=log_dir,
                    step="Network available", expected_firmware=factory, expected_pending="no",
                )
                reporter.success("Network available", "and connected")
                wifi_ok = True
            except TestFailure as exc:
                reporter.failure(exc.step, str(exc), exc.log_path)
                record_failure(exc.step, str(exc))

    ota_ok = False
    nmea_wifi_ok = False
    try:
        if args.skip_ota:
            # ── GNSS over WiFi (no OTA) ───────────────────────────────────────
            # Prove the device emits NMEA over WiFi without touching OTA. GET
            # /log replays "UART2 locked at <N> baud" for any checksum-valid
            # sentence, so a device with no fix still passes; GET /stream data
            # is a bonus that only appears once there is a real positional fix.
            if args.skip_gnss:
                reporter.skipped("GNSS WiFi", "--skip-gnss")
            elif not wifi_ok:
                reporter.skipped("GNSS WiFi", "--skip-wifi" if args.skip_wifi else "WiFi failed")
            else:
                with reporter.working("GNSS WiFi", "/log + /stream"):
                    nmea_wifi_ok = run_wifi_nmea_check(
                        args.base_url, log_dir,
                        args.gnss_local_timeout, args.real_gnss_timeout,
                        reporter,
                    )
                if not nmea_wifi_ok:
                    record_failure("GNSS WiFi", "device not emitting NMEA over WiFi")
        else:
            # ── OTA ───────────────────────────────────────────────────────────
            if not wifi_ok:
                reporter.skipped("OTA flash", "--skip-wifi" if args.skip_wifi else "WiFi failed")
            else:
                try:
                    assert serial_log is not None  # wifi_ok implies the port opened
                    serial_log.discard_input()
                    with reporter.working("OTA flash", "/flash"):
                        upload_ota(args.base_url, ota, args.upload_timeout, log_dir)
                    reporter.success("OTA flash")
                    with reporter.working("Second-boot", "UART log"):
                        ota_version, _ = serial_log.wait_for_boot(ota, args.boot_timeout, "Second-boot")
                    reporter.success("Second-boot", f"version:{ota_version}")

                    with reporter.working("Binary confirmation", "/flash/confirm"):
                        wait_for_status(
                            args.base_url, args.http_timeout, log_dir=log_dir,
                            step="Binary confirmation", expected_firmware=ota, expected_pending="yes",
                        )
                        confirm_ota(args.base_url, args.http_timeout, log_dir)
                        wait_for_status(
                            args.base_url, args.http_timeout, log_dir=log_dir,
                            step="Binary confirmation", expected_firmware=ota, expected_pending="no",
                        )
                    reporter.success("Binary confirmation")
                    ota_ok = True
                except TestFailure as exc:
                    reporter.failure(exc.step, str(exc), exc.log_path)
                    record_failure(exc.step, str(exc))

            # ── GNSS OTA ──────────────────────────────────────────────────────
            if not args.skip_gnss and ota_ok:
                mock_sentences: set[str] = set()
                with reporter.working("GNSS mocking", "/write + /stream"):
                    try:
                        mock_sentences = run_gnss_mock(
                            args.base_url, log_dir,
                            args.mock_stream_timeout, args.mock_upload_timeout,
                        )
                        reporter.success("GNSS mocking")
                    except TestFailure as exc:
                        reporter.failure(exc.step, str(exc), exc.log_path)

                with reporter.working("GNSS OTA", "/stream"):
                    run_gnss_with_loopback_fallback(
                        args.base_url, "GNSS OTA", mock_sentences,
                        args.real_gnss_timeout, args.http_timeout,
                        log_dir, reporter,
                    )
            elif args.skip_gnss:
                reporter.skipped("GNSS OTA", "--skip-gnss")
            elif args.skip_wifi:
                reporter.skipped("GNSS OTA", "--skip-wifi")
            else:
                reporter.skipped("GNSS OTA", "OTA failed")

    finally:
        if wifi_teardown is not None:
            wifi_teardown()
        # Close only after /flash/confirm: closing can glitch the reset lines
        # too, and a reset before confirmation would roll the new image back.
        if serial_log is not None:
            serial_log.close()

    wifi_required = tasks_ok and not args.skip_wifi
    if args.skip_ota:
        gnss_wifi_required = wifi_required and not args.skip_gnss
        result.passed = (
            tasks_ok
            and (not wifi_required or wifi_ok)
            and (not gnss_wifi_required or nmea_wifi_ok)
        )
    else:
        result.passed = tasks_ok and (not wifi_required or (wifi_ok and ota_ok))
    return result


def wait_for_port_gone(port: str, timeout: float = 90.0) -> bool:
    """Poll until the serial port device file disappears. Returns False on timeout."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if not Path(port).exists():
            return True
        time.sleep(0.5)
    return False


def wait_for_port_back(port: str | None, baud: int | None, log_dir: Path) -> str:
    """Block until the ESP reconnects. Raises KeyboardInterrupt on Ctrl+C."""
    if port:
        while not Path(port).exists():
            time.sleep(0.5)
        time.sleep(1.0)  # let USB settle before accessing
        return port
    # Auto-discover: keep retrying until something appears
    while True:
        try:
            return discover_port(None, baud or DEFAULT_SERIAL_BAUD, 5.0, log_dir)
        except TestFailure:
            pass


def fmt_timestamp(epoch: float) -> str:
    return time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(epoch)) if epoch else "-"


def fmt_clock(epoch: float) -> str:
    return time.strftime("%H:%M:%S", time.localtime(epoch)) if epoch else "-"


def fmt_duration(seconds: float) -> str:
    minutes, secs = divmod(int(seconds), 60)
    hours, minutes = divmod(minutes, 60)
    if hours:
        return f"{hours}h{minutes:02d}m{secs:02d}s"
    if minutes:
        return f"{minutes}m{secs:02d}s"
    return f"{secs}s"


def human_bytes(count: int) -> str:
    """Format a byte count as '1.09MB (1,153,433 bytes)'.

    Uses the largest unit that keeps the value >= 1 and truncates (never
    rounds up) to two decimals, so a nearly-full partition is not overstated.
    """
    if count < 1024:
        return f"{count:,} bytes"
    for unit, scale in (("GB", 1024 ** 3), ("MB", 1024 ** 2), ("kB", 1024)):
        if count >= scale:
            value = int(count / scale * 100) / 100
            return f"{value:.2f}{unit} ({count:,} bytes)"
    raise AssertionError("unreachable")


def partition_size_bytes(text: str) -> int:
    value = text.strip().upper()
    if value.endswith("K"):
        return int(value[:-1]) * 1024
    if value.endswith("M"):
        return int(value[:-1]) * 1024 * 1024
    return int(value, 0)


def read_partition_table(build_dir: Path) -> list[dict[str, str]]:
    """Dump the built partition-table.bin as rows via IDF's gen_esp32part.py."""
    table_bin = build_dir / "partition_table" / "partition-table.bin"
    idf_path = os.environ.get("IDF_PATH")
    if not idf_path or not table_bin.exists():
        return []
    gen_tool = Path(idf_path) / "components" / "partition_table" / "gen_esp32part.py"
    if not gen_tool.exists():
        return []
    result = capture([sys.executable, str(gen_tool), str(table_bin)], cwd=build_dir)
    if result.returncode != 0:
        return []

    rows: list[dict[str, str]] = []
    for line in result.stdout.splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        parts = [part.strip() for part in line.split(",")]
        if len(parts) < 5:
            continue
        rows.append({
            "name": parts[0], "type": parts[1], "subtype": parts[2],
            "offset": parts[3], "size": parts[4],
        })
    return rows


def partition_usage(row: dict[str, str], factory: FirmwareVariant, ota: FirmwareVariant) -> str:
    """Describe how much of an app partition its firmware image occupies."""
    if row["type"] != "app":
        return "-"
    if row["subtype"] == "factory":
        variant = factory
    elif row["subtype"].startswith("ota_"):
        variant = ota
    else:
        return "-"

    used = variant.bin_path.stat().st_size
    size = partition_size_bytes(row["size"])
    if size <= 0:
        return f"{human_bytes(used)} by {variant.flavor}"
    pct_used = used / size * 100
    return f"{human_bytes(used)} by {variant.flavor} ({pct_used:.0f}% used, {100 - pct_used:.0f}% free)"


def read_stream_config(build_dir: Path) -> dict[str, object]:
    """Project-specific sdkconfig values (STREAM_*, GNSS_*, OTA confirm timeout)."""
    config_path = build_dir / "config" / "sdkconfig.json"
    try:
        config = json.loads(config_path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    prefixes = ("STREAM_", "GNSS_", "OTA_CONFIRM")
    return {key: config[key] for key in sorted(config) if key.startswith(prefixes)}


def write_session_info(
    args: "argparse.Namespace",
    root: Path,
    factory: FirmwareVariant,
    ota: FirmwareVariant,
    log_dir: Path,
) -> None:
    """General data about the program under test: build identity, flash layout,
    firmware configuration, and the addresses/credentials the test will use."""
    if args.build_only:
        mode = "build-only"
    else:
        mode = "batch" if args.batch else "single"
        flags = [flag for flag in ("skip_ota", "skip_wifi", "skip_gnss", "no_manage_wifi")
                 if getattr(args, flag)]
        if flags:
            mode += " (" + ", ".join(f"--{flag.replace('_', '-')}" for flag in flags) + ")"

    sep = "═" * 84
    lines = [
        sep,
        "ESP32 hardware test session",
        sep,
        f"date:            {fmt_timestamp(time.time())}",
        f"host:            {socket.gethostname()} ({platform.platform()})",
        f"mode:            {mode}",
        f"project root:    {root}",
        f"firmware version: {factory.version_core}",
        f"serial port:     {args.port or 'auto-discover'}",
        f"serial baud:     {args.baud}",
        f"device address:  {args.base_url}",
        f"wifi interface:  {args.wifi_interface or '<not managed>'}",
        f"wifi ssid:       {args.wifi_ssid}",
        f"wifi password:   {args.wifi_password}",
        "",
        "── Firmware variants " + "─" * 63,
    ]
    for variant, role in ((factory, "flashed over UART"), (ota, "flashed over OTA")):
        lines += [
            f"{variant.flavor} ({role}):",
            f"  binary:  {variant.bin_path}",
            f"  size:    {human_bytes(variant.bin_path.stat().st_size)}",
            f"  sha256:  {variant.sha256}",
        ]

    lines += ["", f"── Flash layout ({factory.flavor} build) " + "─" * 40]
    bootloader_bin = factory.build_dir / "bootloader" / "bootloader.bin"
    if bootloader_bin.exists():
        # On the ESP32 the bootloader occupies 0x1000 up to the partition table.
        budget = 0x8000 - 0x1000
        used = bootloader_bin.stat().st_size
        lines.append(
            f"bootloader:  {human_bytes(used)} of {human_bytes(budget)} budget "
            f"({(budget - used) / budget * 100:.0f}% free)"
        )
    partitions = read_partition_table(factory.build_dir)
    if partitions:
        lines.append(f"{'name':<10}  {'type':<5}  {'subtype':<8}  {'offset':<9}  {'size':<24}  used")
        for row in partitions:
            size_text = human_bytes(partition_size_bytes(row["size"]))
            lines.append(
                f"{row['name']:<10}  {row['type']:<5}  {row['subtype']:<8}  "
                f"{row['offset']:<9}  {size_text:<24}  {partition_usage(row, factory, ota)}"
            )
    else:
        lines.append("partition table: could not be read from the build directory")

    lines += ["", f"── Firmware configuration ({factory.flavor} sdkconfig) " + "─" * 30]
    stream_config = read_stream_config(factory.build_dir)
    if stream_config:
        width = max(len(key) for key in stream_config)
        lines += [f"{key:<{width}}  {value}" for key, value in stream_config.items()]
    else:
        lines.append("sdkconfig.json: could not be read from the build directory")

    lines += [sep, ""]
    log_dir.mkdir(parents=True, exist_ok=True)
    info_path = log_dir / "session-info.txt"
    info_path.write_text("\n".join(lines))
    print(f"Session info written to {info_path}")


def write_batch_summary(
    results: list[BatchRunResult],
    log_dir: Path,
    factory: FirmwareVariant,
    ota: FirmwareVariant,
    base_url: str,
    session_start: float,
) -> None:
    n_pass = sum(1 for r in results if r.passed)
    n_fail = len(results) - n_pass
    sep = "═" * 102
    lines = [
        sep,
        f"Batch complete — {len(results)} run(s)   {n_pass} passed   {n_fail} failed",
        f"started:  {fmt_timestamp(session_start)}   finished: {fmt_timestamp(time.time())}"
        f"   elapsed: {fmt_duration(time.time() - session_start)}",
        f"firmware: {factory.version_core}   factory: {factory.flavor} (sha256 {factory.sha256[:12]}…)"
        f"   ota: {ota.flavor} (sha256 {ota.sha256[:12]}…)",
        f"address:  {base_url}",
        sep,
        f"{'run':>4}  {'MAC':<19}  {'result':<6}  {'time':<8}  {'dur':>6}  "
        f"{'U0':<4}  {'U1':<9}  {'U2(GNSS)':<9}  details",
        "─" * 102,
    ]
    for r in results:
        status = "PASS" if r.passed else "FAIL"
        u0 = "ok" if r.uart0_ok else "fail"
        if r.passed:
            detail = r.version or "ok"
        else:
            detail = f"{r.failure_step}: {r.failure_detail}" if r.failure_step else "unknown"
        lines.append(
            f"{r.run_num:>4}  {r.mac:<19}  {status:<6}  {fmt_clock(r.started_at):<8}  "
            f"{fmt_duration(r.duration):>6}  {u0:<4}  "
            f"{r.uart1_local:<9}  {r.gnss_local:<9}  {detail}"
        )
    lines += [sep, ""]
    text = "\n".join(lines)
    print("\n" + text)
    summary_path = log_dir / "batch-summary.txt"
    summary_path.write_text(text)
    print(f"Summary written to {summary_path}")
    write_batch_verbose(results, log_dir, base_url)


def write_batch_verbose(results: list[BatchRunResult], log_dir: Path, base_url: str) -> None:
    """Verbose companion to batch-summary.txt with per-device hardware data.

    Written to disk only (not printed) so the console summary stays compact.
    The chip/flash/heap/tasks values are parsed from the firmware's boot log.
    """
    n_pass = sum(1 for r in results if r.passed)
    n_fail = len(results) - n_pass
    sep = "═" * 84
    lines = [
        sep,
        f"{len(results)} run(s)   {n_pass} passed   {n_fail} failed",
        sep,
    ]
    for r in results:
        status = "PASS" if r.passed else "FAIL"
        lines += [
            f"Run {r.run_num:03d} — {r.mac}  {status}",
            f"  started:       {fmt_timestamp(r.started_at)}",
            f"  duration:      {fmt_duration(r.duration)}",
            f"  serial port:   {r.port or 'unknown'}",
            f"  address:       {base_url}",
            f"  version:       {r.version or 'unknown'}",
            f"  chip:          {r.chip}",
            f"  flash:         {r.flash}",
            f"  min free heap: {r.min_heap}",
            f"  tasks:         {r.tasks}",
            f"  UART0:         {'ok' if r.uart0_ok else 'fail'}",
            f"  UART1:         {r.uart1_local}",
            f"  UART2 (GNSS):  {r.gnss_local}",
            f"  logs:          {r.log_dir}",
        ]
        if not r.passed:
            failure = f"{r.failure_step}: {r.failure_detail}" if r.failure_step else "unknown"
            lines.append(f"  failure:       {failure}")
        lines.append("─" * 84)
    lines.append("")
    verbose_path = log_dir / "batch-summary-verbose.txt"
    verbose_path.write_text("\n".join(lines))
    print(f"Verbose summary written to {verbose_path}")


def batch_main(
    args: "argparse.Namespace",
    root: Path,
    factory: FirmwareVariant,
    ota: FirmwareVariant,
    log_dir: Path,
    reporter: StatusReporter,
) -> int:
    results: list[BatchRunResult] = []
    run_num = 0
    session_start = time.time()
    print("\nBatch mode active — Ctrl+C to stop and print summary\n")

    while True:
        run_num += 1
        run_log_dir = log_dir / f"run-{run_num:03d}"
        run_log_dir.mkdir(parents=True, exist_ok=True)

        print(f"── Run {run_num} ──────────────────────────────────────────────────────")
        port: str | None = None
        with reporter.working("Serial-available"):
            try:
                port = discover_port(args.port, args.baud, args.probe_timeout, run_log_dir)
                reporter.success("Serial-available", port)
            except TestFailure as exc:
                reporter.failure(exc.step, str(exc), exc.log_path)

        if port is None:
            print("Could not find serial port — stopping batch.")
            break

        try:
            run_started = time.time()
            result = run_device_test(args, root, factory, ota, port, run_log_dir, run_num, reporter)
        except KeyboardInterrupt:
            # partial run — don't record it
            break

        result.port = port
        result.started_at = run_started
        result.duration = time.time() - run_started
        results.append(result)
        status = "PASS" if result.passed else "FAIL"
        print(f"\n  → {result.mac}  {status}\n")

        # Wait for disconnect then reconnect
        print(f"Disconnect ESP from {port}, then connect the next one...")
        try:
            if wait_for_port_gone(port):
                print("  disconnected. Waiting for next ESP (Ctrl+C to stop)...")
                next_port = wait_for_port_back(
                    port if args.port else None, args.baud, log_dir
                )
                print(f"  connected on {next_port}.")
            else:
                print(f"  port {port} did not disappear — assuming swap on same port.")
        except KeyboardInterrupt:
            break

    write_batch_summary(results, log_dir, factory, ota, args.base_url, session_start)
    passed = sum(1 for r in results if r.passed)
    return 0 if results and passed == len(results) else 1


def main() -> int:
    args = parse_args()
    root = project_root()
    build_root = args.build_root.resolve()
    log_dir = (args.log_dir or build_root / "logs").resolve()
    reporter = StatusReporter()

    if "IDF_PATH" not in os.environ:
        raise TestFailure("Build", "IDF_PATH is not set; run through the Makefile target")

    if not args.wifi_interface and not (args.build_only or args.skip_wifi or args.no_manage_wifi):
        raise TestFailure(
            "Network available",
            "no Wi-Fi interface specified; set TEST_WIFI_IFACE/--wifi-interface (e.g. wlan1), or use --skip-wifi / --no-manage-wifi",
        )

    # ── Build (no dependencies — always runs) ───────────────────────────────
    factory: FirmwareVariant | None = None
    ota: FirmwareVariant | None = None
    build_ok = False
    with reporter.working("Build"):
        try:
            factory = build_variant(root, build_root, args.factory_flavor, log_dir)
            ota = build_variant(root, build_root, args.ota_flavor, log_dir)
            build_ok = True
        except TestFailure as exc:
            reporter.failure(exc.step, str(exc), exc.log_path)
    if build_ok:
        reporter.success("Build")
        write_session_info(args, root, factory, ota, log_dir)

    if args.build_only:
        return 0 if build_ok else 1

    if not build_ok:
        return 1

    if args.batch:
        return batch_main(args, root, factory, ota, log_dir, reporter)

    # ── Single run ───────────────────────────────────────────────────────────
    port: str | None = None
    with reporter.working("Serial-available"):
        try:
            port = discover_port(args.port, args.baud, args.probe_timeout, log_dir)
            reporter.success("Serial-available", port)
        except TestFailure as exc:
            reporter.failure(exc.step, str(exc), exc.log_path)

    if not port:
        return 1

    run_started = time.time()
    result = run_device_test(args, root, factory, ota, port, log_dir, 1, reporter)
    result.port = port
    result.started_at = run_started
    result.duration = time.time() - run_started
    write_batch_verbose([result], log_dir, args.base_url)
    return 0 if result.passed else 1


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except TestFailure as exc:
        StatusReporter().failure(exc.step, str(exc), exc.log_path)
        raise SystemExit(1)
    except KeyboardInterrupt:
        # Ctrl+C outside of batch mode
        StatusReporter().failure("Interrupted", "received Ctrl+C")
        raise SystemExit(130)
