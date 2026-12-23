"""ESP32 SERIAL LINK: send per-side speed commands, receive sensor data.

The ESP32 owns the motors (firmware/esp32_robot). It brakes on its own when no
valid command arrives for 300 ms, so the Pi must call send_speed() every
control tick, including when the target is zero.

Protocol (text lines, 115200 baud):
  Pi -> ESP32  C,<seq>,<left_mps>,<right_mps>
  ESP32 -> Pi  T,<ms>,<estL_m>,<estR_m>,<rangeL_m>,<rangeC_m>,<rangeR_m>,<gyroZ_dps>,<heading_deg>
               estL/estR are ESTIMATED cumulative travel per side in metres.
               F companion frames identify command estimates versus calibrated
               single-channel photo pulses with inferred direction.
               "nan" marks missing, out-of-range or stale values.
               Lines starting with "#" are firmware diagnostics.

Unknown is always NaN here, never 0. All host timestamps use time.monotonic(),
the same clock as LatestFrameCamera, so odometry can be matched to frames.
"""

# File responsibilities and provenance: docs/CODE_SOURCES.md (project root).
# Beginner reading order, units and editable settings: docs/CODE_WALKTHROUGH.md.

from collections import deque
from dataclasses import dataclass

# Serial API supplied by pySerial; the C/T/E/F/R protocol is project-specific.
# https://pyserial.readthedocs.io/en/latest/pyserial_api.html
import math
import threading
import time

NAN = float("nan")


def encode_command(sequence, left_mps, right_mps):
    """Build one command line. Non-finite speeds are refused, not sent."""
    if not (math.isfinite(left_mps) and math.isfinite(right_mps)):
        raise ValueError("Speed commands must be finite")
    return f"C,{int(sequence) & 0xFFFF},{left_mps:.3f},{right_mps:.3f}\n".encode(
        "ascii"
    )


def _number(text, allow_nan):
    """Parse one numeric field; raise ValueError on garbage or disallowed nan/inf."""
    value = float(text)
    if math.isinf(value):
        value = NAN  # Never treat an infinite range as "far away and clear".
    if math.isnan(value) and not allow_nan:
        raise ValueError("unexpected nan")
    return value


@dataclass(frozen=True)
class Telemetry:
    """One parsed T line, stamped with the Pi's receipt time."""

    received_at: float  # Pi monotonic seconds.
    esp_ms: int
    left_travel_m: float  # Source identified by the F companion frame.
    right_travel_m: float
    ranges_m: tuple  # left, centre, right; NaN = unknown.
    gyro_z_dps: float
    heading_deg: float


def parse_telemetry(line, received_at):
    """Return Telemetry for a well-formed T line, otherwise None."""
    fields = line.strip().split(",")
    if len(fields) != 9 or fields[0] != "T":
        return None
    try:
        esp_ms = int(fields[1])
        if esp_ms < 0:
            return None
        left_travel = _number(fields[2], allow_nan=True)
        right_travel = _number(fields[3], allow_nan=True)
        ranges = tuple(_number(value, allow_nan=True) for value in fields[4:7])
        gyro = _number(fields[7], allow_nan=True)
        heading = _number(fields[8], allow_nan=True)
    except ValueError:
        return None
    ranges = tuple(value if value >= 0 else NAN for value in ranges)
    return Telemetry(
        received_at, esp_ms, left_travel, right_travel, ranges, gyro, heading
    )


@dataclass(frozen=True)
class LinkState:
    """Latest robot state, with staleness already applied.

    odometry_source distinguishes command estimates from single-channel photo
    travel. Pulse-derived wheel travel still does not measure ground slip.
    """

    received_at: float
    age_s: float
    esp_ms: int
    left_travel_m: float
    right_travel_m: float
    left_speed_mps: float  # Estimated; NaN until enough history exists.
    right_speed_mps: float
    ranges_m: tuple  # NaN if unknown or older than maximum_range_age_s.
    gyro_z_dps: float
    heading_deg: float
    odometry_source: str = "command_estimate"
    photo_fault_mask: int = 0
    wheel_pulses: tuple = ()
    wheel_speeds_mps: tuple = ()
    emergency_mask: int = 0
    emergency_status_age_s: float = None
    wheel_feedback_age_s: float = None

    @property
    def travel_m(self):
        """Straight-line travel: mean of both sides."""
        return (self.left_travel_m + self.right_travel_m) / 2

    @property
    def speed_mps(self):
        """Estimated forward speed: mean of both sides (NaN if either is unknown)."""
        return (self.left_speed_mps + self.right_speed_mps) / 2


@dataclass(frozen=True)
class _Sample:
    """One received telemetry sample plus wheel travel/speed used for interpolation."""

    telemetry: Telemetry
    left_travel_m: float
    right_travel_m: float
    left_speed_mps: float
    right_speed_mps: float


def parse_wheel_feedback(line, received_at):
    """Versioned F companion frame. Single-channel direction remains inferred."""
    fields = line.strip().split(",")
    if len(fields) != 12 or fields[0] != "F":
        return None
    try:
        ms, mode = int(fields[1]), int(fields[2])
        pulses = tuple(int(v) for v in fields[3:7])
        speeds = tuple(_number(v, allow_nan=True) for v in fields[7:11])
        faults = int(fields[11])
        if (
            ms < 0
            or mode not in (0, 1, 2, 3)
            or any(not 0 <= v <= 0xFFFFFFFF for v in pulses)
            or not 0 <= faults <= 15
        ):
            return None
    except ValueError:
        return None
    return dict(
        received_at=received_at,
        ms=ms,
        mode=mode,
        pulses=pulses,
        speeds=speeds,
        faults=faults,
    )


def open_serial_port(port, baud):
    """Open a physical pyserial port; virtual devices are injected by tests."""
    if "://" in port:
        raise ValueError(
            "Use a physical serial device path; virtual ports belong to the laptop test harness"
        )
    try:
        import serial
    except ImportError as error:
        raise RuntimeError(
            "pyserial is required for the robot: pip install -r requirements.txt"
        ) from error
    return serial.Serial(port, baud, timeout=0.1, write_timeout=0.2)


class Esp32Link:
    """Background telemetry reader plus a thread-safe command writer."""

    def __init__(
        self,
        port,
        baud=115200,
        maximum_range_age_s=0.25,
        speed_window_s=0.2,
        history_s=3.0,
        serial_port=None,
        clock=time.monotonic,
    ):
        """Open the port (or use an injected fake) and start the reader thread."""
        self.maximum_range_age_s = maximum_range_age_s
        self.speed_window_ms = speed_window_s * 1000
        self.history_s = history_s
        self.clock = clock
        self.serial = (
            serial_port if serial_port is not None else open_serial_port(port, baud)
        )
        self.lock = threading.Lock()
        self.write_lock = threading.Lock()
        self.history = deque()  # _Sample, oldest first.
        self.sequence = 0
        self.rejected_lines = 0
        self.last_diagnostic = None
        self.wheel_feedback = None
        self.emergency_feedback = None
        self.error = None
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self.read_forever, daemon=True)
        self.thread.start()

    # ------------------------------------------------------------ reading
    def read_forever(self):
        """Split the byte stream into lines until closed; record port failures."""
        buffer = b""
        try:
            while not self.stop_event.is_set():
                chunk = self.serial.read(256)
                if not chunk:
                    continue
                buffer += chunk
                *lines, buffer = buffer.split(b"\n")
                if len(buffer) > 512:  # No newline in a long time: wrong baud rate.
                    buffer = b""
                    self.rejected_lines += 1
                for raw in lines:
                    self.handle_line(raw.decode("ascii", errors="replace"))
        except Exception as error:  # Unplugged cable, permission loss, ...
            if not self.stop_event.is_set():
                self.error = error

    def _latch_reset(self):
        """Called with the history lock held. Only a new session may re-arm."""
        self.error = RuntimeError(
            "ESP32 restarted or clock regressed. Re-establish heading and "
            "wheel odometry before restarting the robot program."
        )
        self.history.clear()
        self.wheel_feedback = None
        self.emergency_feedback = None

    def handle_line(self, line):
        """Store one telemetry line; keep diagnostics; count anything else."""
        line = line.strip()
        if not line or self.error:
            return
        if line.startswith("#"):
            self.last_diagnostic = line[1:].strip()
            if self.last_diagnostic.startswith(("esp32_robot booting", "esp32_robot ready")):
                with self.lock:
                    if self.history:
                        self._latch_reset()
            return
        if line.startswith("E,"):
            try:
                fields = line.split(",")
                if (
                    len(fields) != 3
                    or int(fields[1]) < 0
                    or not 0 <= int(fields[2]) <= 7
                ):
                    raise ValueError("bad emergency frame")
                with self.lock:
                    self.emergency_feedback = (self.clock(), int(fields[2]))
            except ValueError:
                self.rejected_lines += 1
            return
        if line.startswith("F,"):
            feedback = parse_wheel_feedback(line, self.clock())
            if feedback is None:
                self.rejected_lines += 1
            else:
                with self.lock:
                    self.wheel_feedback = feedback
            return
        telemetry = parse_telemetry(line, self.clock())
        if telemetry is None:
            self.rejected_lines += 1  # Boot noise or corruption: never used.
            return
        with self.lock:
            if self.history and telemetry.esp_ms <= self.history[-1].telemetry.esp_ms:
                # Ignore duplicate frames without refreshing telemetry. A
                # backward clock invalidates the mission's orientation origin.
                if telemetry.esp_ms < self.history[-1].telemetry.esp_ms:
                    self._latch_reset()
                return
            self.history.append(self._derive(telemetry))
            while (
                self.history
                and telemetry.received_at - self.history[0].telemetry.received_at
                > self.history_s
            ):
                self.history.popleft()

    def _derive(self, telemetry):
        """Derive speed from reported travel over ~speed_window_s of ESP32 time."""
        left = telemetry.left_travel_m
        right = telemetry.right_travel_m
        left_speed = right_speed = NAN
        reference = None
        for sample in self.history:  # Oldest sample still inside the window.
            if telemetry.esp_ms - sample.telemetry.esp_ms <= self.speed_window_ms:
                reference = sample
                break
        if reference is None and self.history:
            reference = self.history[-1]  # Sparse telemetry: use the previous one.
        if reference is not None:
            seconds = (telemetry.esp_ms - reference.telemetry.esp_ms) / 1000
            if seconds > 0:
                left_speed = (left - reference.left_travel_m) / seconds
                right_speed = (right - reference.right_travel_m) / seconds
        return _Sample(telemetry, left, right, left_speed, right_speed)

    # ------------------------------------------------------------ queries
    def latest(self, now=None):
        """Newest state with stale ranges masked to NaN, or None before any data."""
        with self.lock:
            sample = self.history[-1] if self.history else None
            feedback = self.wheel_feedback
            emergency = self.emergency_feedback
        if sample is None:
            return None
        now = self.clock() if now is None else now
        telemetry = sample.telemetry
        age = now - telemetry.received_at
        source, faults, pulses, speeds = "command_estimate", 0, (), ()
        left_speed, right_speed = sample.left_speed_mps, sample.right_speed_mps
        if feedback:
            mode = feedback["mode"]
            source = {
                0: "command_estimate",
                1: "photo_inferred_direction",
                2: "photo_uncalibrated",
                3: "photo_fault",
            }[mode]
            faults, pulses, speeds = (
                feedback["faults"],
                feedback["pulses"],
                feedback["speeds"],
            )
            if (
                mode in (2, 3)
                or faults
                or (
                    mode == 1
                    and now - feedback["received_at"] > self.maximum_range_age_s
                )
            ):
                left_speed = right_speed = NAN
            elif mode == 1:
                # The ESP32 measures edge periods, so slow wheels remain observable
                # even when there is no new pulse in our telemetry window.
                left_speed = (speeds[0] + speeds[1]) / 2
                right_speed = (speeds[2] + speeds[3]) / 2
        ranges = (
            telemetry.ranges_m
            if age <= self.maximum_range_age_s
            else (NAN,) * len(telemetry.ranges_m)
        )
        return LinkState(
            received_at=telemetry.received_at,
            age_s=age,
            esp_ms=telemetry.esp_ms,
            left_travel_m=sample.left_travel_m,
            right_travel_m=sample.right_travel_m,
            left_speed_mps=left_speed,
            right_speed_mps=right_speed,
            ranges_m=ranges,
            gyro_z_dps=telemetry.gyro_z_dps,
            heading_deg=telemetry.heading_deg,
            odometry_source=source,
            photo_fault_mask=faults,
            wheel_pulses=pulses,
            wheel_speeds_mps=speeds,
            emergency_mask=emergency[1] if emergency else 0,
            emergency_status_age_s=now - emergency[0] if emergency else None,
            wheel_feedback_age_s=now - feedback["received_at"] if feedback else None,
        )

    def odometry_at(self, timestamp, maximum_gap_s=0.25):
        """(travel_m, speed_mps, gyro_z_dps) at a Pi monotonic time, or None.

        Interpolates travel/speed between the two telemetry lines around a
        camera frame. Gyro is the larger magnitude of the two (conservative for
        the rotation check). Returns None instead of extrapolating across gaps.
        """
        with self.lock:
            samples = list(self.history)
        if not samples:
            return None

        def values(sample):
            """Average the two motor sides into straight-line travel and speed."""
            return (
                (sample.left_travel_m + sample.right_travel_m) / 2,
                (sample.left_speed_mps + sample.right_speed_mps) / 2,
            )

        last = samples[-1]
        if timestamp >= last.telemetry.received_at:
            if timestamp - last.telemetry.received_at > maximum_gap_s:
                return None
            return (*values(last), last.telemetry.gyro_z_dps)
        for before, after in zip(samples, samples[1:]):
            start, end = before.telemetry.received_at, after.telemetry.received_at
            if start <= timestamp <= end:
                if end - start > maximum_gap_s:
                    return None
                weight = 0.0 if end <= start else (timestamp - start) / (end - start)
                (travel0, speed0), (travel1, speed1) = values(before), values(after)
                gyro0, gyro1 = before.telemetry.gyro_z_dps, after.telemetry.gyro_z_dps
                gyro = (
                    NAN
                    if math.isnan(gyro0) or math.isnan(gyro1)
                    else max(gyro0, gyro1, key=abs)
                )
                return (
                    travel0 + weight * (travel1 - travel0),
                    speed0 + weight * (speed1 - speed0),
                    gyro,
                )
        return None  # Older than the retained history.

    # ------------------------------------------------------------ writing
    def request_emergency_release(self):
        """Request only; ESP32 retains final authority and does not start motors."""
        with self.write_lock:
            if self.error:
                return
            self.sequence = (self.sequence + 1) & 0xFFFF
            self.serial.write(f"R,{self.sequence}\n".encode("ascii"))

    def send_speed(self, left_mps, right_mps):
        """Send one command and return its sequence number. Call every tick."""
        with self.write_lock:
            if self.error:
                left_mps = right_mps = 0.0
            self.sequence = (self.sequence + 1) & 0xFFFF
            self.serial.write(encode_command(self.sequence, left_mps, right_mps))
            return self.sequence

    def close(self):
        """Command zero a few times, stop the reader and release the port."""
        try:
            for _ in range(3):
                self.send_speed(0.0, 0.0)
                time.sleep(0.02)
        except Exception:
            pass  # The firmware watchdog brakes anyway.
        self.stop_event.set()
        self.thread.join(timeout=1)
        try:
            self.serial.close()
        except Exception:
            pass
