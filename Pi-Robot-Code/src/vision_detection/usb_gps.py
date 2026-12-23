"""Read timestamped NMEA fixes from a dedicated USB GPS receiver."""
from datetime import datetime, timezone
from functools import reduce
from operator import xor

from .physical_delivery import Sim7600Reader


class UsbGpsReader(Sim7600Reader):
    """Listen to a dedicated USB receiver without sending modem commands."""

    def consume(self, sentence, received_at, utc_now):
        try:
            packet, checksum = sentence.removeprefix("$").split("*")
            if not sentence.startswith("$") or reduce(xor, packet.encode(), 0) != int(checksum, 16):
                return
            fields = packet.split(",")
            if fields[0] not in ("GPRMC", "GNRMC"):
                return
            stamp = datetime.strptime(fields[9] + fields[1].split(".")[0], "%d%m%y%H%M%S").replace(tzinfo=timezone.utc)
            age = (utc_now - stamp).total_seconds()
            if (self.last_gnss_time is not None and stamp <= self.last_gnss_time) or not 0 <= age <= self.config["maximum_fix_age_s"]:
                return
            self.last_gnss_time = stamp
            if fields[2] != "A":
                self.fix = None
                return
            def coordinate(raw, side, degree_digits, negative):
                degrees, minutes = int(raw[:degree_digits]), float(raw[degree_digits:])
                limit = 90 if negative == "S" else 180
                if (side not in ("NS" if negative == "S" else "EW")
                        or not 0 <= minutes < 60 or not 0 <= degrees + minutes / 60 <= limit):
                    raise ValueError("Invalid coordinate")
                return (degrees + minutes / 60) * (-1 if side == negative else 1)
            self.fix = dict(latitude=coordinate(fields[3], fields[4], 2, "S"),
                            longitude=coordinate(fields[5], fields[6], 3, "W"),
                            received_at=received_at-age, uncertainty_m=self.config["assumed_uncertainty_m"])
        except (ValueError, IndexError):
            return


    def start(self):
        if self.serial is None:
            import serial
            self.serial = serial.Serial(self.config["at_port"], self.config["baud"], timeout=0.1)
        self.thread.start()

    def run(self):
        try:
            while not self.stop_event.is_set():
                sentence = self.serial.readline(512).decode("ascii", errors="replace").strip()
                with self.lock:
                    self.consume(sentence, self.clock(), datetime.now(timezone.utc))
        except (OSError, ValueError) as error:
            self.error = error
