"""Small, transport-independent SIM7600 AT+CGPSINFO response parser.

Format credit: Waveshare SIM7600G-H HAT documentation:
https://www.waveshare.com/wiki/SIM7600G-H_4G_HAT
This is project-authored parsing, not a copied modem driver. No SIM PIN, APN,
USB device, subscription or physical modem is configured by importing it.
The SIM7600 sentence has no accuracy estimate: NEVER infer precision from the
number of decimal places. The navigation caller must supply an uncertainty.
"""

import math
import re
from datetime import datetime


def fix_timestamp(date, utc):
    """Parse CGPSINFO DDMMYY and HHMMSS[.fraction] before comparing fixes."""
    if not re.fullmatch(r"[0-9]{6}", date) or not re.fullmatch(
        r"[0-9]{6}(?:\.[0-9]+)?", utc
    ):
        raise ValueError("Invalid GNSS date or UTC")
    # datetime also rejects impossible calendar dates and times. Store whole
    # microseconds so different spellings of one instant cannot renew its age.
    seconds, _, fraction = utc.partition(".")
    stamp = datetime.strptime(date + seconds, "%d%m%y%H%M%S")
    return stamp.replace(microsecond=int((fraction + "000000")[:6]))


def _coordinate(text, hemisphere, latitude):
    """NMEA degrees/minutes -> signed decimal degrees, validating boundaries."""
    allowed = ("N", "S") if latitude else ("E", "W")
    if hemisphere not in allowed:
        raise ValueError("Invalid GNSS hemisphere")
    value = float(text)
    degrees, minutes = divmod(value, 100)
    limit = 90 if latitude else 180
    result = degrees + minutes / 60
    if not math.isfinite(value) or value < 0 or minutes >= 60 or result > limit:
        raise ValueError("Invalid GNSS coordinate")
    return -result if hemisphere in ("S", "W") else result


def parse_cgpsinfo(line):
    """Return a fix dict, or None for the modem's empty/no-fix response.

    The receive timestamp belongs to the adapter; date/time strings are retained
    for diagnostics. Speed is in knots on the wire and converted to m/s here.
    Reject malformed responses instead of silently manufacturing (0, 0).
    """
    if not line.strip().startswith("+CGPSINFO:"):
        raise ValueError("Expected +CGPSINFO response")
    fields = [value.strip() for value in line.split(":", 1)[1].split(",")]
    if len(fields) != 9:
        raise ValueError("Expected nine CGPSINFO fields")
    if not any(fields):
        return None
    latitude = _coordinate(fields[0], fields[1], True)
    longitude = _coordinate(fields[2], fields[3], False)
    fix_timestamp(fields[4], fields[5])
    speed = float(fields[7]) * 0.514444 if fields[7] else None
    if speed is not None and (not math.isfinite(speed) or speed < 0):
        raise ValueError("Invalid GNSS speed")
    return dict(
        latitude=latitude,
        longitude=longitude,
        date=fields[4],
        utc=fields[5],
        speed_mps=speed,
    )
