"""Bounded exposure/gain selection from the central image brightness."""
import math

TARGET_BRIGHTNESS = 110.0
BRIGHTNESS_TOLERANCE = 8.0
MIN_EXPOSURE_US = 100.0
MAX_EXPOSURE_US = 10000.0
MAX_GAIN_DB = 30.0


def suggest_settings(brightness, exposure_us, gain_db):
    if not all(math.isfinite(v) for v in (brightness, exposure_us, gain_db)) or exposure_us <= 0:
        raise ValueError("Invalid camera brightness or exposure readback")
    ratio = max(.25, min(4., TARGET_BRIGHTNESS / max(1., brightness)))
    # Damping avoids oscillation; redistribute sensitivity to reduce gain first.
    sensitivity = exposure_us * 10 ** (gain_db / 20) * ratio ** .8
    exposure = max(MIN_EXPOSURE_US, min(MAX_EXPOSURE_US, sensitivity))
    gain = max(0., min(MAX_GAIN_DB, 20 * math.log10(max(1., sensitivity / exposure))))
    exposure, gain = float(round(exposure)), round(gain, 1)
    close = math.isclose(exposure, exposure_us, rel_tol=.03, abs_tol=15) and abs(gain - gain_db) <= .2
    target_met = abs(brightness - TARGET_BRIGHTNESS) <= BRIGHTNESS_TOLERANCE
    at_limit = ((exposure == MIN_EXPOSURE_US and gain == 0)
                or (exposure == MAX_EXPOSURE_US and gain == MAX_GAIN_DB))
    return dict(exposure_us=exposure, gain_db=gain, done=close and (target_met or at_limit),
                limited=not target_met, brightness=brightness)
