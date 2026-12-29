"""Source-exposure acceptance policy, distinct from an optical calibration."""
import math

DEFAULT_MAX_EXPOSURE_US=3000


def exposure_accepted(value,maximum_us=DEFAULT_MAX_EXPOSURE_US):
    return (not isinstance(value,bool) and isinstance(value,(int,float))
            and math.isfinite(value) and 0<value<=maximum_us)
