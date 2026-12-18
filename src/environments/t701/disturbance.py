"""Time-driven moving supports for simulation-only recovery experiments."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from environments.backend import ConfigError


@dataclass(frozen=True)
class PadMotion:
    start: int
    end: int
    origin: np.ndarray
    delta: np.ndarray

    @classmethod
    def load(cls, spec, index, initial, half_extent):
        try:
            start, end = spec["first_step"], spec["last_step"]
            displacements = np.asarray(spec["offsets_xy_m"], dtype=float)
            if not 0 <= index < len(displacements):
                raise ConfigError("Missing pad disturbance state")
            delta = displacements[index]
        except (ValueError, TypeError, KeyError, IndexError) as error:
            raise ConfigError("Invalid pad disturbance") from error
        if (type(start) is not int or type(end) is not int or not 0 < start < end
                or delta.shape != (2, 2) or not np.isfinite(delta).all() or not delta.any()):
            raise ConfigError("Invalid pad timing or offsets")
        origin = np.array(initial, dtype=float)[:, :2]
        final = origin + delta
        if (np.any(final < [0.125+half_extent, -0.38+half_extent])
                or np.any(final > [0.445-half_extent, 0.38-half_extent])):
            raise ConfigError("Pad would leave the work surface")
        # Require one common separation axis throughout the interpolation.
        if not np.any(np.minimum(origin[1]-origin[0], final[1]-final[0]) >= 2*half_extent):
            raise ConfigError("Pad paths might overlap")
        return cls(start, end, origin, delta)

    def xy(self, step):
        progress = float(np.clip((step-self.start+1)/(self.end-self.start+1), 0, 1))
        return self.origin + self.delta * (progress**2 * (3-2*progress))

    def report(self, step):
        return {"first_step": self.start, "last_step": self.end, "finished": step >= self.end,
                "initial_xy": self.origin.tolist(), "current_xy": self.xy(step).tolist()}
