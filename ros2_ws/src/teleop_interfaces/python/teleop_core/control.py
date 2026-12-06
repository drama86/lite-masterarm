"""Model-space mapping and bounded bilateral coupling. No ROS or GUI imports."""
from dataclasses import dataclass
import math

MAPPING_VERSION = 'uvms-joint-map-v1'
MASTER_NAMES = ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6')
SLAVE_NAMES = ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6_left')
SOURCE = (1, 0, 2, 3, 4, 5)
DIRECTION = (1., 1., -1., 1., 1., 1.)
MODEL_LOWER = (-1.57, -3.14, -5.23, -3.14, -3.14, -1.57)
MODEL_UPPER = (0., 3.14, 0., 3.14, 3.14, 1.57)


def vector(values, size=6):
    result = tuple(float(x) for x in values)
    if len(result) != size or not all(math.isfinite(x) for x in result):
        raise ValueError(f'expected {size} finite values')
    return result


def clamp(x, lower, upper):
    return max(lower, min(upper, x))


def mapped_delta(master, master_reference, slave_reference):
    q, qm, qs = vector(master), vector(master_reference), vector(slave_reference)
    return tuple(qs[i] + DIRECTION[i] * (q[SOURCE[i]] - qm[SOURCE[i]])
                 for i in range(6))


def simulation_map(master, master_reference, slave_reference, lower, upper):
    """Preserve historical absolute J1-J4 and relative J5/J6 semantics."""
    q = vector(master)
    result = list(mapped_delta(q, master_reference, slave_reference))
    for i in range(4):
        result[i] = DIRECTION[i] * q[SOURCE[i]]
    return tuple(clamp(x, lo, hi) for x, lo, hi in zip(result, vector(lower), vector(upper)))


@dataclass(frozen=True)
class Coordinates:
    """q_model = scale * q_driver + offset; power-consistent torque mapping."""
    scale: tuple
    offset: tuple

    def __post_init__(self):
        vector(self.scale, len(self.scale))
        vector(self.offset, len(self.scale))
        if any(abs(s) < 1e-9 for s in self.scale):
            raise ValueError('coordinate scale must be nonzero')

    def model(self, raw):
        return tuple(s*x+b for s, x, b in zip(self.scale, vector(raw, len(self.scale)), self.offset))

    def driver(self, model):
        return tuple((x-b)/s for s, x, b in zip(self.scale, vector(model, len(self.scale)), self.offset))

    def driver_torque(self, tau):
        return tuple(s*t for s, t in zip(self.scale, vector(tau, len(self.scale))))

    def intersect_limits(self, driver_lower, driver_upper, model_lower, model_upper):
        a, b = self.model(driver_lower), self.model(driver_upper)
        lo = tuple(max(min(x, y), z) for x, y, z in zip(a, b, model_lower))
        hi = tuple(min(max(x, y), z) for x, y, z in zip(a, b, model_upper))
        if any(x >= y for x, y in zip(lo, hi)):
            raise ValueError('hardware/model limit intersection is empty')
        return lo, hi


class Coupling:
    def __init__(self, stiffness=(0.,)*5, damping=(0.,)*5,
                 torque_limit=(0.,)*5, slew=(1.,)*5, fade_s=.1):
        self.k, self.b = vector(stiffness, 5), vector(damping, 5)
        self.limits, self.slew = vector(torque_limit, 5), vector(slew, 5)
        if any(x < 0 for xs in (self.k, self.b, self.limits, self.slew) for x in xs):
            raise ValueError('coupling parameters must be nonnegative')
        if not math.isfinite(fade_s) or fade_s <= 0:
            raise ValueError('fade duration must be positive')
        self.fade_s = fade_s
        self.output = [0.]*5
        self.limited = False
        self._fade_initial = None
        self._fade_elapsed = 0.

    def step(self, target, actual, master_velocity, dt, enabled):
        dt = clamp(float(dt), 0., .1)
        desired = [0.]*5
        self.limited = False
        if enabled:
            qref, q, velocity = vector(target), vector(actual), vector(master_velocity)
            for i in range(5):
                desired[SOURCE[i]] -= DIRECTION[i] * self.k[i] * (qref[i]-q[i])
            desired = [x-self.b[i]*velocity[i] for i, x in enumerate(desired)]
            self._fade_initial = None
            self._fade_elapsed = 0.
            for i in range(5):
                limited = clamp(desired[i], -self.limits[i], self.limits[i])
                self.output[i] += clamp(limited-self.output[i], -self.slew[i]*dt, self.slew[i]*dt)
                self.limited |= abs(self.output[i]-desired[i]) > 1e-9
        else:
            # Deadline-bounded fade, independent of the configured normal slew limit.
            if self._fade_initial is None:
                self._fade_initial = list(self.output)
            self._fade_elapsed += dt
            fraction = max(0., 1.-self._fade_elapsed/self.fade_s)
            self.output = [x*fraction for x in self._fade_initial]
        return tuple(self.output)


def source_age(stamp_s, wall_s, validity_s=.1):
    age = float(wall_s)-float(stamp_s)
    if not math.isfinite(age) or age < -.02 or age > validity_s:
        raise ValueError('expired sample or clocks not synchronized')
    return max(0., age)
