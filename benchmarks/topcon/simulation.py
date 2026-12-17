"""Independent fixture and MPU6050 acquisition model for the host benchmark."""

from dataclasses import dataclass, fields
import math
import random

LABEL = "SIMULATED — NOT EXPERIMENTAL TOPCON GM-55 DATA"
STANDARD = (
    (0, 0), (.30, 0), (-.30, 0), (0, .30), (0, -.30), (1, 0), (-1, 0),
    (0, 1), (0, -1), (.20, .20), (.20, -.20), (-.20, .20), (-.20, -.20),
)
CUSTOM = ((1.472, 0), (0, .715), (1.472, .715))
BASELINE = (.40, -.25)
FULL_RANGE = ((90, 0), (135, -45), (179.75, 0), (-179.75, 0), (180, 0),
              (35, 89), (0, 90), (-35, -89), (0, -90), (0, 0))
SCENARIOS = ("ideal", "static", "dynamic", "temperature", "vibration", "full_range")
FACES = ("cal+x", "cal-x", "cal+y", "cal-y", "cal+z", "cal-z")
PHASES = dict(zip((*FACES, "gyro", "baseline"), range(1, 9)))
STATUS = {"offline": 0, "starting": 1, "i2c_error": 2, "missing": 3,
          "accel_saturated": 4, "valid": 5, "gyro_saturated": 6}
SCORED = {"measure", "event", "stress"}
NAN = math.nan


@dataclass(frozen=True)
class Profile:
    accel_noise_g: float = .001
    gyro_noise_dps: float = .045
    accel_offset_g: tuple = (.008, -.005, .011)
    accel_gain: tuple = (1.006, .995, 1.004)
    accel_cross_axis: float = .0006
    gyro_bias_dps: tuple = (.34, -.21, .12)
    gyro_drift_dps_per_s: tuple = (.00012, -.00007, .00004)
    accel_temp_g_per_c: tuple = (.00014, -.00010, .00007)
    gyro_temp_dps_per_c: tuple = (.018, -.013, .009)
    accel_lsb_per_g: float = 16384
    gyro_lsb_per_dps: float = 131
    vibration_g: float = .025
    vibration_hz: float = 12
    external_linear_g: tuple = (.035, -.014, .012)
    jitter_us: int = 1000
    missing_probability: float = .002
    temperature_rise_c: float = 15
    temperature_seconds: float = 120


def load_profile(overrides, interval_us):
    if not isinstance(overrides, dict):
        raise ValueError("Profile must be a JSON object")
    defaults = Profile()
    values = {field.name: getattr(defaults, field.name) for field in fields(defaults)}
    unknown = overrides.keys() - values.keys()
    if unknown:
        raise ValueError(f"Unknown profile settings: {', '.join(sorted(unknown))}")
    for name, value in overrides.items():
        if isinstance(values[name], tuple):
            if not isinstance(value, (list, tuple)) or len(value) != 3:
                raise ValueError(f"{name} requires three numbers")
            values[name] = tuple(float(v) for v in value)
            if not all(math.isfinite(v) for v in values[name]):
                raise ValueError(f"{name} must be finite")
        else:
            values[name] = float(value)
            if not math.isfinite(values[name]) or values[name] < 0:
                raise ValueError(f"{name} must be finite and non-negative")
    if min(values["accel_gain"]) <= 0:
        raise ValueError("accel_gain must be positive")
    jitter = values["jitter_us"]
    if int(jitter) != jitter or jitter >= interval_us / 2:
        raise ValueError("jitter_us must be an integer less than half a sample period")
    values["jitter_us"] = int(jitter)
    if values["missing_probability"] >= 1 or values["temperature_seconds"] < 1:
        raise ValueError("Require missing_probability < 1 and temperature_seconds >= 1")
    if 2 * values["vibration_hz"] >= 1e6 / interval_us:
        raise ValueError("vibration_hz must be below the nominal Nyquist frequency")
    return Profile(**values)


def wrap(angle):
    return math.remainder(angle, 360)


def gravity(pose):
    roll, pitch = map(math.radians, pose)
    return -math.sin(pitch), math.sin(roll) * math.cos(pitch), math.cos(roll) * math.cos(pitch)


def angles(pose):
    x, y, z = gravity(pose)
    horizontal = math.hypot(y, z)
    roll = math.degrees(math.atan2(y, z)) if horizontal > 1e-12 else NAN
    return roll, math.degrees(math.atan2(-x, horizontal)), math.degrees(math.atan2(math.hypot(x, y), z))


def relative(origin, pose):
    a, b = gravity(origin), gravity(pose)
    cross = (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
    start, finish = angles(origin), angles(pose)
    z = math.degrees(math.atan2(math.hypot(*cross), math.fsum(x * y for x, y in zip(a, b))))
    return wrap(finish[0] - start[0]), finish[1] - start[1], z


def to_sensor(structural, mounting):
    sensor = [0.0] * 3
    for value, axis in zip(structural, mounting):
        sensor[abs(axis) - 1] = value if axis > 0 else -value
    return sensor


@dataclass(frozen=True, slots=True)
class Reading:
    phase: str
    dataset: str
    posture: str
    sequence: int
    time_us: int
    status: str
    raw: tuple
    reference: tuple | None = None
    truth: tuple | None = None

    @property
    def runner_phase(self):
        return PHASES.get(self.phase, 10 if self.phase == "event" else 9)


def quantized(value, sensitivity):
    if not sensitivity:
        return value, False
    counts = max(-32768, min(32767, round(value * sensitivity)))
    return counts / sensitivity, abs(counts) >= 32760


def sense(direction, rotation, temperature, elapsed, profile, rng, accel_extra=(0, 0, 0), ideal=False):
    if ideal:
        return "valid", (*direction, *rotation, temperature)
    dtemp = temperature - 25.0
    a = tuple(direction[i] + accel_extra[i] for i in range(3))
    accel = tuple(a[i] * profile.accel_gain[i] + profile.accel_offset_g[i]
                  + profile.accel_cross_axis * a[(i + 1) % 3]
                  + dtemp * profile.accel_temp_g_per_c[i] + rng.gauss(0, profile.accel_noise_g)
                  for i in range(3))
    gyro = tuple(rotation[i] + profile.gyro_bias_dps[i] + elapsed * profile.gyro_drift_dps_per_s[i]
                 + dtemp * profile.gyro_temp_dps_per_c[i] + rng.gauss(0, profile.gyro_noise_dps)
                 for i in range(3))
    aq = [quantized(v, profile.accel_lsb_per_g) for v in accel]
    gq = [quantized(v, profile.gyro_lsb_per_dps) for v in gyro]
    status = ("accel_saturated" if any(hit for _, hit in aq) else
              "gyro_saturated" if any(hit for _, hit in gq) else "valid")
    return status, (*(v for v, _ in aq + gq), temperature)


def trajectory(start, end, elapsed, duration):
    """Raised-cosine roll and pitch trajectory at fixed yaw, with body-frame gyro."""
    fraction = max(0.0, min(1.0, elapsed / duration))
    angle = math.pi * fraction
    progress = (1 - math.cos(angle)) / 2
    speed = math.pi * math.sin(angle) / (2 * duration)
    dx = wrap(end[0] - start[0])
    dy = end[1] - start[1]
    x = start[0] + progress * dx
    y = start[1] + progress * dy
    roll = math.radians(x)
    return (x, y), (dx * speed, dy * speed * math.cos(roll), -dy * speed * math.sin(roll))


class Session:
    def __init__(self, config, profile, scenario, seed, reference_sd):
        self.dt = config["interval_us"] / 1e6
        self.interval_us = config["interval_us"]
        self.mounting = config["mounting"]
        self.profile = profile
        self.scenario = scenario
        self.reference_sd = reference_sd
        self.fixture_rng = random.Random(f"{seed}:fixture")
        self.validation_rng = random.Random(f"{seed}:sensor")
        self.reference_rng = random.Random(f"{seed}:reference")
        self.jitter_rng = random.Random(f"{seed}:clock")
        self.clean = scenario in {"ideal", "full_range"}
        self.sequence = 0
        self.validation_start_us = 0

    def frames(self, duration):
        return round(duration / self.dt)

    def reference(self, pose):
        return tuple(a + self.reference_rng.gauss(0, self.reference_sd) for a in pose) if self.reference_sd else pose

    def row(self, phase, dataset, posture, pose, rate=(0, 0, 0), reference=None, temp=25,
            sensor_direction=None, fixture=False, jitter=0, extra=(0, 0, 0)):
        self.sequence += 1
        now = self.sequence * self.interval_us + jitter
        elapsed = max(0, (now - self.validation_start_us) / 1e6) if self.validation_start_us and not fixture else 0
        direction = (sensor_direction if sensor_direction is not None else
                     to_sensor(gravity(pose), self.mounting))
        rng = self.fixture_rng if fixture else self.validation_rng
        status, raw = sense(direction, to_sensor(rate, self.mounting), temp, elapsed, self.profile, rng,
                            to_sensor(extra, self.mounting), self.clean)
        if not (fixture or self.clean) and rng.random() < self.profile.missing_probability:
            status, raw = "missing", (NAN,) * 6 + (temp,)
        return Reading(phase, dataset, posture, self.sequence, now, status, raw, reference, pose)

    def clock_jitter(self):
        bound = self.profile.jitter_us
        return 0 if self.clean else self.jitter_rng.randint(-bound, bound)

    def prepare(self, config):
        for index, face in enumerate(FACES):
            direction = tuple((-1 if index % 2 else 1) if i == index // 2 else 0 for i in range(3))
            for _ in range(250):
                yield self.row(face, "fixture", face, None, sensor_direction=direction, fixture=True)
        for _ in range(config["gyro_samples"] + self.frames(1)):
            yield self.row("gyro", "fixture", "bias", BASELINE, fixture=True)
        baseline_ref = self.reference(BASELINE)
        baseline_duration = max(8, config["baseline_timeout_ms"] / 1000 + 1)
        for _ in range(self.frames(baseline_duration)):
            # The independent fixture holds this pose throughout the production capture.
            yield self.row("baseline", "fixture", "origin", BASELINE, reference=baseline_ref)
        self.validation_start_us = (self.sequence + 1) * self.interval_us

    def postures(self, poses, start=BASELINE):
        for dataset, name, end in poses:
            delta = max(abs(wrap(end[0] - start[0])), abs(end[1] - start[1]))
            count = self.frames(max(1.5, delta / 60))
            duration = count * self.dt
            for i in range(count):
                jitter = self.clock_jitter()
                pose, rate = trajectory(start, end, i * self.dt + jitter / 1e6, duration)
                yield self.row("transition", dataset, name, pose, rate, jitter=jitter)
            sample_ref = self.reference(end)
            for i in range(self.frames(7)):
                phase = "settle" if i < self.frames(5) else "measure"
                yield self.row(phase, dataset, name, end, reference=sample_ref, jitter=self.clock_jitter())
            start = end

    def event(self):
        end = (BASELINE[0] + .5, BASELINE[1])
        duration = .20
        reference_error = (self.reference((0, 0)))
        for i in range(self.frames(5)):
            jitter = self.clock_jitter()
            t = i * self.dt + jitter / 1e6
            pose, rate = trajectory(BASELINE, end, t, duration)
            ref = tuple(a + b for a, b in zip(pose, reference_error))
            extra = self.profile.external_linear_g if 0 <= t < duration else (0, 0, 0)
            yield self.row("event", "stress", "step_0.5", pose, rate, ref, jitter=jitter, extra=extra)

    def stress(self):
        temperature = self.scenario == "temperature"
        duration = self.profile.temperature_seconds if temperature else 12
        pose = (1.472, .715)
        for row in self.postures([("stress", "fixture", pose)]):
            if row.phase == "measure":
                yield Reading("settle", row.dataset, row.posture, row.sequence,
                              row.time_us, row.status, row.raw, row.reference, row.truth)
            else:
                yield row
        reference = self.reference(pose)
        count = self.frames(duration)
        for i in range(count):
            jitter = self.clock_jitter()
            temp = 25 + self.profile.temperature_rise_c * i / max(1, count - 1) if temperature else 25
            t = i * self.dt + jitter / 1e6
            a = self.profile.vibration_g * math.sin(2 * math.pi * self.profile.vibration_hz * t)
            extra = (0, 0, 0) if temperature else (a, -.4 * a, .15 * a)
            yield self.row("stress", "stress", self.scenario, pose, reference=reference,
                           temp=temp, jitter=jitter, extra=extra)


def simulate(config, profile, scenario, seed, reference_sd, custom=CUSTOM):
    session = Session(config, profile, scenario, seed, reference_sd)
    yield from session.prepare(config)
    if scenario in {"ideal", "static"}:
        poses = [("standard", f"P{i:02}", pose) for i, pose in enumerate(STANDARD, 1)]
        poses += [("custom", f"C{i:02}", pose) for i, pose in enumerate(custom, 1)]
        yield from session.postures(poses)
    elif scenario == "full_range":
        yield from session.postures([("stress", f"W{i:02}", pose) for i, pose in enumerate(FULL_RANGE, 1)])
    elif scenario == "dynamic":
        yield from session.event()
    else:
        yield from session.stress()
