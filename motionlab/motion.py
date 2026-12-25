"""Point-to-point motion profiles, the sampling that turns them into commands, and the servo that
follows them. Everything here is closed form: the segment times come from the limits, not from a
search, and the profiles are evaluated analytically rather than integrated step by step.

Units are SI throughout: metres, seconds, radians where an angle is meant.
"""
import math


class Trapezoid:
    """Acceleration-limited profile: accelerate at `a_max`, cruise, decelerate.

    `jerk` is zero inside a segment and infinite at the four joints, which is what makes this the
    limit of the jerk-limited profile as the jerk limit is raised.
    """

    def __init__(self, distance, v_max, a_max):
        if distance <= 0:
            raise ValueError("distance must be positive")
        if v_max <= 0 or a_max <= 0:
            raise ValueError("limits must be positive")
        self.distance = distance
        self.v_max = v_max
        self.a_max = a_max
        d_crit = v_max * v_max / a_max          # distance needed to reach v_max and stop again
        if distance >= d_crit:
            self.v_peak = v_max
            self.t_acc = v_max / a_max
            self.t_cruise = (distance - d_crit) / v_max
        else:
            self.v_peak = math.sqrt(distance * a_max)
            self.t_acc = self.v_peak / a_max
            self.t_cruise = 0.0
        self.duration = 2 * self.t_acc + self.t_cruise

    @property
    def cruises(self):
        return self.t_cruise > 0.0

    @property
    def a_peak(self):
        return self.a_max

    def at(self, t):
        """(position, velocity, acceleration, jerk) at time `t`."""
        d, a = self.distance, self.a_max
        if t <= 0.0:
            return 0.0, 0.0, 0.0, 0.0
        if t >= self.duration:
            return d, 0.0, 0.0, 0.0
        if t < self.t_acc:
            return 0.5 * a * t * t, a * t, a, 0.0
        if t < self.t_acc + self.t_cruise:
            s = 0.5 * a * self.t_acc ** 2 + self.v_peak * (t - self.t_acc)
            return s, self.v_peak, 0.0, 0.0
        r = self.duration - t
        return d - 0.5 * a * r * r, a * r, -a, 0.0


class SCurve:
    """Jerk-limited profile: a list of constant-jerk segments, evaluated exactly.

    Built by `s_curve`; the segments are `(duration, jerk)` and the initial state of each is worked
    out once, so `at()` is a walk over at most seven of them.
    """

    def __init__(self, distance, v_peak, a_peak, j_max, segments):
        self.distance = distance
        self.v_peak = v_peak
        self.a_peak = a_peak
        self.j_max = j_max
        self.segments = []
        s = v = a = 0.0
        for duration, jerk in segments:
            if duration <= 0.0:
                continue
            self.segments.append((duration, jerk, s, v, a))
            s += v * duration + 0.5 * a * duration ** 2 + jerk * duration ** 3 / 6.0
            v += a * duration + 0.5 * jerk * duration ** 2
            a += jerk * duration
        self.duration = sum(seg[0] for seg in self.segments)
        self.final = (s, v, a)

    @property
    def cruises(self):
        return any(seg[1] == 0.0 and seg[4] == 0.0 and seg[3] > 0.0 for seg in self.segments)

    def at(self, t):
        if t <= 0.0:
            return 0.0, 0.0, 0.0, 0.0
        if t >= self.duration:
            return self.distance, 0.0, 0.0, 0.0
        for duration, jerk, s0, v0, a0 in self.segments:
            if t < duration:
                return (s0 + v0 * t + 0.5 * a0 * t * t + jerk * t ** 3 / 6.0,
                        v0 + a0 * t + 0.5 * jerk * t * t,
                        a0 + jerk * t,
                        jerk)
            t -= duration
        return self.distance, 0.0, 0.0, 0.0


def _accel_phase(v_peak, a_max, j_max):
    """Time and distance to accelerate from rest to `v_peak`, ending at zero acceleration.

    Two cases, and which one applies is decided by the velocity, not by a tolerance: below
    `a_max^2/j_max` the acceleration limit is never reached, so the phase is a jerk-up/jerk-down
    triangle of duration `2 sqrt(v_peak/j_max)`.
    """
    if v_peak <= 0.0:
        return 0.0, 0.0, 0.0
    if v_peak >= a_max * a_max / j_max:
        ta = a_max / j_max
        tc = v_peak / a_max - ta
        s = j_max * ta ** 3 + 1.5 * j_max * ta * ta * tc + 0.5 * j_max * ta * tc * tc
        return ta, tc, s
    ta = math.sqrt(v_peak / j_max)
    return ta, 0.0, j_max * ta ** 3


def s_curve(distance, v_max, a_max, j_max):
    """Jerk-limited profile for `distance` under all three limits, in closed form.

    The peak velocity is the only unknown. It is `v_max` when the move is long enough to cruise;
    otherwise it comes from a closed-form root of the distance equation, in one of two shapes:
    a triangular acceleration phase (`2 s_a = d` with `s_a = v_peak^{3/2}/sqrt(j_max)`) or a
    saturated one (a quadratic in the constant-acceleration time).
    """
    if distance <= 0:
        raise ValueError("distance must be positive")
    if min(v_max, a_max, j_max) <= 0:
        raise ValueError("limits must be positive")
    A, J = a_max, j_max
    ta, tc, sa = _accel_phase(v_max, A, J)
    remaining = distance - 2 * sa
    if remaining >= 0.0:                       # the speed limit is reached and held
        return _build(distance, v_max, A, J, ta, tc, remaining / v_max)
    d_triangle = 2 * J * (A / J) ** 3              # both phases triangular, acceleration limit unused
    if distance <= d_triangle:
        v_peak = (distance * math.sqrt(J) / 2.0) ** (2.0 / 3.0)
        ta, tc, sa = _accel_phase(v_peak, A, J)
        return _build(distance, v_peak, J * ta, J, ta, 0.0, 0.0)
    ta = A / J
    tc = (-3 * J * ta * ta + math.sqrt(J * J * ta ** 4 + 4 * J * ta * distance)) / (2 * J * ta)
    v_peak = A * (ta + tc)
    return _build(distance, v_peak, A, J, ta, tc, 0.0)


def _build(distance, v_peak, a_peak, j_max, ta, tc, t_cruise):
    J = j_max
    segments = [(ta, J), (tc, 0.0), (ta, -J)]
    if t_cruise > 0.0:
        segments.append((t_cruise, 0.0))
    segments += [(ta, -J), (tc, 0.0), (ta, J)]
    return SCurve(distance, v_peak, a_peak, j_max, segments)


def sample(profile, dt):
    """The command stream a servo at period `dt` sees, and what it costs.

    Returns a dict: the number of samples, the endpoint the sampled velocities integrate to, and the
    error against the true distance. The sampled position is the exact profile at each instant; the
    error is the trapezoidal integration of the sampled velocity, which is what a drive that only
    sees velocity commands actually accumulates.
    """
    if dt <= 0:
        raise ValueError("sample period must be positive")
    n = int(math.ceil(profile.duration / dt))
    zoh = trap = 0.0
    t = 0.0
    prev = profile.at(0.0)[1]
    for _ in range(n):
        step = min(dt, profile.duration - t)
        v0 = profile.at(t)[1]
        v1 = profile.at(t + step)[1]
        zoh += v0 * step                       # the drive holds the command it was given
        trap += 0.5 * (v0 + v1) * step         # a ramped command inside the period
        prev = v1
        t += step
    d = profile.distance
    return {"samples": n, "zoh": zoh, "trap": trap,
            "zoh_error": zoh - d, "trap_error": trap - d,
            "zoh_relative": abs(zoh - d) / d, "trap_relative": abs(trap - d) / d}


def velocity_estimate_error(resolution, dt):
    """Worst-case velocity a one-count position difference can fake over one sample period."""
    if dt <= 0 or resolution <= 0:
        raise ValueError("resolution and period must be positive")
    return resolution / dt


def servo_track(profile, tau, kp, ff=0.0, dt=1e-5, command_period=None):
    """Simulate a velocity-command servo following `profile`.

    The plant is `tau * x'' + x' = u`: a first-order lag on velocity, which is the shape a real
    drive presents to a position loop. The controller is `u = ff * v_ref + kp * (r - x)`, where `r`
    and `v_ref` are the profile's own position and velocity. `ff = 0` is pure proportional control,
    `ff = 1` is exact velocity feedforward.

    `command_period` is the period the controller sees a new reference at: the profile is read at the
    last multiple of it, so a drive updated every millisecond follows a staircase, not the curve. The
    sim step `dt` should be much shorter than `command_period` so the loop itself is resolved.

    Returns a list of (t, r, x, e, v_ref, a_ref) samples at the sim step.
    """
    if dt <= 0:
        raise ValueError("sim step must be positive")
    if kp <= 0 or tau <= 0:
        raise ValueError("gains must be positive")

    def reference(t):
        when = t if command_period is None else math.floor(t / command_period) * command_period
        r, v_ref, a_ref, _ = profile.at(when)
        return r, v_ref, a_ref

    def deriv(t, x, xd):
        r, v_ref, _ = reference(t)
        u = ff * v_ref + kp * (r - x)
        return xd, (u - xd) / tau

    out = []
    x = xd = 0.0
    t = 0.0
    n = int(math.ceil(profile.duration / dt))
    for _ in range(n + 1):
        r_held, v_ref, a_ref = reference(t)
        r_true = profile.at(t)[0]
        out.append((t, r_true, x, r_true - x, v_ref, a_ref))
        k1 = deriv(t, x, xd)
        k2 = deriv(t + dt / 2, x + dt / 2 * k1[0], xd + dt / 2 * k1[1])
        k3 = deriv(t + dt / 2, x + dt / 2 * k2[0], xd + dt / 2 * k2[1])
        k4 = deriv(t + dt, x + dt * k3[0], xd + dt * k3[1])
        x += dt / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0])
        xd += dt / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
        t += dt
    return out


def cruise_error(v, kp, ff):
    """Steady-state following error at constant velocity, from `tau x'' + x' = ff v + kp e`.

    With the acceleration at zero the lag drops out and the error is `v (1 - ff) / kp` exactly.
    """
    return v * (1.0 - ff) / kp


def ramp_error(tau, a_ref, v_ref, kp, ff):
    """The exact particular solution of the error ODE on a constant-acceleration segment.

    `tau e'' + e' + kp e = tau a_ref + (1 - ff) v_ref`, so with `e` linear in time the particular
    solution is `[tau a_ref + (1 - ff)(v_ref - a_ref / kp)] / kp`. The transient decays with the
    homogeneous roots, so this is where the error sits once the loop has settled.
    """
    return (tau * a_ref + (1.0 - ff) * (v_ref - a_ref / kp)) / kp
