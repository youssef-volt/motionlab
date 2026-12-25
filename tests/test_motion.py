"""The controls the profiles and the servo have to pass before any of their numbers mean anything.

Every check here is either a closed form written out by hand or a degenerate case whose answer is
known without the model. A check that the model cannot fail is not in this file.
"""
import math

from motionlab import motion as M

V, A, J = 0.25, 2.0, 50.0


def test_a_long_move_takes_the_closed_form():
    p = M.Trapezoid(0.30, V, A)
    assert p.cruises
    assert abs(p.duration - (0.30 / V + V / A)) < 1e-12, p.duration


def test_a_short_move_turns_over_at_the_acceleration_limit():
    p = M.Trapezoid(0.01, V, A)
    assert not p.cruises
    assert abs(p.v_peak - math.sqrt(0.01 * A)) < 1e-12, p.v_peak
    assert abs(p.duration - 2 * math.sqrt(0.01 / A)) < 1e-12, p.duration


def test_the_trapezoid_ends_at_the_target_with_no_speed_left():
    for d in (0.001, 0.01, 0.05, 0.3, 5.0):
        p = M.Trapezoid(d, V, A)
        s, v, a, _ = p.at(p.duration)
        assert abs(s - d) < 1e-12 and abs(v) < 1e-12 and abs(a) < 1e-12, (d, s, v, a)


def test_the_jerk_limited_profile_ends_where_it_should():
    for d in (0.001, 0.01, 0.05, 0.3, 5.0):
        p = M.s_curve(d, V, A, J)
        s, v, a = p.final
        assert abs(s - d) < 1e-12, (d, s)
        assert abs(v) < 1e-12 and abs(a) < 1e-12, (d, v, a)


def test_no_profile_exceeds_the_limits_it_was_given():
    for d in (0.001, 0.01, 0.05, 0.3, 5.0):
        for p in (M.Trapezoid(d, V, A), M.s_curve(d, V, A, J)):
            for k in range(2001):
                _, v, a, j = p.at(p.duration * k / 2000.0)
                assert abs(v) <= V * (1 + 1e-9) + 1e-12, (d, v)
                assert abs(a) <= A * (1 + 1e-9) + 1e-12, (d, a)
                assert abs(j) <= J * (1 + 1e-9) + 1e-12, (d, j)


def test_the_jerk_limited_time_comes_back_to_the_accel_limited_one():
    """Raise the jerk limit far enough and the two profiles are the same answer."""
    for d in (0.01, 0.05, 0.3):
        t_trap = M.Trapezoid(d, V, A).duration
        t_high = M.s_curve(d, V, A, 1e7).duration
        assert t_high > t_trap, (d, t_high, t_trap)
        assert t_high - t_trap < 1e-5 * t_trap, (d, t_high - t_trap)
        #: and every finite jerk limit is slower, never faster
        for j in (10.0, 50.0, 1000.0, 1e5):
            assert M.s_curve(d, V, A, j).duration >= t_high - 1e-12, (d, j)


def test_a_move_too_short_for_the_acceleration_limit_has_a_triangular_ramp():
    p = M.s_curve(0.001, V, A, J)
    assert len(p.segments) == 4, len(p.segments)
    ta = math.sqrt(p.v_peak / J)
    assert abs(p.a_peak - J * ta) < 1e-12 and p.a_peak < A, (p.a_peak, A)


def test_the_distance_equation_is_solved_not_searched():
    """The saturated case with no cruise: the peak speed has to satisfy 2 s_a = d exactly."""
    d = 0.01
    p = M.s_curve(d, V, A, J)
    assert len(p.segments) == 6, len(p.segments)
    ta, tc = A / J, p.v_peak / A - A / J
    s_a = J * ta ** 3 + 1.5 * J * ta * ta * tc + 0.5 * J * ta * tc * tc
    assert abs(2 * s_a - d) < 1e-12, (2 * s_a, d)


def test_a_move_that_cannot_be_made_is_refused():
    for call in (lambda: M.Trapezoid(0.0, V, A), lambda: M.Trapezoid(-1.0, V, A),
                 lambda: M.Trapezoid(0.1, 0.0, A), lambda: M.s_curve(0.1, V, 0.0, J),
                 lambda: M.s_curve(0.1, V, A, -1.0), lambda: M.sample(M.Trapezoid(0.1, V, A), 0.0)):
        try:
            call()
        except ValueError:
            continue
        raise AssertionError("an impossible move must be refused")


def test_the_held_command_cancels_when_the_period_divides_the_move():
    """A move that starts and ends at rest: the left-hand rule's first-order error cancels."""
    p = M.s_curve(0.30, V, A, J)                 # 1.365 s, an exact multiple of both periods
    for dt in (0.001, 0.0005):
        s = M.sample(p, dt)
        assert abs(s["zoh_error"]) < 1e-12, (dt, s["zoh_error"])
        assert abs(s["trap_error"]) < 1e-12, (dt, s["trap_error"])
    coarse = M.sample(p, 0.008)                  # does not divide it: the last period is partial
    assert 0 < abs(coarse["zoh_error"]) < 2e-6, coarse["zoh_error"]


def test_the_sample_count_is_what_the_period_asks_for():
    p = M.s_curve(0.30, V, A, J)
    for dt in (0.001, 0.004):
        assert M.sample(p, dt)["samples"] == math.ceil(p.duration / dt)


def test_the_encoder_speed_error_is_one_count_over_the_period():
    assert abs(M.velocity_estimate_error(1.25e-6, 0.001) - 1.25e-3) < 1e-15


def test_exact_feedforward_leaves_nothing_at_cruise():
    p = M.s_curve(0.30, V, A, J)
    track = M.servo_track(p, tau=0.005, kp=50.0, ff=1.0, dt=2e-5)
    cruise = [row for row in track if row[5] == 0.0 and row[4] > 0.0]
    late = cruise[int(0.9 * len(cruise)):]
    assert max(abs(row[3]) for row in late) < 1e-6, max(abs(row[3]) for row in late)


def test_the_cruise_error_is_the_closed_form_and_scales_with_the_gain():
    p = M.s_curve(0.30, V, A, J)
    errors = {}
    for kp in (20.0, 100.0):
        track = M.servo_track(p, tau=0.005, kp=kp, ff=0.0, dt=2e-5)
        cruise = [row for row in track if row[5] == 0.0 and row[4] > 0.0]
        errors[kp] = cruise[int(0.95 * len(cruise))][3]
        assert abs(errors[kp] - V / kp) < 1e-3 * (V / kp), (kp, errors[kp], V / kp)
    assert abs(errors[20.0] / errors[100.0] - 5.0) < 0.01, errors


def test_the_update_period_adds_half_a_period_of_lag():
    p = M.s_curve(0.30, V, A, J)

    def mean_cruise_error(period):
        track = M.servo_track(p, tau=0.005, kp=50.0, ff=0.0, dt=2e-5, command_period=period)
        cruise = [row for row in track if row[5] == 0.0 and row[4] > 0.0]
        window = cruise[int(0.4 * len(cruise)):int(0.9 * len(cruise))]
        return sum(row[3] for row in window) / len(window)

    slow, fast = mean_cruise_error(0.002), mean_cruise_error(0.0001)
    added = slow - fast
    assert abs(added - V * (0.002 - 0.0001) / 2.0) < 0.05 * (V * 0.002 / 2.0), added


def test_the_ramp_error_is_the_particular_solution():
    p = M.s_curve(0.30, V, 0.2, 20.0)
    track = M.servo_track(p, tau=0.005, kp=20.0, ff=0.0, dt=2e-5)
    t_mid = p.segments[0][0] + 0.5 * p.segments[1][0]
    at = [row for row in track if abs(row[0] - t_mid) < 1e-5][0]
    closed = M.ramp_error(0.005, at[5], at[4], 20.0, 0.0)
    assert abs(at[3] - closed) < 0.01 * abs(closed), (at[3], closed)


def test_a_negative_gain_or_a_zero_lag_is_refused():
    p = M.s_curve(0.05, V, A, J)
    for kwargs in ({"tau": 0.0, "kp": 20.0}, {"tau": 0.005, "kp": 0.0},
                   {"tau": -0.005, "kp": 20.0}):
        try:
            M.servo_track(p, **kwargs)
        except ValueError:
            continue
        raise AssertionError(f"a loop with {kwargs} must be refused")
