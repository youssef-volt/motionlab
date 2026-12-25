"""The numbers in the README, generated from the model so the two cannot disagree.

Every section below owns one block of README.md between a MOTIONLAB:BEGIN and a MOTIONLAB:END
marker. `sections()` is the single registry of them: the generator writes what it lists, and the
check refuses a README block that no section owns, so a section that silently writes nothing cannot
pass.
"""
import sys

from motionlab import motion as M

#: the limits of the worked axis: a 5 mm ball screw on a 3000 rpm servo, so 250 mm/s at the screw
V_MAX, A_MAX, J_MAX = 0.25, 2.0, 50.0
#: the three moves: a long one that cruises, a short one that still reaches full speed, and a very
#: short one that never does
MOVES = [0.30, 0.05, 0.01]
#: one encoder count on that axis: 1000 lines, four counts a line, 5 mm a turn
COUNT_M = 0.005 / 4000


def _table(headers, rows, align=None):
    align = align or ["---"] * len(headers)
    out = ["| " + " | ".join(headers) + " |", "| " + " | ".join(align) + " |"]
    for r in rows:
        out.append("| " + " | ".join(str(c) for c in r) + " |")
    return "\n".join(out)


def _trap_time(d, v, a):
    """The accel-limited move time, written out rather than read back from the profile."""
    return d / v + v / a if d >= v * v / a else 2.0 * (d / a) ** 0.5


def section_trapezoid():
    """The acceleration-limited profile: two closed forms, and which one a move falls into."""
    rows = []
    for d in MOVES:
        p = M.Trapezoid(d, V_MAX, A_MAX)
        rows.append([f"{d * 1000:.0f}", f"{p.v_peak * 1000:.1f}",
                     f"{p.duration * 1000:.1f}", f"{_trap_time(d, V_MAX, A_MAX) * 1000:.1f}",
                     f"{abs(p.duration - _trap_time(d, V_MAX, A_MAX)) * 1e9:.2f}",
                     "yes" if p.cruises else "**no**"])
    cruise_ms = (MOVES[1] - V_MAX ** 2 / A_MAX) / V_MAX * 1000
    return (_table(["move, mm", "peak speed, mm/s", "time, ms", "closed form, ms",
                    "difference, ns", "cruises"], rows, ["---:"] * 5 + [":---:"])
            + "\n\nA move long enough to reach the speed limit takes `d/v + v/a`; a shorter one "
              "never gets there, turns over at `sqrt(d a)`, and takes `2 sqrt(d/a)`. The two forms "
              "meet at `d = v^2/a`, which is "
              f"{V_MAX ** 2 / A_MAX * 1000:.1f} mm on this axis. The 50 mm row sits just above that "
              f"boundary, so its cruise is only {cruise_ms:.0f} ms and most of the move is ramp; the "
              "10 mm row is below it and never reaches the speed limit at all. The difference column "
              "is the code against the written-out form, not the code against itself.")


def section_scurve():
    """The same three moves with a jerk limit: what the limit costs."""
    rows = []
    for d in MOVES:
        s = M.s_curve(d, V_MAX, A_MAX, J_MAX)
        t = M.Trapezoid(d, V_MAX, A_MAX)
        rows.append([f"{d * 1000:.0f}", f"{s.v_peak * 1000:.1f}", f"{s.a_peak:.2f}",
                     f"{s.duration * 1000:.1f}", len(s.segments),
                     f"{t.duration * 1000:.1f}", f"{(s.duration - t.duration) * 1000:+.1f}",
                     f"{100 * (s.duration / t.duration - 1):.1f}%"])
    return (_table(["move, mm", "peak speed, mm/s", "peak accel, m/s²", "time, ms", "segments",
                    "accel-limited, ms", "cost, ms", "cost"], rows,
                   ["---:"] * 5 + ["---:", "---:", "---:"])
            + "\n\nThe jerk limit costs time at both ends of the move, and the short move pays for "
              "it twice over: it never reaches the speed limit either. The segment count is the "
              "shape of the answer - seven when there is a cruise, six when the speed limit is "
              "missed but the acceleration limit is reached, four when neither is.")


def section_jerk():
    """Where the jerk limit stops being the binding constraint, swept rather than asserted."""
    d = 0.30
    t_trap = M.Trapezoid(d, V_MAX, A_MAX).duration
    rows = []
    for j in (5.0, 10.0, 16.0, 20.0, 30.0, 50.0, 100.0, 300.0, 1000.0, 1e4, 1e5):
        s = M.s_curve(d, V_MAX, A_MAX, j)
        rows.append([f"{j:g}", f"{s.v_peak * 1000:.1f}", f"{s.a_peak:.3f}",
                     f"{s.duration * 1000:.3f}", f"{(s.duration - t_trap) * 1e6:.1f}"])
    j_threshold = A_MAX * A_MAX / V_MAX
    return (_table(["jerk limit, m/s³", "peak speed, mm/s", "peak accel, m/s²", "time, ms",
                    "over accel-limited, µs"], rows, ["---:"] * 5)
            + f"\n\nTwo limits bind in turn. Below `a^2/v` = {j_threshold:g} m/s³ the acceleration "
              "limit is never reached and the profile is a triangle in jerk; above it the "
              "acceleration limit binds and only the ends of the ramp are rounded. The last row is "
              f"{(M.s_curve(d, V_MAX, A_MAX, 1e5).duration - t_trap) * 1e6:.1f} µs over the "
              "acceleration-limited time and falling as `1/j`, which is the check that the two "
              "profiles are the same family: raise the jerk limit and the jerk-limited answer has "
              "to come back to the accel-limited one. Nothing here is a design number: a real "
              "machine sits somewhere on this table, and which row it sits on is a question about "
              "its drive, not about this model.")


def section_sampling():
    """What the update period costs: a held reference is a delayed reference."""
    p = M.s_curve(0.30, V_MAX, A_MAX, J_MAX)
    kp = 50.0
    rows = []
    for period in (0.0001, 0.00025, 0.0005, 0.001, 0.002, 0.004, 0.008):
        track = M.servo_track(p, tau=0.005, kp=kp, ff=0.0, dt=2e-5, command_period=period)
        cruise = [row for row in track if row[5] == 0.0 and row[4] > 0.0]
        settled = cruise[int(0.4 * len(cruise)):int(0.9 * len(cruise))]
        mean = sum(r[3] for r in settled) / len(settled)
        closed = M.cruise_error(V_MAX, kp, 0.0) + V_MAX * period / 2.0
        rows.append([f"{period * 1e3:.2f}", f"{mean * 1e6:.1f}", f"{closed * 1e6:.1f}",
                     f"{(mean - closed) * 1e6:+.1f}", f"{COUNT_M / period * 1000:.2f}"])
    return (_table(["update period, ms", "mean error in cruise, µm", "closed form, µm",
                    "difference, µm", "one count reads as, mm/s"], rows, ["---:"] * 5)
            + "\n\nThe controller only sees a new reference every update period, so the reference it "
              "follows is a staircase and the staircase lags the curve by half a period on average. "
              "That is the second term in the closed form, `v (1 - ff) / Kp + v T / 2`, and it is not "
              "a small correction: at 1 ms it adds 125 µm to the 5 mm the gain alone would leave, "
              "and at 8 ms it is a millimetre. The loop is the same in every row - Kp, tau and the "
              "simulation step are fixed - so the whole movement in the first column is the update "
              "period, and the last column is the price of getting the update period down: one "
              "encoder count over a shorter period is a larger velocity, so a fast update buys "
              "tracking accuracy with speed noise.\n\nA move that starts and ends at rest has one "
              "mercy: the end-point error of a sampled velocity nearly cancels, because the left-hand rule's first-order term goes as the velocity at the two ends and both are zero. What survives is set by whether the update period divides the move time at all - when it does, the end-point error is zero to the last digit of a double, and when it does not, the partial last period leaves a residue of a couple of micrometres. `motionlab.motion.sample` computes both rules and the suite holds both of those, which is why the design number here is the error in cruise, not the error at the end.")


def section_following():
    """Following error: the closed form, the simulation, and the one gain that makes it zero."""
    p = M.s_curve(0.30, V_MAX, A_MAX, J_MAX)
    tau = 0.005
    rows = []
    for kp in (10.0, 20.0, 50.0, 100.0):
        for ff in (0.0, 0.5, 0.9, 1.0):
            track = M.servo_track(p, tau=tau, kp=kp, ff=ff, dt=2e-5)
            cruise = [row for row in track if row[5] == 0.0 and row[4] > 0.0]
            mid = cruise[int(0.95 * len(cruise))]
            closed = M.cruise_error(mid[4], kp, ff)
            rows.append([f"{kp:.0f}", f"{ff:.1f}", f"{closed * 1e6:+.2f}", f"{mid[3] * 1e6:+.2f}",
                         f"{abs(closed - mid[3]) * 1e9:.1f}"])
    #: the ramp: a long acceleration so the loop has settled before the sample is taken
    ramp = M.s_curve(0.30, V_MAX, 0.2, 20.0)
    track = M.servo_track(ramp, tau=tau, kp=20.0, ff=0.0, dt=2e-5)
    t_mid = ramp.segments[0][0] + 0.5 * ramp.segments[1][0]
    at = [row for row in track if abs(row[0] - t_mid) < 1e-5][0]
    ramp_closed = M.ramp_error(tau, at[5], at[4], 20.0, 0.0)
    return (_table(["Kp, 1/s", "feedforward", "closed form, µm", "simulated, µm",
                    "difference, nm"], rows, ["---:"] * 5)
            + "\n\nAt constant velocity the lag of the plant drops out of the error equation and "
              "`e = v (1 - ff) / Kp` exactly, so the simulated column has to land on the closed form "
              "to the nanometre - and at `ff = 1` it has to land on zero, whatever the gain. That "
              "last column is the control the whole table rests on: exact velocity feedforward "
              "leaves nothing for the proportional term to do at cruise, and a table without that "
              "row would pass just as well if the model were wrong in a way that scaled with Kp.\n\n"
              "On the ramp the error is not constant and the closed form is the particular solution "
              f"of the error equation, `[tau a + (1 - ff)(v - a/Kp)]/Kp`: with tau = 5 ms, a = "
              f"{at[5]:.3f} m/s² and Kp = 20 1/s it predicts {ramp_closed * 1e6:+.1f} µm where the "
              f"simulation sits at {at[3] * 1e6:+.1f} µm at 90% of the way up the ramp, the "
              "difference being the part of the transient still decaying. Kp from 10 to 100 1/s is "
              "the range a real position loop runs at - below 10 the axis rings, above 100 the "
              "sample rate and the resonance decide - so every row here is a machine someone has.")


SECTIONS = [
    ("trapezoid", "The acceleration-limited profile", section_trapezoid),
    ("scurve", "The same moves with a jerk limit", section_scurve),
    ("jerk", "Where the jerk limit stops binding", section_jerk),
    ("sampling", "What the servo actually sees", section_sampling),
    ("following", "The error that follows the profile", section_following),
]


def sections():
    return [s[0] for s in SECTIONS]


def render():
    """Every block's full text, heading included, so the heading cannot drift from its table."""
    return {name: f"### {title}\n\n{body()}" for name, title, body in SECTIONS}


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if not argv or argv[0] != "render":
        print(__doc__.strip().splitlines()[0])
        print("\nusage: python3 -m motionlab.bench render")
        return 0
    for name, text in render().items():
        print(f"<!-- MOTIONLAB:BEGIN {name} -->")
        print(text)
        print(f"<!-- MOTIONLAB:END {name} -->\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
