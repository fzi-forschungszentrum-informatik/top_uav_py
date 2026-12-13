"""Headless demo for top_uav_py (TOP-UAV, IROS 2023).

1. Plans the README / main.py example with the three planner versions
   ('sota' lower bound, 'basic' TOP-UAV, 'improved' TOP-UAV++) and checks the
   durations against the values asserted in tests.py.
2. Samples the basic/improved trajectories and checks the boundary conditions
   and the Euclidean velocity/acceleration limits; reports (without failing)
   where the 'sota' lower-bound trajectory actually ends.
3. Plans a batch of random start/end states with basic and improved and checks
   that every trajectory is valid and that improved is never slower than basic.
4. Saves a 3-D plot of the example (like main.py) to $DEMO_OUTPUT_DIR or a
   temporary directory.

Prints "[demo] RESULT: PASS" or "[demo] RESULT: FAIL" and exits with 0 or 1.
"""
import math
import os
import random
import sys
import tempfile
import time

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from trajectory_generation.TrajectoryPlanner import TrajectoryPlanner  # noqa: E402

V_MAX = float(os.environ.get("DEMO_V_MAX", "4"))
A_MAX = float(os.environ.get("DEMO_A_MAX", "1"))
N_RANDOM = int(os.environ.get("DEMO_N_RANDOM", "200"))
SEED = int(os.environ.get("DEMO_SEED", "0"))
DT = 0.001

# Example from main.py / tests.py
START = dict(p=(0.1, 2.0, 4.3), v=(0.1, -1.9, -0.4))
END = dict(p=(3.6, 0.4, 2.6), v=(0.1, -1.8, 0.6))
EXPECTED = {"sota": 4.5901, "basic": 11.8872, "improved": 7.5704}


def plan(planner, start, end):
    (pxs, pys, pzs), (vxs, vys, vzs) = start["p"], start["v"]
    (pxe, pye, pze), (vxe, vye, vze) = end["p"], end["v"]
    return planner.plan(pxs, pys, pzs, pxe, pye, pze, vxs, vys, vzs, vxe, vye, vze)


def sample(traj, dt=DT):
    """Return t, p (N x 3), v (N x 3), a (N x 3)."""
    t, px, vx, ax, py, vy, ay, pz, vz, az = traj.get_traj(dt, 1)
    p = np.column_stack([px, py, pz])
    v = np.column_stack([vx, vy, vz])
    a = np.column_stack([ax, ay, az])
    return np.asarray(t), p, v, a


def check_traj(traj, start, end, v_max, a_max, dt=DT):
    """Check limits and boundary conditions; return (ok, metrics dict)."""
    _, p, v, a = sample(traj, dt)
    v_norm = np.linalg.norm(v, axis=1).max()
    a_norm = np.linalg.norm(a, axis=1).max()
    start_err = max(np.abs(p[0] - start["p"]).max(), np.abs(v[0] - start["v"]).max())
    # the sampler stops at the last dt step before t_opt: allow a few steps of motion
    tol_p = 3 * dt * (v_max + 1e-9)
    tol_v = 3 * dt * (a_max + 1e-9)
    end_p_err = np.abs(p[-1] - end["p"]).max()
    end_v_err = np.abs(v[-1] - end["v"]).max()
    ok = (v_norm <= v_max * (1 + 1e-6) and a_norm <= a_max * (1 + 1e-6)
          and start_err < 1e-6 and end_p_err <= tol_p and end_v_err <= tol_v)
    return ok, dict(v_norm=v_norm, a_norm=a_norm, start_err=start_err,
                    end_p_err=end_p_err, end_v_err=end_v_err)


def random_state(rng, v_comp):
    p = tuple(rng.uniform(-10, 10) for _ in range(3))
    v = tuple(rng.uniform(-v_comp, v_comp) for _ in range(3))
    return dict(p=p, v=v)


def main():
    out_dir = os.environ.get("DEMO_OUTPUT_DIR") or tempfile.mkdtemp(prefix="top_uav_demo_")
    os.makedirs(out_dir, exist_ok=True)
    failures = []

    print(f"[demo] v_max={V_MAX} m/s, a_max={A_MAX} m/s^2")
    print("[demo] --- 1) main.py example: start p=%s v=%s, end p=%s v=%s"
          % (START["p"], START["v"], END["p"], END["v"]))
    trajs = {}
    for version in ("sota", "basic", "improved"):
        planner = TrajectoryPlanner(V_MAX, A_MAX, version)
        t0 = time.perf_counter()
        traj = plan(planner, START, END)
        dt_ms = (time.perf_counter() - t0) * 1e3
        dur = traj.get_optimal_trajectory_duration()
        trajs[version] = traj
        exp = EXPECTED[version] if (V_MAX, A_MAX) == (4.0, 1.0) else None
        match = exp is None or round(dur * 10000) / 10000 == exp
        print(f"[demo] {version:8s} duration = {dur:.4f} s (expected {exp}) "
              f"planning time = {dt_ms:.2f} ms -> {'OK' if match else 'MISMATCH'}")
        if not match:
            failures.append(f"{version} duration {dur} != {exp}")

    print("[demo] --- 2) trajectory checks (dt = %g s)" % DT)
    for version in ("basic", "improved"):
        ok, m = check_traj(trajs[version], START, END, V_MAX, A_MAX)
        print(f"[demo] {version:8s} max|v|={m['v_norm']:.4f} (<= {V_MAX}) max|a|={m['a_norm']:.4f} "
              f"(<= {A_MAX}) end pos err={m['end_p_err']:.2e} m end vel err={m['end_v_err']:.2e} m/s "
              f"-> {'OK' if ok else 'FAIL'}")
        if not ok:
            failures.append(f"{version} example trajectory check failed: {m}")

    # 'sota' only returns the per-axis lower bound t_LB (no synchronization);
    # get_traj then fits a cvxpy MPC per axis in that time (dt 0.05 as in main.py).
    _, p, v, _ = sample(trajs["sota"], 0.05)
    print(f"[demo] sota     (info) MPC trajectory in t_LB ends at p={np.round(p[-1], 3).tolist()} "
          f"v={np.round(v[-1], 3).tolist()}: end pos err={np.abs(p[-1] - END['p']).max():.3f} m, "
          f"end vel err={np.abs(v[-1] - END['v']).max():.3f} m/s (the unsynchronized lower bound "
          f"is not reachable here)")

    print(f"[demo] --- 3) {N_RANDOM} random boundary-value problems (seed {SEED})")
    rng = random.Random(SEED)  # nosec B311 - seeded test-problem sampling, not security
    basic = TrajectoryPlanner(V_MAX, A_MAX, "basic")
    improved = TrajectoryPlanner(V_MAX, A_MAX, "improved")
    v_comp = V_MAX / math.sqrt(3)  # every start/end velocity is admissible for 'basic'
    durs_b, durs_i, n_bad = [], [], 0
    t_plan = {"basic": 0.0, "improved": 0.0}
    for k in range(N_RANDOM):
        s, e = random_state(rng, v_comp), random_state(rng, v_comp)
        t0 = time.perf_counter()
        tb = plan(basic, s, e)
        t1 = time.perf_counter()
        ti = plan(improved, s, e)
        t2 = time.perf_counter()
        t_plan["basic"] += t1 - t0
        t_plan["improved"] += t2 - t1
        db, di = tb.get_optimal_trajectory_duration(), ti.get_optimal_trajectory_duration()
        okb, mb = check_traj(tb, s, e, V_MAX, A_MAX, dt=0.005)
        oki, mi = check_traj(ti, s, e, V_MAX, A_MAX, dt=0.005)
        if not (okb and oki and di <= db + 1e-9):
            n_bad += 1
            if n_bad <= 5:
                print(f"[demo]   case {k}: basic {db:.4f} ok={okb} {mb}; improved {di:.4f} ok={oki} {mi}")
        durs_b.append(db)
        durs_i.append(di)
    durs_b, durs_i = np.array(durs_b), np.array(durs_i)
    gain = (durs_b - durs_i) / durs_b * 100
    print(f"[demo] mean duration basic = {durs_b.mean():.3f} s, improved = {durs_i.mean():.3f} s, "
          f"mean reduction = {gain.mean():.2f} % (max {gain.max():.2f} %), "
          f"improved faster in {(gain > 1e-6).sum()}/{N_RANDOM} cases")
    print(f"[demo] mean planning time basic = {t_plan['basic'] / N_RANDOM * 1e3:.2f} ms, "
          f"improved = {t_plan['improved'] / N_RANDOM * 1e3:.2f} ms")
    print(f"[demo] invalid trajectories or improved slower than basic: {n_bad}/{N_RANDOM}")
    if n_bad:
        failures.append(f"{n_bad} random cases failed")

    print("[demo] --- 4) plot")
    ax = plt.figure(figsize=(8, 7)).add_subplot(projection="3d")
    for version, color in (("sota", "g"), ("basic", "b"), ("improved", "r")):
        dt = 0.05 if version == "sota" else 0.01
        _, p, _, _ = sample(trajs[version], dt)
        ax.plot(p[:, 0], p[:, 1], p[:, 2], color=color,
                label=f"{version} ({trajs[version].get_optimal_trajectory_duration():.2f} s)")
    ax.set_xlabel("x in m")
    ax.set_ylabel("y in m")
    ax.set_zlabel("z in m")
    ax.legend()
    png = os.path.join(out_dir, "top_uav_example.png")
    plt.savefig(png, dpi=100)
    print(f"[demo] saved {png}")

    for f in failures:
        print(f"[demo] failure: {f}")
    print(f"[demo] RESULT: {'PASS' if not failures else 'FAIL'}")
    return 0 if not failures else 1


if __name__ == "__main__":
    sys.exit(main())
