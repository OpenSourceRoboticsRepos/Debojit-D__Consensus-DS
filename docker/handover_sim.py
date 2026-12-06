#!/usr/bin/env python3
"""Headless kinematic simulation of the paper's dual-arm transfer phase.

The repository ships no simulator: its experiments ran on a real dual-arm
humanoid (two Addverb Heal arms) through ROS 1. This script drives the
*unmodified* hardware controller `DualDSSyncController._run_ds_move`
(scripts/hardware_combined/ACSF_humanoidv2.py) by stubbing ROS/PyKDL and
replacing `DLSVelocityCommander` with an ideal Cartesian "robot":

  * the commanded 6-D twist (from the real ds_callback_B / ds_callback_A) is
    clipped exactly like combined_dls_ik.compute_dls_ik (0.10 m/s, 0.25 rad/s)
    and integrated at 100 Hz (perfect DLS tracking, no joint limits);
  * termination is the real run() logic (3 mm / 0.005 rad, sync_mode waits for
    the partner when tau_ci_pos == tau_ci_ori == 1);
  * both arm "threads" are stepped in lock-step (B then A) for determinism.

Scenarios (per demo D1 box / D2 bottle, coupled tau=1 vs ablation tau=0):
  nominal   no disturbance
  slow      arm A only executes 40 % of the commanded velocity
  push      arm A is pushed 6 cm back toward its start at t=1.5 s and held 1 s
  hold      arm B is blocked (zero velocity) for t in [1, 3] s
  obstacle  nominal + the paper's spherical obstacle (D1: A r=0.08, D2: B r=0.065)
Metrics: arrival time of each arm (first time within 3 mm / 0.005 rad),
arrival mismatch |tA - tB|, max progress mismatch |alpha_B - alpha_A|,
final position/orientation errors, min obstacle clearance.
"""
import argparse
import csv
import json
import os
import sys
import types
from pathlib import Path

import numpy as np

ROOT = Path(os.environ.get("CDS_ROOT", Path(__file__).resolve().parents[1]))
HW = ROOT / "scripts" / "hardware_combined"
DT = 0.01
T_MAX = 40.0


# --------------------------------------------------------------------------
# ROS / PyKDL stand-ins
# --------------------------------------------------------------------------
def _module(name, **attrs):
    m = types.ModuleType(name)
    for k, v in attrs.items():
        setattr(m, k, v)
    sys.modules[name] = m
    return m


class _Time:
    @staticmethod
    def now():
        class T:
            def to_nsec(self):
                return 0
        return T()


_module("rospy", init_node=lambda *a, **k: None, on_shutdown=lambda f: None,
        loginfo=lambda *a, **k: None, logwarn=lambda *a, **k: None,
        logerr=lambda *a, **k: None, Time=_Time)


class _Vec:
    def __init__(self, x=0, y=0, z=0, w=1):
        self.x, self.y, self.z, self.w = x, y, z, w


class PoseStamped:
    def __init__(self, pos=(0, 0, 0), quat=(0, 0, 0, 1)):
        self.pose = types.SimpleNamespace(position=_Vec(*pos), orientation=_Vec(*quat))


_module("geometry_msgs")
_module("geometry_msgs.msg", PoseStamped=PoseStamped, Pose=object)
_module("PyKDL", Rotation=types.SimpleNamespace(Quaternion=lambda *q: tuple(q)))


def qmul(a, b):
    x1, y1, z1, w1 = a
    x2, y2, z2, w2 = b
    return np.array([w1*x2 + x1*w2 + y1*z2 - z1*y2,
                     w1*y2 - x1*z2 + y1*w2 + z1*x2,
                     w1*z2 + x1*y2 - y1*x2 + z1*w2,
                     w1*w2 - x1*x2 - y1*y2 - z1*z2])


def qconj(q):
    return np.array([-q[0], -q[1], -q[2], q[3]])


def quaternion_log_error(q_target, q_current):
    """Same as combined_dls_ik.quaternion_log_error."""
    q_err = qmul(q_target, qconj(q_current))
    if q_err[3] < 0:
        q_err = -q_err
    angle = 2 * np.arccos(np.clip(q_err[3], -1.0, 1.0))
    if abs(angle) < 1e-6:
        return np.zeros(3)
    return angle * q_err[:3] / np.sin(angle / 2.0)


def qexp(w, dt):
    th = np.linalg.norm(w) * dt
    if th < 1e-12:
        return np.array([0, 0, 0, 1.0])
    a = w / np.linalg.norm(w)
    return np.concatenate([a * np.sin(th / 2), [np.cos(th / 2)]])


class World:
    """Shared simulation clock and disturbance model."""
    def __init__(self, scenario):
        self.scenario = scenario
        self.t = 0.0
        self.movers = []
        self.log = []


WORLD = None


class FakeCommander:
    """Kinematic replacement of combined_dls_ik.DLSVelocityCommander."""
    def __init__(self, robot_id, base_link, tip_link, joint_names, target_pos, target_quat,
                 joint_state_topic, velocity_command_topic, urdf_param, ee_pose_topic=None,
                 custom_ds=None, max_cartesian_vel=0.05, max_angular_vel=0.05, **kw):
        self.robot_id = robot_id
        self.custom_ds = custom_ds
        self.max_cartesian_vel = max_cartesian_vel
        self.max_angular_vel = max_angular_vel
        self.target_pos = np.array(target_pos, float)
        tq = np.array(target_quat, float)
        self.target_quat = tq / np.linalg.norm(tq)
        self.pos_thresh, self.ori_thresh = 0.003, 0.005
        self.sync_mode = False
        self.partner = None
        self.current_pose = None
        self.done = False
        self.t_arrive = None
        self.start_pos = None
        WORLD.movers.append(self)

    def publish_zero_velocity(self):
        pass

    def errors(self):
        pe = np.linalg.norm(self.current_pose["position"] - self.target_pos)
        oe = np.linalg.norm(quaternion_log_error(self.target_quat, self.current_pose["orientation"]))
        return pe, oe

    def has_converged(self):
        pe, oe = self.errors()
        return pe < self.pos_thresh and oe < self.ori_thresh

    def run(self):  # never called directly; the World steps the movers
        raise RuntimeError

    # one iteration of combined_dls_ik.run() up to the published command
    def step_command(self):
        conv = self.has_converged()
        if conv and self.t_arrive is None:
            self.t_arrive = WORLD.t
        if conv and self.sync_mode:
            if self.partner is None or self.partner.has_converged():
                self.done = True
                return None
        elif conv:
            self.done = True
            return None
        twist = self.custom_ds(self.current_pose["position"])
        v, w = np.array(twist[:3]), np.array(twist[3:])
        if np.linalg.norm(v) > self.max_cartesian_vel:
            v = v / np.linalg.norm(v) * self.max_cartesian_vel
        if np.linalg.norm(w) > self.max_angular_vel:
            w = w / np.linalg.norm(w) * self.max_angular_vel
        return v, w

    def integrate(self, cmd):
        s = WORLD.scenario
        arm = "A" if self.robot_id.endswith("A") else "B"
        v, w = cmd
        scale = 1.0
        if s == "slow" and arm == "A":
            scale = 0.4
        if s == "hold" and arm == "B" and 1.0 <= WORLD.t < 3.0:
            scale = 0.0
        if s == "push" and arm == "A" and 1.5 <= WORLD.t < 2.5:
            scale = 0.0
        p = self.current_pose["position"] + scale * v * DT
        q = qmul(qexp(scale * w, DT), self.current_pose["orientation"])
        q = q / np.linalg.norm(q)
        self.current_pose = {"position": p, "rotation": None, "orientation": q}

    def push(self, dist):
        p = self.current_pose["position"]
        d = self.start_pos - p
        if np.linalg.norm(d) > 1e-9:
            d = d / np.linalg.norm(d)
            self.current_pose["position"] = p + dist * d


class FakeThread:
    def __init__(self, target=None, **kw):
        self.target = target
        self.daemon = False

    def start(self):
        pass

    def join(self):
        if WORLD.movers and not getattr(WORLD, "ran", False):
            WORLD.ran = True
            simulate()


def simulate():
    B, A = WORLD.movers[-2], WORLD.movers[-1]  # created B first, then A
    for m in (B, A):
        m.start_pos = m.current_pose["position"].copy()
    pushed = False
    while WORLD.t < T_MAX:
        if WORLD.scenario == "push" and not pushed and WORLD.t >= 1.5:
            A.push(0.06)
            pushed = True
        cmds = {}
        for m in (B, A):
            if not m.done:
                cmds[m.robot_id] = m.step_command()
        for m in (B, A):
            c = cmds.get(m.robot_id)
            if c is not None:
                m.integrate(c)
        WORLD.log.append({
            "t": WORLD.t,
            **{f"{k}_{m.robot_id[-1]}": val for m in (B, A)
               for k, val in zip(("x", "y", "z"), m.current_pose["position"])},
            "pe_B": B.errors()[0], "pe_A": A.errors()[0],
            "oe_B": B.errors()[1], "oe_A": A.errors()[1],
        })
        WORLD.t += DT
        if A.done and B.done:
            break


_module("combined_dls_ik", DLSVelocityCommander=FakeCommander)

sys.path.insert(0, str(HW))
import ACSF_humanoidv2 as H  # noqa: E402  (the unmodified hardware controller)

H.threading = types.SimpleNamespace(Thread=FakeThread)


# --------------------------------------------------------------------------
# Experiment definitions (poses from the repository's scripts / README)
# --------------------------------------------------------------------------
def nq(q):
    q = np.array(q, float)
    return q / np.linalg.norm(q)


DEMOS = {
    # D1 box: transfer phase of 10CA-ACSFHF_IntelDemo.py. B starts at the
    # pick pose (asyncB); A's start (home) is not in the repo, the README
    # example start is used.
    "D1_box": dict(
        startB=([-0.312, -0.410, -0.165], nq([0.983, 0.174, -0.019, 0.048])),
        startA=([0.40, -0.30, 0.05], nq([0.01, 1.00, -0.05, 0.05])),
        goalB=([0.01547402142864479, -0.4345139865940525, 0.1920545004791129],
               nq([0.7492614813189474, -0.055049081108463634, 0.657410269587378, 0.05821141401736859])),
        goalA=([0.05193951920674292, -0.4096054722273143, 0.23004140097459114],
               nq([0.03716871494867866, -0.6820904359029062, -0.06536269582600773, 0.7273918076753438])),
        obsB=([-0.0065, 0.325691002100132, 0.21], 0.0),
        obsA=([0.3094306185016577, -0.45500344861848346, 0.08240409990427864], 0.08),
    ),
    # D2 bottle: transfer phase of 10CA-ACSFHF_BottleDemo.py. A's start is
    # not in the repo; its retreat pose (asyncA2) is used as home.
    "D2_bottle": dict(
        startB=([-0.14311953343797795, -0.364967954013958, -0.051004834387535364],
                nq([0.695365930549121, 0.23184077036931872, 0.2145931784931002, 0.6454965898983079])),
        startA=([0.4782324584316119, -0.3230089383990502, 0.02463185391394355],
                nq([0.7211317940686703, -0.0024573795831886996, 0.057214975333591045, 0.690426928404782])),
        goalB=([0.051987104416052116, -0.40291754527613144, 0.11281310884664458],
               nq([0.6195860909024673, 0.3352486401734228, 0.3033218488036453, 0.6416519938879712])),
        goalA=([0.028301893209033313, -0.2740282029428048, 0.1241546289722065],
               nq([0.5537686920719244, -0.4740056033393452, -0.4570331925108138, 0.5096857704774856])),
        obsB=([-0.22311953343797795, -0.404967954013958, -0.061004834387535364], 0.065),
        obsA=([0.26358284770494866, -0.32317266424257875, 0.045383798388479114], 0.0),
    ),
}
SCENARIOS = ["nominal", "slow", "push", "hold", "obstacle", "onpath"]


def obstacle_for(demo, scenario):
    """(centerB, rB), (centerA, rA) for a scenario. 'onpath' (synthetic, not in
    the paper) puts a 5 cm sphere 1 cm off the middle of arm A's straight path."""
    d = DEMOS[demo]
    if scenario == "obstacle":
        return d["obsB"], d["obsA"]
    if scenario == "onpath":
        a, b = np.array(d["startA"][0]), np.array(d["goalA"][0])
        c = 0.5 * (a + b) + np.array([0.0, 0.0, -0.01])
        return (d["obsB"][0], 0.0), (list(c), 0.05)
    return (d["obsB"][0], 0.0), (d["obsA"][0], 0.0)


def run_one(demo, scenario, tau):
    global WORLD
    WORLD = World(scenario)
    d = DEMOS[demo]
    obsB, obsA = obstacle_for(demo, scenario)
    ctrl = H.DualDSSyncController("sim", obsB[0], obsB[1], obsA[0], obsA[1], log_scalars=False)
    ctrl._run_ds_move(
        startB=PoseStamped(*d["startB"]), startA=PoseStamped(*d["startA"]),
        goalB_pos=np.array(d["goalB"][0]), goalB_quat=d["goalB"][1],
        goalA_pos=np.array(d["goalA"][0]), goalA_quat=d["goalA"][1],
        tau_ci_pos=tau, tau_ci_ori=tau)
    B, A = WORLD.movers[-2], WORLD.movers[-1]
    log = WORLD.log
    # progress along each arm's start->goal line (Eq. 10, measured from true start)
    def alpha(arm, row):
        x1 = np.array(d["start" + arm][0]); x2 = np.array(d["goal" + arm][0])
        x = np.array([row[f"x_{arm}"], row[f"y_{arm}"], row[f"z_{arm}"]])
        return float(np.dot(x2 - x, x2 - x1) / np.dot(x2 - x1, x2 - x1))
    prog = np.array([[alpha("B", r), alpha("A", r)] for r in log])
    clear = {}
    for arm, (c, r) in (("B", obsB), ("A", obsA)):
        if r > 0:
            P = np.array([[row[f"x_{arm}"], row[f"y_{arm}"], row[f"z_{arm}"]] for row in log])
            clear[arm] = float(np.min(np.linalg.norm(P - np.array(c), axis=1)) - r)
    tB, tA = B.t_arrive, A.t_arrive
    res = dict(demo=demo, scenario=scenario, tau=tau,
               tB=tB, tA=tA,
               mismatch=(abs(tA - tB) if tA is not None and tB is not None else None),
               success=bool(tA is not None and tB is not None),
               t_end=WORLD.t,
               max_prog_mismatch=float(np.max(np.abs(prog[:, 0] - prog[:, 1]))),
               mean_prog_mismatch=float(np.mean(np.abs(prog[:, 0] - prog[:, 1]))),
               final_pe_B=log[-1]["pe_B"], final_pe_A=log[-1]["pe_A"],
               final_oe_B=log[-1]["oe_B"], final_oe_A=log[-1]["oe_A"],
               min_clearance=clear)
    return res, log, prog


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="/out")
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    results = []
    fig, axes = plt.subplots(len(DEMOS), len(SCENARIOS), figsize=(4 * len(SCENARIOS), 3.2 * len(DEMOS)),
                             sharey=True)
    for i, demo in enumerate(DEMOS):
        for j, sc in enumerate(SCENARIOS):
            ax = axes[i, j]
            for tau, ls in ((1.0, "-"), (0.0, "--")):
                res, log, prog = run_one(demo, sc, tau)
                results.append(res)
                t = [r["t"] for r in log]
                with open(out / f"{demo}_{sc}_tau{int(tau)}.csv", "w", newline="") as f:
                    w = csv.DictWriter(f, fieldnames=log[0].keys())
                    w.writeheader(); w.writerows(log)
                lab = "coupled" if tau else "no coupling"
                ax.plot(t, prog[:, 0], "C0" + ls, label=f"B {lab}")
                ax.plot(t, prog[:, 1], "C3" + ls, label=f"A {lab}")
                for tt, c in ((res["tB"], "C0"), (res["tA"], "C3")):
                    if tt is not None:
                        ax.axvline(tt, color=c, ls=ls, lw=0.6)
            ax.set_title(f"{demo} / {sc}")
            ax.set_xlabel("t [s]")
            if j == 0:
                ax.set_ylabel("position progress alpha (1=start, 0=goal)")
    axes[0, 0].legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(out / "progress.png", dpi=110)

    # obstacle clearance over time (with modulation vs. same obstacle, no modulation path)
    fig2, ax2 = plt.subplots(1, len(DEMOS), figsize=(11, 4))
    for i, demo in enumerate(DEMOS):
        for sc, col in (("obstacle", "C2"), ("onpath", "C4")):
            (cB, rB), (cA, rA) = obstacle_for(demo, sc)
            arm, cen, rad = ("A", cA, rA) if rA > 0 else ("B", cB, rB)
            for tau, ls in ((1.0, "-"), (0.0, "--")):
                for run_sc, lw, suffix in ((sc, 1.6, "modulated"), ("nominal", 0.8, "no modulation")):
                    _, log, _ = run_one(demo, run_sc, tau)
                    P = np.array([[r[f"x_{arm}"], r[f"y_{arm}"], r[f"z_{arm}"]] for r in log])
                    cl = np.linalg.norm(P - np.array(cen), axis=1) - rad
                    ax2[i].plot([r["t"] for r in log], cl * 1000, color=col if lw > 1 else "0.6", ls=ls, lw=lw,
                                label=f"{sc} arm {arm} tau={int(tau)} {suffix}")
        ax2[i].axhline(0, color="k", lw=0.8)
        ax2[i].set_title(f"{demo}: obstacle clearance"); ax2[i].set_xlabel("t [s]")
        ax2[i].set_ylabel("distance to sphere surface [mm]")
    ax2[0].legend(fontsize=6)
    fig2.tight_layout()
    fig2.savefig(out / "obstacle_paths.png", dpi=110)

    with open(out / "results.json", "w") as f:
        json.dump(results, f, indent=1)

    def fmt(x, n=2):
        return "-" if x is None else f"{x:.{n}f}"
    print(f"{'demo':10s} {'scenario':9s} {'tau':>3s} {'tB[s]':>6s} {'tA[s]':>6s} {'|tA-tB|':>7s} "
          f"{'maxdα':>6s} {'meandα':>6s} {'peB[mm]':>7s} {'peA[mm]':>7s} {'clear[mm]':>9s} ok")
    for r in results:
        cl = ",".join(f"{k}:{v*1000:.1f}" for k, v in r["min_clearance"].items()) or "-"
        print(f"{r['demo']:10s} {r['scenario']:9s} {int(r['tau']):3d} {fmt(r['tB']):>6s} {fmt(r['tA']):>6s} "
              f"{fmt(r['mismatch']):>7s} {r['max_prog_mismatch']:6.3f} {r['mean_prog_mismatch']:6.3f} "
              f"{r['final_pe_B']*1000:7.2f} {r['final_pe_A']*1000:7.2f} {cl:>9s} {'Y' if r['success'] else 'N'}")

    # verdict
    ok = True
    coupled = [r for r in results if r["tau"] == 1.0]
    abl = {(r["demo"], r["scenario"]): r for r in results if r["tau"] == 0.0}
    n_succ = sum(r["success"] for r in coupled)
    print(f"[sim] coupled runs converged: {n_succ}/{len(coupled)}; "
          f"ablation runs converged: {sum(r['success'] for r in abl.values())}/{len(abl)}")
    if n_succ != len(coupled):
        ok = False
    better = 0
    for r in coupled:
        b = abl[(r["demo"], r["scenario"])]
        if r["mismatch"] is not None and b["mismatch"] is not None and r["mismatch"] < b["mismatch"]:
            better += 1
    print(f"[sim] coupled arrival mismatch smaller than ablation in {better}/{len(coupled)} cases")
    mm_c = np.mean([r["mismatch"] for r in coupled if r["mismatch"] is not None])
    mm_a = np.mean([r["mismatch"] for r in abl.values() if r["mismatch"] is not None])
    print(f"[sim] mean arrival mismatch: coupled {mm_c:.2f} s, no coupling {mm_a:.2f} s")
    for r in coupled:
        for k, v in r["min_clearance"].items():
            print(f"[sim] {r['demo']} {r['scenario']} arm {k}: min obstacle clearance {v*1000:.1f} mm")
            if v <= 0:
                ok = False
    if better < len(coupled) // 2 + 1:
        ok = False
    print(f"[sim] outputs in {out}: progress.png obstacle_paths.png results.json *.csv")
    print("[sim] RESULT:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
