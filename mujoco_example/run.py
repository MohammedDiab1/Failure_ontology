#!/usr/bin/env python
"""UR5e + Robotiq 2F-85 pick attempts in MuJoCo, interpreted with the failure ontology.

Each scenario asks the robot to grasp a box and lift it by 15 cm.  Failures are
detected from simulation data (IK residual, contacts, object and finger state)
and then looked up in failure_ontology/owl/failure_geom.owl.

    python mujoco_example/run.py                    # headless self-check
    python mujoco_example/run.py --record out.mp4   # also write a video
    mjpython mujoco_example/run.py --view           # interactive viewer (macOS)
"""
import argparse
import json
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np
from robot_descriptions import robotiq_2f85_mj_description, ur5e_mj_description
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ontology import FailureOntology  # noqa: E402

HERE = Path(__file__).resolve().parent
MAP = json.loads((HERE / "symptom_map.json").read_text())

# UR5e "home" keyframe of MuJoCo Menagerie: gripper pointing straight down
HOME = np.array([-1.5708, -1.5708, 1.5708, -1.5708, -1.5708, 0.0])
ARM_JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
              "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
NARM = len(ARM_JOINTS)
GRIPPER = "gripper_"                 # name prefix of the attached 2F-85
TCP_OFFSET = 0.15                    # flange to pad centre along the tool axis [m]
BOX_XY = (-0.134, 0.55)              # default box position, below the home pose
BOX_HALF = (0.02, 0.02, 0.03)        # target box half sizes [m]
GRASP_Z = 0.035                      # pad centre height at grasp [m]
LIFT = 0.15                          # commanded lift [m]
LIFT_OK = 0.10                       # object rise that counts as lifted [m]
FINGER_OPEN, FINGER_CLOSED = 0.0, 255.0
N_IK_SEEDS = 24


# --------------------------------------------------------------------------
# Scenarios
# --------------------------------------------------------------------------
@dataclass
class Scenario:
    name: str
    text: str
    target_xy: tuple = BOX_XY
    belief_offset: tuple = (0.0, 0.0)   # error of the commanded grasp pose [m]
    slippery: bool = False
    obstacle: str = None                # None, "fixed" or "movable"
    expected: tuple = (None, None)      # (symptom class, diagnosis class)


SCENARIOS = [
    Scenario("nominal_pick", "box in reach, nothing in the way"),
    Scenario("target_out_of_reach", "box 1.10 m from the base",
             target_xy=(BOX_XY[0], 1.10),
             expected=("ReachabilityFailure", "NoIK")),
    Scenario("fixed_wall_at_grasp", "fixed wall 1 cm beside the box",
             obstacle="fixed",
             expected=("ReachabilityFailure", "CollisionWithFixedObject")),
    Scenario("loose_block_at_grasp", "free block 1 cm beside the box",
             obstacle="movable",
             expected=("ReachabilityFailure", "CollisionWithMovableObject")),
    Scenario("slippery_box", "box with near-zero friction, 0.5 kg",
             slippery=True,
             expected=("ObjectLost", None)),
    Scenario("grasp_pose_offset", "commanded grasp pose 6 cm off the box",
             belief_offset=(0.0, 0.06),
             expected=("ConfigurationNotReached", None)),
]


# --------------------------------------------------------------------------
# Model
# --------------------------------------------------------------------------
def build_model(sc):
    """UR5e with the 2F-85 attached to its flange site, plus the scene."""
    spec = mujoco.MjSpec.from_file(ur5e_mj_description.MJCF_PATH)
    gripper = mujoco.MjSpec.from_file(robotiq_2f85_mj_description.MJCF_PATH)
    for key in list(spec.keys):
        spec.delete(key)
    for light in list(spec.lights):
        spec.delete(light)
    # contact settings the 2F-85 model is tuned for
    spec.option.cone = gripper.option.cone
    spec.option.impratio = gripper.option.impratio
    flange = spec.site("attachment_site")
    spec.attach(gripper, site=flange, prefix=GRIPPER)
    spec.body("wrist_3_link").add_site(
        name="tcp", pos=flange.pos + np.array([0, TCP_OFFSET, 0]), quat=flange.quat)

    world = spec.worldbody
    world.add_light(pos=[0, 0.5, 2.5], dir=[0, 0, -1], diffuse=[0.9, 0.9, 0.9])
    world.add_light(pos=[-1.5, -1.0, 1.5], dir=[1, 1, -1], diffuse=[0.4, 0.4, 0.4])
    world.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE,
                   size=[2, 2, 0.05], rgba=[0.80, 0.82, 0.85, 1])

    x, y = sc.target_xy
    box = world.add_body(name="target", pos=[x, y, BOX_HALF[2]])
    box.add_freejoint()
    geom = box.add_geom(name="target_geom", type=mujoco.mjtGeom.mjGEOM_BOX,
                        size=list(BOX_HALF), mass=0.1, rgba=[0.85, 0.2, 0.2, 1])
    if sc.slippery:
        # the 2F-85 pads have contact priority 1; priority 2 makes the
        # friction of this geom the one used in the pad contacts
        geom.mass = 0.5
        geom.priority = 2
        geom.friction = [0.01, 0.005, 0.0001]
        geom.rgba = [0.2, 0.7, 0.9, 1]

    # the fingers open along world x in the top-down grasp used here, so an
    # obstacle 1 cm from the box on that side is where a finger has to go
    if sc.obstacle == "fixed":
        wall = world.add_body(name="wall", pos=[x + 0.05, y, 0.05])
        wall.add_geom(name="wall_geom", type=mujoco.mjtGeom.mjGEOM_BOX,
                      size=[0.02, 0.10, 0.05], rgba=[0.35, 0.35, 0.4, 1])
    elif sc.obstacle == "movable":
        blk = world.add_body(name="block", pos=[x + 0.05, y, 0.03])
        blk.add_freejoint()
        blk.add_geom(name="block_geom", type=mujoco.mjtGeom.mjGEOM_BOX,
                     size=[0.02, 0.02, 0.03], mass=0.1, rgba=[0.9, 0.7, 0.1, 1])
    return spec.compile()


class Robot:
    """Index bookkeeping for the arm and gripper inside a compiled model."""

    def __init__(self, model):
        self.model = model
        jid = [model.joint(n).id for n in ARM_JOINTS]
        self.qadr = model.jnt_qposadr[jid]
        self.dadr = model.jnt_dofadr[jid]
        self.range = model.jnt_range[jid]
        self.kp = model.actuator_gainprm[:NARM, 0]
        self.site = model.site("tcp").id
        root = model.body("base").id
        self.bodies = {b for b in range(model.nbody)
                       if model.body_rootid[b] == root}
        names = {b: model.body(b).name for b in self.bodies}
        self.fingers = {side: {b for b, n in names.items()
                               if n.startswith(GRIPPER + side)}
                        for side in ("left", "right")}
        self.pads = [model.geom(GRIPPER + n).id for n in ("left_pad1", "right_pad1")]
        self.pad_thickness = 2 * model.geom_size[self.pads[0]][1]
        self.target = model.body("target").id

    def set_arm(self, data, q):
        data.qpos[self.qadr] = q

    def command(self, data, q, grip):
        """Position targets with a gravity feed-forward term for the arm."""
        data.ctrl[:NARM] = q + data.qfrc_bias[self.dadr] / self.kp
        data.ctrl[NARM] = grip

    def pad_gap(self, data):
        a, b = data.geom_xpos[self.pads]
        return float(np.linalg.norm(a - b) - self.pad_thickness)


# --------------------------------------------------------------------------
# Geometric queries (planning phase)
# --------------------------------------------------------------------------
def solve_ik(robot, scratch, pos, rotmat, seeds, iters=300, damping=0.05):
    """Damped least squares IK for the tcp site.  Returns (q or None, best
    position residual [m])."""
    m = robot.model
    jacp, jacr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
    best = np.inf
    for seed in seeds:
        q = seed.copy()
        for _ in range(iters):
            robot.set_arm(scratch, q)
            mujoco.mj_kinematics(m, scratch)
            mujoco.mj_comPos(m, scratch)
            cur = scratch.site_xmat[robot.site].reshape(3, 3)
            e_pos = pos - scratch.site_xpos[robot.site]
            e_rot = Rotation.from_matrix(rotmat @ cur.T).as_rotvec()
            at_limit = np.any((q <= robot.range[:, 0]) | (q >= robot.range[:, 1]))
            if np.linalg.norm(e_rot) < 1e-2:
                best = min(best, np.linalg.norm(e_pos))
                if np.linalg.norm(e_pos) < 1e-3 and not at_limit:
                    return q, np.linalg.norm(e_pos)
            mujoco.mj_jacSite(m, scratch, jacp, jacr, robot.site)
            J = np.vstack([jacp[:, robot.dadr], jacr[:, robot.dadr]])
            err = np.concatenate([e_pos, e_rot])
            dq = J.T @ np.linalg.solve(J @ J.T + damping**2 * np.eye(6), err)
            step = np.max(np.abs(dq))
            if step > 0.2:
                dq *= 0.2 / step
            q = np.clip(q + dq, robot.range[:, 0], robot.range[:, 1])
    return None, best


def first_collision(robot, data, scratch, path):
    """Check arm configurations (gripper open) against the current scene.
    Returns None or (robot body, other body, 'fixed'|'movable')."""
    m = robot.model
    for q in path:
        scratch.qpos[:] = data.qpos
        robot.set_arm(scratch, q)
        mujoco.mj_forward(m, scratch)
        for c in scratch.contact[:scratch.ncon]:
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            if (b1 in robot.bodies) == (b2 in robot.bodies):
                continue
            rb, ob = (b1, b2) if b1 in robot.bodies else (b2, b1)
            kind = "movable" if m.body_dofnum[m.body_rootid[ob]] > 0 else "fixed"
            other = m.body(ob).name if ob else m.geom(
                c.geom2 if rb == b1 else c.geom1).name
            return m.body(rb).name, other, kind
    return None


# --------------------------------------------------------------------------
# Execution
# --------------------------------------------------------------------------
class Runner:
    """Steps the simulation and feeds an optional video writer / viewer."""

    def __init__(self, model, data, video=None, viewer=None):
        self.model, self.data = model, data
        self.video, self.viewer = video, viewer
        self.caption = []
        self.renderer = None
        if video is not None:
            self.renderer = mujoco.Renderer(model, 480, 640)
            self.cam = mujoco.MjvCamera()
            self.cam.lookat[:] = [-0.1, 0.5, 0.28]
            self.cam.distance, self.cam.azimuth, self.cam.elevation = 1.55, 40, -20
            self.every = max(1, round(1 / (video.fps * model.opt.timestep)))
        self.count = 0

    def frame(self):
        import cv2
        self.renderer.update_scene(self.data, self.cam)
        img = self.renderer.render().copy()
        for i, line in enumerate(self.caption):
            org = (10, 24 + 22 * i)
            cv2.putText(img, line, org, cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        (255, 255, 255), 4, cv2.LINE_AA)
            cv2.putText(img, line, org, cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        (20, 20, 20), 1, cv2.LINE_AA)
        self.video.writer.append_data(img)

    def step(self, seconds, ctrl_fn=None):
        n = int(round(seconds / self.model.opt.timestep))
        for i in range(n):
            if ctrl_fn is not None:
                ctrl_fn((i + 1) / n)
            mujoco.mj_step(self.model, self.data)
            self.count += 1
            if self.video is not None and self.count % self.every == 0:
                self.frame()
            if self.viewer is not None:
                if not self.viewer.is_running():
                    raise KeyboardInterrupt
                if self.count % 8 == 0:
                    self.viewer.sync()
                    time.sleep(8 * self.model.opt.timestep)

    def close(self):
        if self.renderer is not None:
            self.renderer.close()


class Video:
    def __init__(self, path, fps=25):
        import imageio
        self.fps = fps
        self.writer = imageio.get_writer(
            path, fps=fps, codec="libx264", macro_block_size=None,
            output_params=["-crf", "25", "-preset", "slow"])

    def close(self):
        self.writer.close()


def finger_touch(robot, data):
    """Which fingers ('left', 'right') are in contact with the target box."""
    m, touching = robot.model, set()
    for c in data.contact[:data.ncon]:
        pair = {m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]}
        if robot.target in pair:
            touching |= {side for side, bodies in robot.fingers.items()
                         if pair & bodies}
    return touching


def execute_pick(robot, run, q_pre, q_grasp):
    """home -> pre-grasp -> grasp -> close -> lift.  Returns observations."""
    data = run.data
    z0 = data.xpos[robot.target][2]

    def move(q_from, q_to, grip):
        def ctrl(s):
            s = 3 * s**2 - 2 * s**3
            robot.command(data, (1 - s) * q_from + s * q_to, grip)
        return ctrl

    run.step(1.5, move(HOME, q_pre, FINGER_OPEN))
    run.step(1.0, move(q_pre, q_grasp, FINGER_OPEN))
    run.step(0.4, move(q_grasp, q_grasp, FINGER_OPEN))
    run.step(1.0, move(q_grasp, q_grasp, FINGER_CLOSED))
    held_after_close = len(finger_touch(robot, data)) == 2
    gap_after_close = robot.pad_gap(data)
    peak = [0.0]

    def lift(s, ctrl=move(q_grasp, q_pre, FINGER_CLOSED)):
        ctrl(s)
        peak[0] = max(peak[0], float(data.xpos[robot.target][2] - z0))

    run.step(1.5, lift)
    run.step(1.0, move(q_pre, q_pre, FINGER_CLOSED))
    rise = float(data.xpos[robot.target][2] - z0)
    return {
        "held_after_close": held_after_close,
        "finger_gap_after_close": gap_after_close,
        "held_at_end": len(finger_touch(robot, data)) == 2,
        "object_rise": rise,
        "object_peak_rise": max(peak[0], rise),
    }


# --------------------------------------------------------------------------
# Detection (simulation data -> symptom labels of symptom_map.json)
# --------------------------------------------------------------------------
def run_scenario(sc, video=None, view=False, caption_fn=None):
    """Returns (log lines, evidence dict).  caption_fn(evidence) gives the
    result line shown in the video once the outcome is known."""
    model = build_model(sc)
    data, scratch = mujoco.MjData(model), mujoco.MjData(model)
    robot = Robot(model)
    robot.set_arm(data, HOME)
    mujoco.mj_forward(model, data)
    hold_home = lambda s: robot.command(data, HOME, FINGER_OPEN)  # noqa: E731
    viewer = None
    if view:
        viewer = open_viewer(model, data)
    run = Runner(model, data, video, viewer)
    run.caption = [f"{sc.name}: {sc.text}"]
    log, ev = [], {"queries": [], "execution": None}
    try:
        run.step(0.5, hold_home)   # let the objects settle

        # the grasp pose the planner works with (true pose + belief error)
        tcp_rot = data.site_xmat[robot.site].reshape(3, 3).copy()  # pointing down
        obj = data.xpos[robot.target].round(4) + 0.0
        grasp = np.array([obj[0] + sc.belief_offset[0],
                          obj[1] + sc.belief_offset[1], GRASP_Z])
        pre = grasp + [0, 0, LIFT]
        log.append(f"box at ({obj[0]:.2f}, {obj[1]:.2f}, {obj[2]:.2f}), "
                   f"commanded grasp at ({grasp[0]:.2f}, {grasp[1]:.2f}, {grasp[2]:.2f})")

        rng = np.random.default_rng(0)
        seeds = [HOME] + [rng.uniform(robot.range[:, 0], robot.range[:, 1])
                          for _ in range(N_IK_SEEDS - 1)]
        q_grasp, res = solve_ik(robot, scratch, grasp, tcp_rot, seeds)
        q_pre = None
        if q_grasp is not None:
            q_pre, res_pre = solve_ik(robot, scratch, pre, tcp_rot, [q_grasp])
            res = res if q_pre is not None else res_pre
        ik_ok = q_pre is not None
        ev["queries"].append(("ik", ik_ok))
        log.append(f"IK query: {'solved' if ik_ok else 'no solution'} "
                   f"({len(seeds)} seeds, best position residual {res*1000:.1f} mm)")

        if ik_ok:
            path = [q_pre + s * (q_grasp - q_pre) for s in np.linspace(0, 1, 11)]
            hit = first_collision(robot, data, scratch, path)
            ev["queries"].append(("collision", hit is None))
            if hit is None:
                log.append("collision query on the approach: free")
            else:
                ev["obstacle_kind"] = hit[2]
                log.append(f"collision query on the approach: {hit[0]} hits "
                           f"{hit[1]} ({hit[2]} body)")

        if all(ok for _, ok in ev["queries"]):
            obs = execute_pick(robot, run, q_pre, q_grasp)
            ev["execution"] = obs
            log.append(
                "execution: fingers on box after closing: "
                f"{'both' if obs['held_after_close'] else 'no'} "
                f"(pad gap {obs['finger_gap_after_close']*1000:.1f} mm), "
                f"box rise {obs['object_rise']*100:.1f} cm of {LIFT*100:.0f} cm "
                f"(peak {obs['object_peak_rise']*100:.1f} cm), "
                f"held at end: {'yes' if obs['held_at_end'] else 'no'}")
        else:
            log.append("execution: not started (planning failed)")
        if video is not None or view:
            if caption_fn is not None:
                run.caption.append(caption_fn(ev))
            run.step(2.5 if ev["execution"] is None else 1.5, hold_home
                     if ev["execution"] is None else None)
    finally:
        run.close()
        if viewer is not None:
            viewer.close()
    return log, ev


def open_viewer(model, data):
    """One passive viewer per scenario.  Closing is asynchronous, so opening
    the next one is retried until the previous window is gone."""
    from mujoco import viewer as mj_viewer
    for _ in range(100):
        try:
            return mj_viewer.launch_passive(model, data)
        except RuntimeError:
            time.sleep(0.1)
    raise RuntimeError("could not open the MuJoCo viewer")


def detect(ev):
    """Evidence -> (kind, label) using only simulation observations."""
    for query, ok in ev["queries"]:
        if not ok:
            return "planning", query
    obs = ev["execution"]
    if obs["object_rise"] >= LIFT_OK and obs["held_at_end"]:
        return None, None
    if obs["held_after_close"]:
        return "execution", "object_held_then_lost"
    return "execution", "motion_completed_goal_not_reached"


# --------------------------------------------------------------------------
# Interpretation (labels -> ontology classes, read from the OWL file)
# --------------------------------------------------------------------------
def interpret(onto, kind, label, ev):
    """Returns (symptom, diagnosis, report lines)."""
    if kind is None:
        return None, None, ["no failure detected, nothing to look up"]
    lines = []
    if kind == "planning":
        querying = MAP["planning_queries"][label]
        component = onto.answering_component(querying)
        symptom = MAP["planning_symptom"]["reach_to_grasp"]
        lines.append(f"failed query  {querying}  (isAnsweredBy only {component}), "
                     f"status individual '{'fail' if onto.has_individual('fail') else '?'}'")
        by_cause = onto.diagnoses_caused_by(component)
        allowed = onto.explaining_diagnoses(symptom)
        candidates = [d for d in by_cause if d in allowed]
        lines.append(f"diagnoses with describesAsCause only {component}: "
                     f"{', '.join(by_cause)}")
        if len(candidates) > 1:
            pick = MAP["collision_diagnosis_by_obstacle"][ev["obstacle_kind"]]
            candidates = [d for d in candidates if d == pick]
        diagnosis = candidates[0] if len(candidates) == 1 else None
    else:
        symptom, diagnosis = MAP["execution_symptom"][label], None
        allowed = onto.explaining_diagnoses(symptom)

    def describe(tag, cls):
        eq = {c: onto.equivalents(c) for c in [cls] + onto.superclasses(cls)}
        chain = [c + (f" (= {', '.join(eq[c])})" if eq.get(c) else "")
                 for c in onto.superclasses(cls)]
        lines.append(f"{tag:<10}{cls}")
        if onto.comment(cls):
            text = onto.comment(cls)
            lines.append("          comment: "
                         + (text if len(text) <= 150 else text[:147] + "..."))
        lines.append(f"          superclasses: {', '.join(chain)}")

    describe("symptom", symptom)
    lines.append("          diagnoses the ontology lists for it: "
                 + (", ".join(allowed) if allowed else "none"))
    if diagnosis:
        describe("diagnosis", diagnosis)
        for prop, fillers in (("describesAsCause", onto.causes(diagnosis)),
                              ("describesAsTreatment", onto.treatments(diagnosis))):
            for quant, filler, src in fillers:
                note = "" if src == diagnosis else f"  [inherited from {src}]"
                subs = onto.subclasses(filler)
                if prop == "describesAsTreatment":
                    note += ("  [subclasses: " + ", ".join(subs) + "]" if subs
                             else "  [no subclasses or individuals in the ontology]")
                lines.append(f"          {prop} {quant} {filler}{note}")
    else:
        lines.append("diagnosis none: the ontology links no diagnosis, cause or "
                     "treatment to this symptom")
    return symptom, diagnosis, lines


def check_map(onto):
    names = (list(MAP["planning_queries"].values())
             + list(MAP["planning_symptom"].values())
             + list(MAP["collision_diagnosis_by_obstacle"].values())
             + list(MAP["execution_symptom"].values())
             + [c for s in SCENARIOS for c in s.expected if c])
    missing = sorted({n for n in names if not onto.has_class(n)})
    if missing:
        raise SystemExit(f"classes not found in {onto.path.name}: {missing}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--view", action="store_true",
                    help="show the MuJoCo viewer (on macOS run with mjpython)")
    ap.add_argument("--record", metavar="OUT.mp4",
                    help="write an offscreen-rendered video")
    ap.add_argument("--only", metavar="NAME", help="run a single scenario")
    args = ap.parse_args()

    onto = FailureOntology()
    check_map(onto)
    print(f"ontology: {onto.path.name}  ({len(onto.g)} triples, read with rdflib)")
    scenarios = [s for s in SCENARIOS if args.only in (None, s.name)]
    if not scenarios:
        raise SystemExit(f"unknown scenario {args.only!r}")
    video = Video(args.record) if args.record else None
    results, t0 = [], time.time()
    try:
        for i, sc in enumerate(scenarios, 1):
            print(f"\n[{i}/{len(scenarios)}] {sc.name}: {sc.text}")
            def caption(ev):
                kind, label = detect(ev)
                symptom, diagnosis, _ = interpret(onto, kind, label, ev)
                if symptom is None:
                    return "box lifted, no failure"
                where = "planning" if kind == "planning" else "execution"
                return (f"{where} failure -> {symptom}"
                        + (f" / {diagnosis}" if diagnosis else ""))

            log, ev = run_scenario(sc, video, args.view, caption)
            for line in log:
                print("  sim   | " + line)
            kind, label = detect(ev)
            print(f"  detect| {label or 'success'}")
            symptom, diagnosis, lines = interpret(onto, kind, label, ev)
            for line in lines:
                print("  owl   | " + line)
            ok = (symptom, diagnosis) == sc.expected
            results.append(ok)
            fmt = lambda p: "none" if p[0] is None else " / ".join(  # noqa: E731
                str(c) for c in p if c)
            print(f"  check | expected {fmt(sc.expected)}, "
                  f"got {fmt((symptom, diagnosis))}: {'ok' if ok else 'MISMATCH'}")
    finally:
        if video is not None:
            video.close()

    if args.record:
        print(f"\nvideo written to {args.record}")
    passed = sum(results)
    verdict = "PASS" if passed == len(results) else "FAIL"
    print(f"\n{verdict}: {passed}/{len(results)} scenarios gave the expected "
          f"ontology class ({time.time() - t0:.1f} s)")
    return 0 if verdict == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
