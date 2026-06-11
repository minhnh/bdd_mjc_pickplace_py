#!/usr/bin/env python3

from __future__ import annotations

from dataclasses import dataclass
import math
import os
from pathlib import Path
from typing import Callable

import PyKDL as kdl
import mj_kdl_wrapper as mjk
from mj_kdl_wrapper.menagerie import model_path


WORKSPACE_ROOT = Path("/home/minh/ws/ros2/jazzy/bdd-test")
GRIPPER = "assets/robotiq_2f85/2f85.xml"
TABLE = "assets/table.xml"
HOME = [0.0, 0.2618, 3.1416, -2.2689, 0.0, 0.9599, 1.5708]
SURFACE_Z = 0.70
CUBE_HALF_SIZE = 0.02
PICK_X = 0.40
PICK_Y = 0.00
PLACE_X = 0.40
PLACE_Y = 0.24
KP = [100.0, 200.0, 100.0, 200.0, 100.0, 200.0, 100.0]
KD = [10.0, 20.0, 10.0, 20.0, 10.0, 20.0, 10.0]
CUBE_START = [PICK_X, PICK_Y, SURFACE_Z + CUBE_HALF_SIZE]
GRIPPER_OPEN = 0.0
GRIPPER_CLOSED = 255.0


class ResetRequested(Exception):
    """Raised when the MuJoCo viewer reset is detected."""


@dataclass(frozen=True)
class Phase:
    name: str
    target: list[float]
    duration: float
    timeout: float
    settle_tol: float
    gripper: float


@dataclass(frozen=True)
class Segment:
    name: str
    phases: list[Phase]


def _default_asset_path(relative_path: str) -> Path:
    return WORKSPACE_ROOT / "thirdparty" / "mj_kdl_wrapper" / relative_path


def resolve_path(env_var_name: str, fallback: str, label: str) -> Path:
    configured = os.environ.get(env_var_name)
    path = Path(configured) if configured else _default_asset_path(fallback)
    if not path.exists():
        raise FileNotFoundError(f"{label} path does not exist: {path}")
    return path


def gripper_attachment(gripper_path: Path) -> mjk.AttachmentSpec:
    attach = mjk.AttachmentSpec()
    attach.mjcf_path = str(gripper_path)
    attach.attach_to = mjk.AttachTarget(mjk.AttachKind.Site, "pinch_site")
    attach.prefix = "g_"
    return attach


def table_object(table_path: Path) -> mjk.SceneObject:
    table = mjk.SceneObject()
    table.name = "table"
    table.mjcf_path = str(table_path)
    table.pos = [0.0, 0.0, SURFACE_Z]
    table.fixed = True
    return table


def cube_object() -> mjk.SceneObject:
    cube = mjk.SceneObject()
    cube.name = "cube"
    cube.shape = mjk.Shape.BOX
    cube.size = [CUBE_HALF_SIZE, CUBE_HALF_SIZE, CUBE_HALF_SIZE]
    cube.pos = CUBE_START[:]
    cube.rgba = [0.1, 0.35, 1.0, 1.0]
    cube.mass = 0.1
    cube.condim = mjk.Condim.Torsional
    cube.friction = [0.8, 0.02, 0.001]
    return cube


def build_env() -> tuple[mjk.Env, mjk.Robot]:
    spec = mjk.SceneSpec()
    spec.timestep = 0.002
    spec.add_floor = True
    spec.add_skybox = True
    spec.objects = [
        table_object(resolve_path("MJ_KDL_TABLE", TABLE, "table model")),
        cube_object(),
    ]

    robot_spec = mjk.RobotSpec()
    robot_spec.path = str(Path(model_path("kinova_gen3", env_var="MJ_KDL_MODEL")))
    robot_spec.pos = [0.0, 0.0, SURFACE_Z]
    robot_spec.attachments = [
        gripper_attachment(resolve_path("MJ_KDL_GRIPPER", GRIPPER, "gripper model"))
    ]
    spec.robots = [robot_spec]

    env = mjk.Env.build(spec)
    tool = mjk.ToolFrameSpec()
    tool.tool_body = "g_base"
    tool.tcp_site = "g_pinch"
    robot = env.create_robot("base_link", "bracelet_link", tool=tool)
    robot.ctrl_mode = mjk.CtrlMode.TORQUE
    return env, robot


def jnt(values: list[float]) -> kdl.JntArray:
    q = kdl.JntArray(len(values))
    for i, value in enumerate(values):
        q[i] = value
    return q


def as_list(q: kdl.JntArray) -> list[float]:
    return [q[i] for i in range(q.rows())]


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def clamp_joint(value: float, limit: tuple[float, float]) -> float:
    low, high = limit
    if math.isfinite(low) and math.isfinite(high) and high > low:
        return clamp(value, low, high)
    return value


def solve_position_ik(
    chain: kdl.Chain,
    seed_values: list[float],
    target: kdl.Frame,
    joint_limits: list[tuple[float, float]],
) -> list[float]:
    fk = kdl.ChainFkSolverPos_recursive(chain)
    ik = kdl.ChainIkSolverVel_wdls(chain)
    ik.setLambda(0.05)
    q = jnt(seed_values)
    dq = kdl.JntArray(q.rows())
    for _ in range(700):
        current = kdl.Frame()
        fk.JntToCart(q, current)
        dx = kdl.diff(current, target)
        pos_err = dx.vel.Norm()
        rot_err = dx.rot.Norm()
        if pos_err <= 0.003 and rot_err <= 0.03:
            return as_list(q)
        if pos_err > 0.05:
            dx.vel = dx.vel * (0.05 / pos_err)
        if rot_err > 0.20:
            dx.rot = dx.rot * (0.20 / rot_err)
        if ik.CartToJnt(q, dx, dq) < 0:
            raise RuntimeError("PyKDL IK velocity step failed")
        for i in range(q.rows()):
            q[i] = clamp_joint(q[i] + dq[i], joint_limits[i])
    raise RuntimeError("PyKDL IK did not converge")


def build_waypoints(env: mjk.Env, robot: mjk.Robot) -> dict[str, list[float]]:
    chain = robot.kdl_chain()
    target_rot = (
        env.body_frame("bracelet_link").Inverse() * env.site_frame("g_pinch")
    ).M
    seed = HOME[:]

    def solve(x: float, y: float, z: float) -> list[float]:
        nonlocal seed
        seed = solve_position_ik(
            chain, seed, kdl.Frame(target_rot, kdl.Vector(x, y, z)), robot.joint_limits
        )
        return seed[:]

    z_grasp = CUBE_HALF_SIZE
    z_above = z_grasp + 0.20
    z_lift = z_grasp + 0.30
    return {
        "home": HOME[:],
        "pick_above": solve(PICK_X, PICK_Y, z_above),
        "pick": solve(PICK_X, PICK_Y, z_grasp),
        "lift": solve(PICK_X, PICK_Y, z_lift),
        "place_above": solve(PLACE_X, PLACE_Y, z_above),
        "place": solve(PLACE_X, PLACE_Y, z_grasp),
    }


def apply_pd_gravity(robot: mjk.Robot, target: list[float]) -> None:
    robot.update()
    gravity = robot.gravity_torques(-9.81)
    robot.jnt_trq_cmd = [
        KP[i] * (target[i] - robot.jnt_pos_msr[i])
        - KD[i] * robot.jnt_vel_msr[i]
        + gravity[i]
        for i in range(robot.n_joints)
    ]


def max_abs_joint_err(robot: mjk.Robot, target: list[float]) -> float:
    return max(abs(target[i] - robot.jnt_pos_msr[i]) for i in range(robot.n_joints))


def lerp(start: list[float], target: list[float], alpha: float) -> list[float]:
    return [a + alpha * (b - a) for a, b in zip(start, target)]


def reset_env(env: mjk.Env, robot: mjk.Robot) -> None:
    def on_reset(_):
        robot.set_joint_pos(HOME, call_forward=False)
        env.set_body_pose("cube", CUBE_START)
        if env.has_actuator("g_fingers_actuator"):
            env.set_actuator_ctrl("g_fingers_actuator", GRIPPER_OPEN)

    env.on_reset = on_reset
    env.reset()


def step_once(
    env: mjk.Env,
    robot: mjk.Robot,
    viewer: mjk.SimulateViewer | None,
    state: dict[str, float],
) -> bool:
    ok = viewer.step() if viewer is not None else robot.step()
    if not ok:
        return False
    if viewer is not None and env.time() < state["prev"] - 1e-6:
        env.reset()
        state["prev"] = env.time()
        raise ResetRequested()
    state["prev"] = env.time()
    return True


def run_phase(
    env: mjk.Env,
    robot: mjk.Robot,
    phase: Phase,
    viewer: mjk.SimulateViewer | None,
    state: dict[str, float],
    cancel_requested: Callable[[], bool] | None = None,
) -> bool:
    robot.update()
    start = robot.jnt_pos_msr[:]
    t0 = env.time()
    while True:
        if cancel_requested is not None and cancel_requested():
            return False
        elapsed = env.time() - t0
        alpha = (
            clamp(elapsed / phase.duration, 0.0, 1.0) if phase.duration > 0.0 else 1.0
        )
        apply_pd_gravity(robot, lerp(start, phase.target, alpha))
        if env.has_actuator("g_fingers_actuator"):
            env.set_actuator_ctrl("g_fingers_actuator", phase.gripper)

        done_time = elapsed >= phase.duration
        done_pose = (
            phase.settle_tol < 0.0
            or max_abs_joint_err(robot, phase.target) <= phase.settle_tol
        )
        done_timeout = phase.timeout > 0.0 and elapsed >= phase.timeout
        if (done_time and done_pose) or done_timeout:
            return True
        if viewer is not None and not viewer.is_running():
            return False
        if not step_once(env, robot, viewer, state):
            return False


def create_segments(waypoints: dict[str, list[float]]) -> dict[str, Segment]:
    return {
        "approach_pick": Segment(
            name="APPROACH_PICK",
            phases=[
                Phase("HOME", waypoints["home"], 1.0, 2.5, 0.08, GRIPPER_OPEN),
                Phase(
                    "PICK_ABOVE", waypoints["pick_above"], 5.0, 7.0, 0.08, GRIPPER_OPEN
                ),
            ],
        ),
        "pick": Segment(
            name="PICK",
            phases=[
                Phase("PICK", waypoints["pick"], 5.0, 8.0, 0.03, GRIPPER_OPEN),
                Phase("CLOSE", waypoints["pick"], 1.5, 2.5, -1.0, GRIPPER_CLOSED),
                Phase("LIFT", waypoints["lift"], 3.0, 5.0, 0.08, GRIPPER_CLOSED),
            ],
        ),
        "approach_place": Segment(
            name="APPROACH_PLACE",
            phases=[
                Phase(
                    "PLACE_ABOVE",
                    waypoints["place_above"],
                    3.0,
                    5.0,
                    0.08,
                    GRIPPER_CLOSED,
                ),
            ],
        ),
        "place": Segment(
            name="PLACE",
            phases=[
                Phase("PLACE", waypoints["place"], 5.0, 8.0, 0.03, GRIPPER_CLOSED),
                Phase("OPEN", waypoints["place"], 1.0, 2.0, -1.0, GRIPPER_OPEN),
                Phase(
                    "RETREAT", waypoints["place_above"], 2.0, 4.0, 0.08, GRIPPER_OPEN
                ),
            ],
        ),
    }


class PickPlaceSimulation:
    def __init__(self, gui: bool = False) -> None:
        self.gui = gui
        self.env, self.robot = build_env()
        self.viewer: mjk.SimulateViewer | None = None
        self.state = {"prev": self.env.time()}
        if gui:
            self.viewer = mjk.SimulateViewer.open(self.robot, "mjc_pickplace_node")
        reset_env(self.env, self.robot)
        self.waypoints = build_waypoints(self.env, self.robot)
        self.segments = create_segments(self.waypoints)

    def reset(self) -> None:
        reset_env(self.env, self.robot)
        self.state = {"prev": self.env.time()}

    def run_segment(
        self,
        name: str,
        cancel_requested: Callable[[], bool] | None = None,
    ) -> bool:
        segment = self.segments[name]
        for phase in segment.phases:
            try:
                ok = run_phase(
                    self.env,
                    self.robot,
                    phase,
                    self.viewer,
                    self.state,
                    cancel_requested=cancel_requested,
                )
            except ResetRequested:
                self.reset()
                return False
            if not ok:
                return False
        return True

    def final_cube_position(self) -> list[float]:
        cube = self.env.body_frame("cube")
        return [cube.p.x(), cube.p.y(), cube.p.z()]

    def place_error(self) -> float:
        cube_pos = self.final_cube_position()
        return math.hypot(cube_pos[0] - PLACE_X, cube_pos[1] - PLACE_Y)

    def close(self) -> None:
        if self.viewer is not None:
            self.viewer.close()
            self.viewer = None
        self.env.close()
