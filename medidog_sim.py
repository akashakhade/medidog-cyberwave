"""Shared helpers for running the MediDog scene in plain MuJoCo.

Loads the exported Cyberwave scene, finds Spot's and the Kinova arm's joints
by name, and runs Cyberwave's Spot walking policy (an Isaac Lab / RSL-RL policy
exported to ONNX) so Spot can walk outside the Cyberwave platform.
"""

from __future__ import annotations

import hashlib
import math
import urllib.request
from pathlib import Path

import mujoco
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent
SCENE_XML = ROOT / "mujoco_scene.xml"
POLICY_DIR = ROOT / "policy"

SPOT = "f791032b2ab84f23a4102c36c24a30eb__"   # prefix Cyberwave gave the Spot twin
ARM = "77b05d663d3f4e8aae0e96068b2c4326__"    # prefix of the Kinova arm twin

# Kinova folded "STOW" pose (joint_1 … joint_6, radians), used while walking.
ARM_STOW = np.array([0.0, 0.26, 2.27, 0.0, -0.96, 1.57])
GRIPPER_OPEN, GRIPPER_CLOSED = 0.0, 0.8

POLICY_URL = "https://static.cyberwave.com/ml_models/boston-dynamics-spot-velocity-flat/v1"
POLICY_FILES = {
    "policy.onnx": "421ea0d77561a866d8ee47039fce4ed003e4afc45aeb398eb2ac0d484fdf225a",
    "policy.onnx.data": "0717b048f06ed8167b1a3adb41ec0e9354737dd48c76df723b1d57a781620e4e",
    "params/deploy.yaml": "ae4908b41fe9f1056a9b2e912a3d853b35057db81c4e91db370655db84f9f9b0",
}

# Waypoints from the Cyberwave environment (x, y) in metres.
WAYPOINTS = {
    "dock": (3.0, -4.0),
    "lobby_door": (3.0, 0.0),
    "store_door": (9.0, 0.0),
    "store_counter": (9.0, 1.6),
    "ward_door": (13.5, 0.0),
    "bed_1": (16.5, 1.8), "bed_2": (19.0, 1.8), "bed_3": (21.5, 1.8),
    "bed_4": (16.5, -1.8), "bed_5": (19.0, -1.8), "bed_6": (21.5, -1.8),
}


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def ensure_policy(policy_dir: Path = POLICY_DIR) -> Path:
    """Download the walking policy from Cyberwave's CDN if it is missing, and check it."""
    for rel, digest in POLICY_FILES.items():
        path = policy_dir / rel
        if not path.exists():
            path.parent.mkdir(parents=True, exist_ok=True)
            print(f"downloading {rel} ...")
            urllib.request.urlretrieve(f"{POLICY_URL}/{rel}", path)
        if _sha256(path) != digest:
            raise RuntimeError(f"{path} does not match the expected checksum; delete it and run again")
    return policy_dir


def load_model(xml: Path = SCENE_XML) -> tuple[mujoco.MjModel, mujoco.MjData]:
    model = mujoco.MjModel.from_xml_path(str(xml))
    return model, mujoco.MjData(model)


def _joint_qadr(model, name):
    j = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    if j < 0:
        raise KeyError(name)
    return model.jnt_qposadr[j], model.jnt_dofadr[j]


def _actuator(model, name):
    a = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
    if a < 0:
        raise KeyError(name)
    return a


class Robot:
    """Index bookkeeping for Spot (legs + floating base) and the Kinova arm."""

    def __init__(self, model: mujoco.MjModel, deploy: dict):
        self.model = model
        self.leg_names = deploy["joint_order"]  # policy order (breadth-first)
        self.default_q = np.array(deploy["default_joint_pos"], dtype=np.float64)
        self.action_scale = np.array(deploy["action_scale"], dtype=np.float64)
        self.step_dt = float(deploy["step_dt"])
        self.ranges = deploy["command_ranges"]

        self.leg_q = np.array([_joint_qadr(model, SPOT + n)[0] for n in self.leg_names])
        self.leg_v = np.array([_joint_qadr(model, SPOT + n)[1] for n in self.leg_names])
        self.leg_act = np.array([_actuator(model, SPOT + n + "_position") for n in self.leg_names])

        self.base_body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, SPOT + "body")
        self.base_q, self.base_v = _joint_qadr(model, SPOT + "spawn")

        self.arm_q = np.array([_joint_qadr(model, f"{ARM}joint_{i}")[0] for i in range(1, 7)])
        self.arm_act = np.array([_actuator(model, f"{ARM}joint_{i}_position") for i in range(1, 7)])
        self.grip_act = _actuator(model, ARM + "robotiq_85_left_knuckle_joint_position")

        self.decimation = max(1, round(self.step_dt / model.opt.timestep))

    # --- base state -------------------------------------------------------
    def base_pose(self, data):
        """(x, y, yaw) of Spot's body. Yaw is the direction Spot's nose points."""
        pos = data.xpos[self.base_body]
        rot = data.xmat[self.base_body].reshape(3, 3)
        return pos[0], pos[1], math.atan2(rot[1, 0], rot[0, 0])

    def upright(self, data) -> float:
        """1.0 = perfectly level, below ~0.5 = fallen over."""
        return float(data.xmat[self.base_body][8])


class WalkingPolicy:
    """Cyberwave's Spot velocity policy (48 observations -> 12 joint targets at 50 Hz)."""

    def __init__(self, model, policy_dir: Path = POLICY_DIR):
        import onnxruntime as ort

        policy_dir = ensure_policy(policy_dir)
        deploy = yaml.safe_load((policy_dir / "params" / "deploy.yaml").read_text())
        self.robot = Robot(model, deploy)
        self.session = ort.InferenceSession(str(policy_dir / "policy.onnx"), providers=["CPUExecutionProvider"])
        self.input_name = deploy["model"]["input_name"]
        self.last_action = np.zeros(12)
        self.command = np.zeros(3)  # vx, vy (m/s, body frame), yaw rate (rad/s)

    def set_command(self, vx: float, vy: float = 0.0, wz: float = 0.0):
        r = self.robot.ranges
        self.command = np.array([
            np.clip(vx, *r["lin_vel_x"]),
            np.clip(vy, *r["lin_vel_y"]),
            np.clip(wz, *r["ang_vel_z"]),
        ])

    def observation(self, data) -> np.ndarray:
        rb = self.robot
        rot = data.xmat[rb.base_body].reshape(3, 3)            # body -> world
        lin_vel = rot.T @ data.qvel[rb.base_v:rb.base_v + 3]   # free-joint linear velocity is in world frame
        ang_vel = data.qvel[rb.base_v + 3:rb.base_v + 6]       # angular velocity is already in body frame
        gravity = rot.T @ np.array([0.0, 0.0, -1.0])
        joint_pos = data.qpos[rb.leg_q] - rb.default_q
        joint_vel = data.qvel[rb.leg_v]
        return np.concatenate([lin_vel, ang_vel, gravity, self.command, joint_pos, joint_vel, self.last_action])

    def act(self, data):
        """Run the policy once and write leg joint targets into data.ctrl."""
        obs = self.observation(data).astype(np.float32)[None]
        action = self.session.run(None, {self.input_name: obs})[0][0].astype(np.float64)
        self.last_action = action
        data.ctrl[self.robot.leg_act] = self.robot.default_q + self.robot.action_scale * action


def reset_home(model, data, robot: Robot, x=None, y=None, yaw=None, use_key=True):
    """Put Spot in a standing pose with the arm folded (key "home" if present)."""
    key = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "home") if use_key else -1
    if key >= 0:
        mujoco.mj_resetDataKeyframe(model, data, key)
    else:
        mujoco.mj_resetData(model, data)
        data.qpos[robot.leg_q] = robot.default_q
        data.qpos[robot.arm_q] = ARM_STOW
        data.ctrl[robot.leg_act] = robot.default_q
        data.ctrl[robot.arm_act] = ARM_STOW
        data.ctrl[robot.grip_act] = GRIPPER_OPEN
    q = robot.base_q
    if x is not None:
        data.qpos[q] = x
    if y is not None:
        data.qpos[q + 1] = y
    if yaw is not None:
        data.qpos[q + 3:q + 7] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
    mujoco.mj_forward(model, data)


class WaypointFollower:
    """Turn-then-walk controller that drives the policy through a list of (x, y) points."""

    def __init__(self, points, reach_tol=0.35, final_tol=0.15):
        self.points = list(points)
        self.index = 0
        self.reach_tol = reach_tol
        self.final_tol = final_tol

    @property
    def done(self) -> bool:
        return self.index >= len(self.points)

    def command(self, x, y, yaw):
        while not self.done:
            tx, ty = self.points[self.index]
            dx, dy = tx - x, ty - y
            dist = math.hypot(dx, dy)
            last = self.index == len(self.points) - 1
            if dist < (self.final_tol if last else self.reach_tol):
                self.index += 1
                continue
            heading_err = math.atan2(math.sin(math.atan2(dy, dx) - yaw), math.cos(math.atan2(dy, dx) - yaw))
            # The policy barely moves for very small commands, so keep a minimum turn rate and speed.
            wz = 1.2 * heading_err
            if abs(heading_err) > 0.1:
                wz = math.copysign(max(abs(wz), 0.3), wz)
            # walk only when roughly facing the target; slow down near it
            vx = 0.0 if abs(heading_err) > 0.6 else max(0.25, min(0.5, 0.8 * dist)) * math.cos(heading_err)
            return vx, 0.0, wz
        return 0.0, 0.0, 0.0


# --- arm ---------------------------------------------------------------------

PINCH_OFFSET = np.array([0.0, 0.0, 0.125])  # point between the fingertips, in the gripper base frame


def _rotvec(R):
    """Rotation vector (axis * angle) of a rotation matrix."""
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, R.flatten())
    v = np.zeros(3)
    mujoco.mju_quat2Vel(v, q, 1.0)
    return v


def grasp_rotation(closing_dir):
    """Gripper pointing straight down, fingers closing along `closing_dir` (a horizontal vector)."""
    x = np.array([closing_dir[0], closing_dir[1], 0.0])
    x /= np.linalg.norm(x)
    z = np.array([0.0, 0.0, -1.0])
    y = np.cross(z, x)
    return np.column_stack([x, y, z])   # columns = gripper axes in world frame


class ArmIK:
    """Damped least-squares inverse kinematics for the Kinova arm on Spot."""

    def __init__(self, model: mujoco.MjModel, robot: Robot):
        self.model = model
        self.robot = robot
        self.scratch = mujoco.MjData(model)
        self.grip_body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, ARM + "robotiq_85_base_link")
        self.arm_v = np.array([_joint_qadr(model, f"{ARM}joint_{i}")[1] for i in range(1, 7)])
        jids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{ARM}joint_{i}") for i in range(1, 7)]
        self.limited = np.array([model.jnt_limited[j] for j in jids], dtype=bool)
        self.lo = np.array([model.jnt_range[j][0] for j in jids])
        self.hi = np.array([model.jnt_range[j][1] for j in jids])

    def pinch(self, d):
        R = d.xmat[self.grip_body].reshape(3, 3)
        return d.xpos[self.grip_body] + R @ PINCH_OFFSET, R

    def solve(self, data, target_pos, target_rot, seed=None, iters=300, tol=2e-3):
        """Arm joint angles that put the pinch point at target_pos with orientation target_rot.

        Uses Spot's current base pose from `data`. Returns (q, position error in metres).
        """
        m, d, rb = self.model, self.scratch, self.robot
        d.qpos[:] = data.qpos
        if seed is not None:
            d.qpos[rb.arm_q] = seed
        jacp = np.zeros((3, m.nv))
        jacr = np.zeros((3, m.nv))
        err_pos = np.inf
        for _ in range(iters):
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            p, R = self.pinch(d)
            e_pos = target_pos - p
            e_rot = R @ _rotvec(R.T @ target_rot)
            err_pos = np.linalg.norm(e_pos)
            if err_pos < tol and np.linalg.norm(e_rot) < 0.02:
                break
            mujoco.mj_jac(m, d, jacp, jacr, p, self.grip_body)
            J = np.vstack([jacp[:, self.arm_v], 0.3 * jacr[:, self.arm_v]])
            e = np.concatenate([e_pos, 0.3 * e_rot])
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), e)
            q = d.qpos[rb.arm_q] + np.clip(dq, -0.2, 0.2)
            q[self.limited] = np.clip(q[self.limited], self.lo[self.limited], self.hi[self.limited])
            d.qpos[rb.arm_q] = q
        q = d.qpos[rb.arm_q].copy()
        free = ~self.limited
        q[free] = np.remainder(q[free] + math.pi, 2 * math.pi) - math.pi   # motors accept [-pi, pi]
        return q, err_pos
