"""Make Spot walk around the MediDog hospital in the MuJoCo viewer.

Keyboard mode (default):
    python walk.py
        Up / Down      faster / slower (forward speed)
        Left / Right   turn left / right
        Page Up / Down step sideways left / right
        End            stop
        Home           put Spot back at the dock

Route mode (Spot walks the waypoints by itself):
    python walk.py --route dock,lobby_door,store_door,store_counter
    python walk.py --route store_counter,store_door,ward_door,bed_4

Test without a window (prints where Spot gets to):
    python walk.py --route dock,lobby_door,store_door,store_counter --headless

Camera (--camera):
    follow   behind Spot, following it (default)
    front    Spot's own eyes, looking where it walks
    wrist    the camera on the arm's gripper
    free     move the camera yourself
    In the viewer, Esc switches to the free camera.
"""

from __future__ import annotations

import argparse
import math
import time

import mujoco
import numpy as np

from medidog_sim import (
    ARM, ARM_STOW, GRIPPER_OPEN, WAYPOINTS, WaypointFollower, WalkingPolicy, load_model, reset_home,
)

# GLFW key codes
KEY_RIGHT, KEY_LEFT, KEY_DOWN, KEY_UP = 262, 263, 264, 265
KEY_PAGE_UP, KEY_PAGE_DOWN, KEY_HOME, KEY_END = 266, 267, 268, 269


def parse_route(text: str):
    names = [n.strip() for n in text.split(",") if n.strip()]
    unknown = [n for n in names if n not in WAYPOINTS]
    if unknown:
        raise SystemExit(f"unknown waypoint(s): {', '.join(unknown)}. Known: {', '.join(WAYPOINTS)}")
    return names


def start_pose(route):
    """Start at the first waypoint, facing the second one (or at the dock, facing +Y)."""
    x, y = WAYPOINTS[route[0]] if route else WAYPOINTS["dock"]
    if route and len(route) > 1:
        nx, ny = WAYPOINTS[route[1]]
        return x, y, math.atan2(ny - y, nx - x)
    return x, y, math.pi / 2


class Sim:
    def __init__(self, route):
        self.model, self.data = load_model()
        self.policy = WalkingPolicy(self.model)
        self.rb = self.policy.robot
        self.route = route
        self.follower = None
        self.reset()

    def reset(self):
        x, y, yaw = start_pose(self.route)
        reset_home(self.model, self.data, self.rb, x=x, y=y, yaw=yaw)
        self.policy.last_action[:] = 0
        self.policy.set_command(0, 0, 0)
        self.arm_target = ARM_STOW.copy()   # arm joint targets (radians)
        self.grip_target = GRIPPER_OPEN
        if self.route:
            self.follower = WaypointFollower([WAYPOINTS[n] for n in self.route[1:]])

    def step(self):
        """One policy step (0.02 s of simulated time)."""
        if self.follower is not None:
            self.policy.set_command(*self.follower.command(*self.rb.base_pose(self.data)))
        self.policy.act(self.data)
        self.data.ctrl[self.rb.arm_act] = self.arm_target   # folded (STOW) unless a task moves it
        self.data.ctrl[self.rb.grip_act] = self.grip_target
        for _ in range(self.rb.decimation):
            mujoco.mj_step(self.model, self.data)

    @property
    def fallen(self) -> bool:
        return self.rb.upright(self.data) < 0.5

    def status(self) -> str:
        x, y, yaw = self.rb.base_pose(self.data)
        vx, vy, wz = self.policy.command
        return (f"t={self.data.time:6.1f}s  x={x:6.2f} y={y:6.2f} heading={math.degrees(yaw):5.0f}°  "
                f"cmd vx={vx:+.2f} vy={vy:+.2f} turn={wz:+.2f}")


def run_headless(sim: Sim, max_time: float):
    next_print = 0.0
    while sim.data.time < max_time:
        sim.step()
        if sim.data.time >= next_print:
            print(sim.status())
            next_print += 2.0
        if sim.fallen:
            print("Spot fell over.")
            return 1
        if sim.follower is not None and sim.follower.done:
            print(sim.status())
            print(f"Reached {sim.route[-1]}.")
            return 0
    print("Time limit reached before the end of the route.")
    return 1


FIXED_CAMERAS = {"front": "medidog_front", "wrist": ARM + "wrist_color_camera"}


def set_camera(viewer, sim: Sim, mode: str):
    if mode == "follow":
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        viewer.cam.trackbodyid = sim.rb.base_body
        viewer.cam.distance = 3.5
        viewer.cam.elevation = -20
        viewer.cam.azimuth = 200
    elif mode in FIXED_CAMERAS:
        cam_id = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_CAMERA, FIXED_CAMERAS[mode])
        if cam_id < 0:
            raise SystemExit(f"camera {FIXED_CAMERAS[mode]} not found in the scene")
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
        viewer.cam.fixedcamid = cam_id


def run_viewer(sim: Sim, camera: str):
    import mujoco.viewer

    keys = []
    viewer = mujoco.viewer.launch_passive(sim.model, sim.data, key_callback=keys.append)
    set_camera(viewer, sim, camera)

    print(__doc__)
    reported = False
    last_print = 0.0
    while viewer.is_running():
        started = time.time()
        while keys:
            key = keys.pop(0)
            vx, vy, wz = sim.policy.command
            if key == KEY_HOME:
                sim.reset()
                reported = False
                continue
            if sim.follower is not None and key in (KEY_UP, KEY_DOWN, KEY_LEFT, KEY_RIGHT,
                                                     KEY_PAGE_UP, KEY_PAGE_DOWN, KEY_END):
                sim.follower = None  # keyboard takes over from the route
                vx = vy = wz = 0.0
            if key == KEY_UP:
                vx += 0.1
            elif key == KEY_DOWN:
                vx -= 0.1
            elif key == KEY_LEFT:
                wz += 0.25
            elif key == KEY_RIGHT:
                wz -= 0.25
            elif key == KEY_PAGE_UP:
                vy += 0.1
            elif key == KEY_PAGE_DOWN:
                vy -= 0.1
            elif key == KEY_END:
                vx = vy = wz = 0.0
            sim.policy.set_command(vx, vy, wz)

        with viewer.lock():
            sim.step()
        viewer.sync()

        if sim.data.time - last_print > 1.0:
            print(sim.status(), end="\r", flush=True)
            last_print = sim.data.time
        if not reported and sim.follower is not None and sim.follower.done:
            print(f"\nReached {sim.route[-1]}. Press Home to run the route again.")
            reported = True
        if not reported and sim.fallen:
            print("\nSpot fell over. Press Home to reset.")
            reported = True

        # run in real time
        time.sleep(max(0.0, sim.rb.step_dt - (time.time() - started)))
    viewer.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--route", help="comma-separated waypoints; the first one is the start")
    ap.add_argument("--headless", action="store_true", help="no window; needs --route")
    ap.add_argument("--max-time", type=float, default=180.0, help="headless time limit in seconds")
    ap.add_argument("--camera", choices=["follow", "front", "wrist", "free"], default="follow",
                    help="view to start with (default: follow)")
    args = ap.parse_args()

    route = parse_route(args.route) if args.route else []
    sim = Sim(route)
    if args.headless:
        if not route:
            raise SystemExit("--headless needs --route")
        raise SystemExit(run_headless(sim, args.max_time))
    run_viewer(sim, args.camera)


if __name__ == "__main__":
    main()
