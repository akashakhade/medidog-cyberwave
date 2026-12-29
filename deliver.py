"""MediDog full mission: fetch the medicine parcel and deliver it to a bed.

    python deliver.py --bed 4                    # watch it in the viewer
    python deliver.py --bed 4 --camera front     # through Spot's eyes
    python deliver.py --bed 4 --headless         # no window, prints progress

Mission:
  1. walk from the lobby dock to the medical store counter and face it
  2. pick the parcel with the arm and fold it into a carry pose
  3. walk to the patient ward and face the requested bed's table
  4. place the parcel on the table
  5. fold the arm and walk back to the dock

Note: the parcel's position is read from the simulator; the cameras are not used yet.
"""

from __future__ import annotations

import argparse
import math
import time

import mujoco
import numpy as np

from medidog_sim import ARM_STOW, GRIPPER_CLOSED, GRIPPER_OPEN, WAYPOINTS, ArmIK, WaypointFollower, grasp_rotation
from walk import Sim, set_camera

PARCEL = "procedural__medicine_parcel__0"
TABLE_TOP = 0.85              # height of the counter and every bedside table
PARCEL_HALF_HEIGHT = 0.05
# Spot's front legs touch the counter (face at y = 2.3) when its centre is at y = 1.89, and a
# table (face at |y| = 2.5) at |y| = 2.09, so it stops a few centimetres before that.
COUNTER_STAND = (9.0, 1.92)
TABLE_STAND_Y = 2.12
STAND_TOL = 0.08
BED_X = {1: 16.5, 2: 19.0, 3: 21.5, 4: 16.5, 5: 19.0, 6: 21.5}
READY = np.array([0.0, 0.6, -1.0, 0.0, -1.5, 0.0])   # IK seed: arm reaching forward, elbow up
CARRY_OFFSET = np.array([0.35, 0.0, 0.40])           # parcel position while walking, in Spot's frame
UNLIMITED = np.array([True, False, False, True, False, True])  # joints 1, 4 and 6 turn freely


def bed_side(bed):
    """+1 for beds 1-3 (tables at +Y), -1 for beds 4-6 (tables at -Y)."""
    return 1 if bed <= 3 else -1


class Mission:
    def __init__(self, sim: Sim, bed: int, log=print):
        self.sim = sim
        self.bed = bed
        self.log = log
        self.ik = ArmIK(sim.model, sim.rb)
        self.parcel = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_BODY, PARCEL)
        self.result = None
        self.hold = None   # (x, y, yaw) Spot keeps while the arm works
    
    def start_stage(self, message):
        self.stage_start = self.sim.data.time
        self.log(message)

    def end_stage(self, number):
        took = self.sim.data.time - self.stage_start
        self.log(f"  stage {number} took {took:.1f} s")

    def hold_command(self):
        """Small corrections that keep Spot on its spot while the arm moves."""
        if self.hold is None:
            self.sim.policy.set_command(0, 0, 0)
            return
        x, y, yaw = self.sim.rb.base_pose(self.sim.data)
        hx, hy, hyaw = self.hold
        c, s = math.cos(yaw), math.sin(yaw)
        ex, ey = hx - x, hy - y
        fwd, side = c * ex + s * ey, -s * ex + c * ey       # error in Spot's own frame
        wz = math.remainder(hyaw - yaw, 2 * math.pi)
        self.sim.policy.set_command(np.clip(1.5 * fwd, -0.2, 0.2), np.clip(1.5 * side, -0.2, 0.2), np.clip(1.5 * wz, -0.3, 0.3))

    # --- small building blocks; each yields once per control step (0.02 s) ---
    def wait(self, seconds):
        for _ in range(int(seconds / self.sim.rb.step_dt)):
            self.hold_command()
            yield

    def walk(self, points, final_tol=0.15):
        self.hold = None
        self.sim.follower = WaypointFollower(points, final_tol=final_tol)
        best, best_time = math.inf, self.sim.data.time
        while not self.sim.follower.done:
            x, y, _ = self.sim.rb.base_pose(self.sim.data)
            tx, ty = self.sim.follower.points[self.sim.follower.index]
            dist = math.hypot(tx - x, ty - y) - 100 * self.sim.follower.index
            if dist < best - 0.05:
                best, best_time = dist, self.sim.data.time
            elif self.sim.data.time - best_time > 15:
                self.sim.follower = None
                raise RuntimeError(f"Spot got stuck near ({x:.2f}, {y:.2f})")
            yield
        self.sim.follower = None
        yield from self.wait(0.5)

    def heading_error(self, yaw):
        return math.remainder(yaw - self.sim.rb.base_pose(self.sim.data)[2], 2 * math.pi)

    def turn_to(self, yaw, tol=0.05):
        for _ in range(5):          # turn, let Spot settle, check again
            while abs(err := self.heading_error(yaw)) > tol * 0.6:
                wz = 1.0 * err
                self.sim.policy.set_command(0, 0, math.copysign(max(abs(wz), 0.25), wz))
                yield
            yield from self.wait(0.8)
            if abs(self.heading_error(yaw)) < tol:
                break
        x, y, _ = self.sim.rb.base_pose(self.sim.data)
        self.hold = (x, y, yaw)

    def arm_to(self, q_goal, seconds):
        q0 = self.sim.arm_target.copy()
        q_goal = np.array(q_goal, dtype=float)
        # free-turning joints: the motors only take angles in [-pi, pi]
        q_goal[UNLIMITED] = np.remainder(q_goal[UNLIMITED] + math.pi, 2 * math.pi) - math.pi
        n = max(1, int(seconds / self.sim.rb.step_dt))
        for k in range(1, n + 1):
            s = 0.5 - 0.5 * math.cos(math.pi * k / n)
            self.sim.arm_target = q0 + (q_goal - q0) * s
            self.hold_command()
            yield
        yield from self.wait(0.3)

    def gripper(self, value, seconds=1.0):
        g0 = self.sim.grip_target
        n = int(seconds / self.sim.rb.step_dt)
        for k in range(1, n + 1):
            self.sim.grip_target = g0 + (value - g0) * k / n
            self.hold_command()
            yield
        yield from self.wait(0.5)

    def servo(self, target, rot, seconds):
        """Move the fingertips in a straight line to `target` (world frame), re-solving IK every
        step from Spot's current pose so small body movements are cancelled out."""
        start, _ = self.ik.pinch(self.sim.data)
        target = np.asarray(target, float)
        n = max(1, int(seconds / self.sim.rb.step_dt))
        for k in range(1, n + int(0.5 / self.sim.rb.step_dt)):
            s = 0.5 - 0.5 * math.cos(math.pi * min(k, n) / n)
            q, _ = self.ik.solve(self.sim.data, start + (target - start) * s, rot, seed=self.sim.arm_target, iters=40)
            self.sim.arm_target = q
            self.hold_command()
            yield
        pinch, _ = self.ik.pinch(self.sim.data)
        if np.linalg.norm(pinch - target) > 0.02:
            raise RuntimeError(f"arm missed its target by {np.linalg.norm(pinch - target) * 100:.0f} cm")

    def solve(self, pos, rot, seed):
        q, err = min((self.ik.solve(self.sim.data, np.asarray(pos, float), rot, seed=s)
                      for s in (seed, READY, self.sim.arm_target)), key=lambda r: r[1])
        if err > 0.01:
            raise RuntimeError(f"arm cannot reach {np.round(pos, 2)} (off by {err * 100:.0f} cm)")
        return q

    def spot_frame(self, offset):
        x, y, yaw = self.sim.rb.base_pose(self.sim.data)
        z = self.sim.data.xpos[self.sim.rb.base_body][2]
        c, s = math.cos(yaw), math.sin(yaw)
        forward = np.array([c, s])
        return np.array([x + c * offset[0] - s * offset[1], y + s * offset[0] + c * offset[1], z + offset[2]]), forward

    def parcel_pos(self):
        return self.sim.data.xpos[self.parcel].copy()

    def parcel_on_table(self):
        """True if the parcel is resting on the requested bed's table."""
        p = self.parcel_pos()
        bx = BED_X[self.bed]
        side = bed_side(self.bed)
        return abs(p[0] - bx) < 0.25 and 2.5 < side * p[1] < 2.9 and abs(p[2] - (TABLE_TOP + PARCEL_HALF_HEIGHT)) < 0.03
    
    def carry(self):
        pos, forward = self.spot_frame(CARRY_OFFSET)
        q = self.solve(pos, grasp_rotation(forward), seed=self.sim.arm_target)
        yield from self.arm_to(q, 2.0)

    # --- the mission ----------------------------------------------------------
    def pick(self):
        p = self.parcel_pos()
        closing = self.sim.data.xmat[self.parcel].reshape(3, 3)[:, 1]   # parcel's thin side
        rot = grasp_rotation(closing)
        q_above = self.solve(p + [0, 0, 0.10], rot, READY)
        self.solve(p, rot, q_above)        # check the parcel is in reach before moving
        self.log("  arm: above the parcel")
        yield from self.gripper(GRIPPER_OPEN, 0.3)
        yield from self.arm_to(q_above, 3.0)
        p = self.parcel_pos()
        yield from self.servo(p + [0, 0, 0.10], rot, 0.8)
        self.log("  arm: down to the parcel")
        yield from self.servo(p, rot, 1.5)
        self.log("  gripper: close")
        yield from self.gripper(GRIPPER_CLOSED, 1.0)
        self.log("  arm: lift")
        yield from self.servo(p + [0, 0, 0.10], rot, 1.5)
        lifted = self.parcel_pos()[2] - p[2]
        if lifted < 0.06:
            raise RuntimeError(f"parcel was not picked up (it rose only {lifted * 100:.0f} cm)")
        self.log("  picked up the parcel")
        yield from self.carry()

    def place(self):
        side = bed_side(self.bed)
        p = self.parcel_pos()
        pinch, _ = self.ik.pinch(self.sim.data)
        hang = pinch[2] - p[2]                  # parcel centre below the fingertips
        target = np.array([BED_X[self.bed], side * 2.62, TABLE_TOP + PARCEL_HALF_HEIGHT + 0.01 + hang])
        _, forward = self.spot_frame([0, 0, 0])
        rot = grasp_rotation(forward)
        q_above = self.solve(target + [0, 0, 0.10], rot, self.sim.arm_target)
        self.solve(target, rot, q_above)   # check the table spot is in reach
        self.log("  arm: above the table")
        yield from self.arm_to(q_above, 2.0)
        yield from self.servo(target + [0, 0, 0.10], rot, 0.8)
        self.log("  arm: down to the table")
        yield from self.servo(target, rot, 1.5)
        self.log("  gripper: open")
        yield from self.gripper(GRIPPER_OPEN, 0.8)
        yield from self.servo(target + [0, 0, 0.10], rot, 1.5)
        self.log("  arm: fold")
        yield from self.arm_to(ARM_STOW, 3.0)

    def run(self):
        side = bed_side(self.bed)
        bx = BED_X[self.bed]
        stand = (bx, side * TABLE_STAND_Y)
        try:
            self.start_stage("1/5 walking to the medical store counter")
            yield from self.walk([WAYPOINTS["lobby_door"], WAYPOINTS["store_door"], COUNTER_STAND], STAND_TOL)
            yield from self.turn_to(math.pi / 2)
            self.end_stage(1)
            self.start_stage("2/5 picking the parcel")
            yield from self.pick()
            self.end_stage(2)
            self.start_stage(f"3/5 walking to BED-{self.bed}")
            yield from self.walk([WAYPOINTS["store_door"], WAYPOINTS["ward_door"], (bx, 0.0), stand], STAND_TOL)
            yield from self.turn_to(side * math.pi / 2)
            self.end_stage(3)
            self.start_stage(f"4/5 placing the parcel on BED-{self.bed}'s table")
            yield from self.place()
            yield from self.wait(1.0)
            p = self.parcel_pos()
            on_table = self.parcel_on_table()
            self.log("  parcel is on the table" if on_table else f"  parcel ended at {np.round(p, 2)}, not on the table")
            self.end_stage(4)
            self.start_stage("5/5 returning to the dock")
            yield from self.walk([(bx, 0.0), WAYPOINTS["ward_door"], WAYPOINTS["lobby_door"], WAYPOINTS["dock"]])
            self.end_stage(5)
            on_table = self.parcel_on_table()
            self.result = on_table
            self.log(f"Delivered to BED-{self.bed}." if on_table else "Mission finished, but the parcel is not on the table.")
        except RuntimeError as e:
            self.result = False
            self.log(f"Mission failed: {e}")
        while True:     # stand still once finished
            self.sim.policy.set_command(0, 0, 0)
            yield


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bed", type=int, choices=range(1, 7), default=4, help="bed number 1-6 (default 4)")
    ap.add_argument("--headless", action="store_true", help="no window, just print progress")
    ap.add_argument("--camera", choices=["follow", "front", "wrist", "free"], default="follow")
    args = ap.parse_args()

    sim = Sim(["dock"])
    sim.follower = None
    start = time.time()
    log = lambda msg: print(f"[{sim.data.time:6.1f}s] {msg}", flush=True)
    mission = Mission(sim, args.bed, log)
    steps = mission.run()

    if args.headless:
        while mission.result is None and sim.data.time < 400:
            next(steps)
            sim.step()
            if sim.fallen:
                log("Spot fell over.")
                raise SystemExit(1)
        log(f"(took {time.time() - start:.0f} s of computer time)")
        raise SystemExit(0 if mission.result else 1)

    import mujoco.viewer
    with mujoco.viewer.launch_passive(sim.model, sim.data) as viewer:
        set_camera(viewer, sim, args.camera)
        while viewer.is_running():
            t0 = time.time()
            next(steps)
            with viewer.lock():
                sim.step()
            viewer.sync()
            time.sleep(max(0.0, sim.rb.step_dt - (time.time() - t0)))


if __name__ == "__main__":
    main()
