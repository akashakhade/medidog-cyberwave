"""Settle Spot (standing, arm folded) and the furniture, then save it as keyframe "home"."""
import math
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from medidog_sim import ARM_STOW, SCENE_XML, WAYPOINTS, WalkingPolicy, load_model, reset_home

model, data = load_model()
policy = WalkingPolicy(model)
rb = policy.robot
dock_x, dock_y = WAYPOINTS["dock"]
reset_home(model, data, rb, x=dock_x, y=dock_y, yaw=math.pi / 2, use_key=False)
data.qpos[rb.base_q + 2] = 0.56  # standing body height measured from the policy
for _ in range(int(3.0 / rb.step_dt)):
    policy.act(data)
    data.ctrl[rb.arm_act] = ARM_STOW
    # hold the base still while legs and furniture settle
    data.qpos[rb.base_q:rb.base_q + 2] = (dock_x, dock_y)
    data.qpos[rb.base_q + 3:rb.base_q + 7] = [math.cos(math.pi / 4), 0, 0, math.sin(math.pi / 4)]
    data.qvel[rb.base_v:rb.base_v + 6] = 0
    for _ in range(rb.decimation):
        mujoco.mj_step(model, data)
data.ctrl[rb.leg_act] = data.qpos[rb.leg_q]
qpos = " ".join(f"{v:.6g}" for v in data.qpos)
ctrl = " ".join(f"{v:.6g}" for v in data.ctrl)

tree = ET.parse(SCENE_XML)
root = tree.getroot()
for old in root.findall("keyframe"):
    root.remove(old)
kf = ET.SubElement(root, "keyframe")
ET.SubElement(kf, "key", name="home", qpos=qpos, ctrl=ctrl)
ET.indent(tree, space="  ")
tree.write(SCENE_XML, encoding="unicode")
print("saved keyframe 'home'; base z =", round(float(data.qpos[rb.base_q + 2]), 3))
