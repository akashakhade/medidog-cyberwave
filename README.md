# MediDog: Autonomous Medicine Delivery (Cyberwave + MuJoCo)

A simulated hospital in which a quadruped robot with a robot arm is meant to fetch a
medicine parcel from the medical store and deliver it to a patient's bedside table.
It was built on the [Cyberwave](https://cyberwave.com) cloud robotics platform and
exported as a MuJoCo scene.

> **Status: work in progress.** The robot, the world and the mission plan are done.
> The robot has **not yet** completed a full pick-and-deliver run. See
> [Project status](#project-status).

---

## Mission

```
LOBBY (dock) ──► CORRIDOR ──► MEDICAL STORE (pick parcel from counter)
                                   │
                                   ▼
            LOBBY (dock) ◄── PATIENT WARD (place parcel on BED-n table)
```

1. Spot starts at the dock in the lobby, with the arm folded.
2. It walks through the corridor into the medical store.
3. The Kinova arm picks the medicine parcel off the counter.
4. Spot walks to the patient ward and stops in front of the requested bed (BED-1 to BED-6).
5. The arm places the parcel on that bed's bedside table.
6. Spot returns to the dock.

## Robot

| Part | Model |
|---|---|
| Mobile base | Boston Dynamics Spot (quadruped) |
| Walking controller | `Boston Dynamics Spot Velocity Flat`, an ONNX reinforcement-learning policy marked "simulation validated" by Cyberwave |
| Arm | Kinova Gen3 6-DoF, docked on Spot's `body` link |
| Gripper | Robotiq 2F-85 |
| Sensors | Spot's stereo/depth cameras and the Kinova wrist (vision) camera |

## Hospital layout (one floor)

Units are metres. +X runs along the corridor.

| Area | Position | Contents |
|---|---|---|
| Corridor | x 0 to 24, y −1.25 to +1.25 | chair at (5, 0.9), trolley at (12, −0.9) |
| Lobby | x 0 to 6, y −6.25 to −1.25 | reception desk, robot dock |
| Medical store | x 6 to 12, y 1.25 to 6.25 | shelves; pickup counter, top at 0.85 m; blue medicine parcel |
| Patient ward | x 14 to 24, y −5 to +5 | 6 beds; each bedside table sits at the foot of its bed (0.85 m high), facing a 5 m-wide centre aisle |

The pickup counter and all bedside tables are the **same height (0.85 m)**, so one set of
arm poses can be used for both picking and placing.

### Waypoints

| Waypoint | x, y | Purpose |
|---|---|---|
| `wp-dock` | 3.0, −4.0 | start and end |
| `wp-lobby-door` | 3.0, 0.0 | lobby exit |
| `wp-store-door` | 9.0, 0.0 | medical store entrance |
| `wp-store-counter` | 9.0, 1.6 | in front of the pickup counter |
| `wp-ward-door` | 13.5, 0.0 | ward entrance |
| `wp-bed-1` … `wp-bed-3` | 16.5 / 19.0 / 21.5, 1.8 | facing bedside tables 1–3 (+Y) |
| `wp-bed-4` … `wp-bed-6` | 16.5 / 19.0 / 21.5, −1.8 | facing bedside tables 4–6 (−Y) |

Waypoints and workflows live on Cyberwave. They are not part of the MuJoCo export.

## Files

| File | What it is |
|---|---|
| `mujoco_scene.xml` | the full MuJoCo scene: hospital, Spot, Kinova arm and gripper |
| `assets/` | meshes and textures the scene loads |
| `simulation_policy_manifest.json` | where Cyberwave's Spot walking policy (ONNX) comes from and how it is wired to the joints |

## Open the scene in MuJoCo

On Ubuntu, use a virtual environment so the system Python and ROS 2 are left alone:

```bash
sudo apt install -y python3-venv python3-full
python3 -m venv ~/mujoco_env
~/mujoco_env/bin/pip install mujoco
```

Then, from this folder:

```bash
~/mujoco_env/bin/python -m mujoco.viewer --mjcf=mujoco_scene.xml
```

In the viewer, drag to rotate, right-drag to pan and scroll to zoom. Press Space to
pause or resume.

> On its own, the exported scene has physics but no controller, so Spot will sag or fall.
> On Cyberwave it walks with the ONNX policy listed in `simulation_policy_manifest.json`.
> Running that policy locally is a planned next step.

## Project status

| Item | Status |
|---|---|
| Spot + Kinova arm loads in MuJoCo | ✅ done |
| Spot stands and walks with the arm mounted (3 m forward, 90° turn, 3 m back) | ✅ tested on Cyberwave |
| Arm joint control and gripper | ✅ works |
| Arm IK to a target on a table | ✅ works when the target is inside the arm's reach |
| Hospital world: rooms, furniture, 6 beds + tables | ✅ built |
| Waypoints, with clearance checks around furniture | ✅ set up |
| Exported scene opens in the local MuJoCo viewer | ✅ done |
| Navigating between rooms (dock → store → ward) | ⏳ not yet tested |
| Picking the parcel at the counter | ❌ target was out of reach with the arm mounted at Spot's centre. Planned fix: mount the arm 0.25 m further forward |
| Placing the parcel on a bedside table | ⏳ not yet tested |
| Delivery workflow (bed number as input) | ⏳ designed but not built. Cyberwave's AI workflow builder hit a backend quota limit, so it has to be built by hand in the editor |
| Camera-based perception | ⏳ not used yet; object positions come from the simulator |
| Second floor with stairs (original idea) | ❌ dropped: Cyberwave has no stair-climbing walking policy |

## Planned delivery workflow

Input: `bed_number` (1–6)

1. **Send Pose**: fold the Kinova arm `[0, 0.26, 2.27, 0, −0.96, 1.57]` rad
2. **Move Twin**: `wp-lobby-door` → `wp-store-door` → `wp-store-counter`
3. **Pick**: arm poses ABOVE → GRASP → close gripper → LIFT → fold
4. **Move Twin**: `wp-store-door` → `wp-ward-door` → `wp-bed-{bed_number}`
5. **Place**: ABOVE → GRASP → open gripper → LIFT → fold
6. **Move Twin**: `wp-ward-door` → `wp-lobby-door` → `wp-dock`
7. **Send Alert**: "Delivered to BED-{bed_number}"

## Next steps

- [ ] Mount the arm further forward on Spot and record the ABOVE / GRASP / LIFT joint poses
- [ ] Build the route workflow by hand and test dock → store → BED-4 → dock
- [ ] Add pick and place to the workflow and run all 6 beds
- [ ] Run the ONNX walking policy in local MuJoCo
- [ ] Use the cameras to find the parcel instead of simulator positions
- [ ] Add a demo video and the Cyberwave share link
