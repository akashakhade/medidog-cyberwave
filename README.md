# MediDog: Autonomous Medicine Delivery (Cyberwave + MuJoCo)

**A project by Akash S Akhade**

MediDog is a simulated hospital robot: a Boston Dynamics Spot with a Kinova arm that
collects a medicine parcel from the medical store and delivers it to the bedside table
of any of 6 patients. I started it in a one-day hands-on session on the
[Cyberwave](https://cyberwave.com) robotics platform, then took it further in local
MuJoCo until the full delivery worked.

> **Status: the full mission works in local MuJoCo.** Spot walks to the medical store,
> picks the parcel, walks to the ward and places it on the chosen bed's table, for all
> 6 beds. The parcel's position still comes from the simulator, not the cameras. See
> [Project status](#project-status).

---

![MediDog delivering medicine to BED-4](docs/medidog_bed4.gif)

Full video (46 s, walking sped up 4×): [docs/medidog_bed4.mp4](docs/medidog_bed4.mp4)

| Pick at the counter | Place on BED-4's table | Delivered |
|---|---|---|
| ![pick](docs/pick.png) | ![place](docs/place.png) | ![delivered](docs/delivered.png) |

## My role

- **Concept:** defined the goal, the rules and the delivery mission
- **Simulation world:** created the hospital, robot setup and 12 waypoints in my
  Cyberwave workspace, using its editor and AI assistant
  ([my original scene](docs/cyberwave/original_scene.xml))
- **Direction:** decided what to build next as the project moved from Cyberwave to local MuJoCo
- **Testing:** ran the full delivery on my own computer for beds on both sides of the ward

**Tools and credits:** most of the Python code was written with Claude Code. The robot
models and the Spot walking policy are third-party.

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
| `docs/cyberwave/original_scene.xml` | the original scene exported from Cyberwave, kept as a record |
| `assets/` | meshes and textures the scene loads |
| `simulation_policy_manifest.json` | where Cyberwave's Spot walking policy (ONNX) comes from and how it is wired to the joints |
| `policy/` | the Spot walking policy (ONNX, MIT licence) and its settings |
| `medidog_sim.py` | shared code: runs the walking policy, waypoints, start pose |
| `walk.py` | walk Spot with the keyboard, or along a route of waypoints |
| `deliver.py` | the full mission: fetch the parcel and deliver it to a bed |
| `make_video.py` | records the mission to `docs/` as an MP4 and a GIF (needs `ffmpeg`) |
| `make_home_key.py` | rebuilds the `home` start pose saved in the scene |
| `test_all_beds.py` | tests the mission for all 6 beds and saves the times to `results/all_beds.csv` |
| `plot_results.py` | draws the chart of stage times from `results/all_beds.csv` |

## Open the scene in MuJoCo

On Ubuntu, use a virtual environment so the system Python and ROS 2 are left alone:

```bash
sudo apt install -y python3-venv python3-full
python3 -m venv ~/mujoco_env
~/mujoco_env/bin/pip install -r requirements.txt
```

Then, from this folder:

```bash
~/mujoco_env/bin/python -m mujoco.viewer --mjcf=mujoco_scene.xml
```

In the viewer, drag to rotate, right-drag to pan and scroll to zoom. Press Space to
pause or resume.

> The plain viewer has physics but no controller, so Spot will sag. Use `walk.py` to make it walk.

## Run the delivery mission

```bash
~/mujoco_env/bin/python deliver.py --bed 4
```

Pick any bed from 1 to 6. `--camera front` or `--camera wrist` changes the view, and
`--headless` runs without a window and only prints progress. One run takes about
2.5 minutes of simulated time.

How it works:

1. Spot walks dock → lobby door → store door → counter, using the waypoint follower and the walking policy.
2. It turns to face the counter and then holds its position. While the arm works, small velocity commands correct any drift.
3. The arm moves above the parcel. Then it lowers and lifts in straight lines, using inverse kinematics (`ArmIK` in `medidog_sim.py`). The joint angles are recalculated every 0.02 s from Spot's current pose.
4. The gripper closes and Spot carries the parcel in front of its body to the ward.
5. Spot faces the bed's table, lowers the parcel onto it, opens the gripper, folds the arm and walks back to the dock.

To record your own video (with `sudo apt install ffmpeg` installed first):

```bash
~/mujoco_env/bin/python make_video.py --bed 2
```

### Test results for all 6 beds

I ran the full mission for every bed on my own computer:

```bash
~/mujoco_env/bin/python test_all_beds.py
```

| Bed | Result | Walk to counter | Pick | Walk to bed | Place | Return | Total |
|---|---|---|---|---|---|---|---|
| BED-1 | PASS | 33.8 s | 13.1 s | 38.1 s | 13.1 s | 45.4 s | **143.7 s** |
| BED-2 | PASS | 33.8 s | 13.1 s | 43.6 s | 13.1 s | 50.0 s | **153.7 s** |
| BED-3 | PASS | 33.8 s | 13.1 s | 47.2 s | 13.1 s | 54.5 s | **161.8 s** |
| BED-4 | PASS | 33.8 s | 13.1 s | 36.0 s | 13.1 s | 44.6 s | **140.7 s** |
| BED-5 | PASS | 33.8 s | 13.1 s | 41.0 s | 13.1 s | 48.9 s | **150.0 s** |
| BED-6 | PASS | 33.8 s | 13.1 s | 45.6 s | 13.1 s | 53.7 s | **159.3 s** |

The raw numbers are in [results/all_beds.csv](results/all_beds.csv).

![Time per stage for all 6 beds](docs/stage_times.png)

Walking takes more than 80% of the mission, so faster walking would save the most time.

## Make Spot walk

```bash
~/mujoco_env/bin/python walk.py
```

The camera follows Spot. Keys: **Up/Down** speed, **Left/Right** turn,
**Page Up/Page Down** step sideways, **End** stop, **Home** back to the dock.

Let Spot walk a route of waypoints by itself (the first waypoint is the start):

```bash
~/mujoco_env/bin/python walk.py --route dock,lobby_door,store_door,store_counter
~/mujoco_env/bin/python walk.py --route store_counter,store_door,ward_door,bed_4
~/mujoco_env/bin/python walk.py --route bed_4,ward_door,lobby_door,dock
```

Choose the view with `--camera`:

| Option | View |
|---|---|
| `--camera follow` | behind Spot, following it (default) |
| `--camera front` | Spot's own eyes, looking where it walks |
| `--camera wrist` | the camera on the gripper (useful when the arm is reaching) |
| `--camera free` | move the camera yourself with the mouse |

```bash
~/mujoco_env/bin/python walk.py --route dock,lobby_door,store_door,store_counter --camera front
```

In the viewer, `[` and `]` step through all cameras and Esc gives the free camera.

Add `--headless` to run a route without a window and print Spot's position.
Waypoint names: `dock`, `lobby_door`, `store_door`, `store_counter`, `ward_door`, `bed_1` … `bed_6`.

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
| Scene fixes: level floor, test objects removed, `home` start pose | ✅ done |
| Walking policy running in local MuJoCo | ✅ done (`walk.py`) |
| Navigating between rooms (dock → store → BED-4 → dock) | ✅ works in local MuJoCo, about 80 s in all |
| Picking the parcel at the counter | ✅ works in local MuJoCo. Spot stands closer to the counter, and the parcel was made 12 × 6 × 10 cm so it fits the gripper (85 mm maximum opening) |
| Placing the parcel on a bedside table | ✅ works for all 6 beds in local MuJoCo |
| Full mission `deliver.py --bed 1…6` | ✅ all 6 beds pass (about 140–160 s of simulated time each) |
| Time printed for each mission stage | ✅ done |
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

- [x] Pick and place with the arm, all 6 beds (local MuJoCo)
- [ ] Build the same workflow by hand on Cyberwave
- [x] Run the ONNX walking policy in local MuJoCo
- [x] Turn Spot to face the table at the end of a route
- [ ] Use the cameras to find the parcel instead of simulator positions
- [x] Add a demo video
- [ ] Add the Cyberwave share link
