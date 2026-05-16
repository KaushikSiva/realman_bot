# realman_bot

Utility scripts for controlling a RealMan HumanBot / RS2 setup from a Mac and from the Orin.

## What is in this repo

- Raw TCP JSON control scripts for arm, body, head, and gripper.
- Camera and controller probe scripts.
- A manual top-down grasp flow that works from macOS without `RM_API2`.
- A pen-pick workflow based on RGB click selection.
- A tabletop affine-calibration workflow for turning image pixels into robot XY points.
- A `lingbot_realman_adapter/` folder for wiring this repo into `robbyant/lingbot-vla`.

## Platform notes

- macOS:
  - can run the raw JSON scripts
  - can fetch RGB snapshots from the Orin
  - cannot use `RM_API2` / `Robotic_Arm` native bindings directly
- Orin / Ubuntu:
  - should run ROS-dependent helpers such as `orin_depth_probe.py`
  - can access live ROS image topics directly

## Quick start

### 1. Create a virtual environment

```bash
python3 -m venv venv
source venv/bin/activate
pip install -r requirements.txt
```

### 2. Verify network targets

- Right arm controller: `192.168.127.19:8080`
- Left arm controller: `192.168.127.18:8080`
- Body controller: `192.168.127.11:8080`
- Orin: `192.168.127.113`
- Camera web server: `http://192.168.127.113:9090`

### 3. Basic script sanity checks

Arm JSON control:

```bash
python robot_arm_demo.py
```

Body axis test:

```bash
python body_axis_test.py 1 1000
```

RadioMaster joystick test on macOS:

```bash
python radiomaster_test.py
```

## Pen pickup workflow

There are two pen-pick paths in this repo.

### Option A: `pen_click_grasp.py`

Use this when you want click-to-pick with a manually supplied depth value.

Dry run:

```bash
python pen_click_grasp.py --manual-depth-mm 1151
```

This will:

- fetch the RGB image from the chest camera
- let you click the pen
- estimate the pen center and angle
- print the computed grasp plan

Do not use `--execute` until the printed pose looks sane.

### Option B: `pen_table_pick.py`

Use this when you have a tabletop image-to-robot calibration and want a more stable pick flow without depending on broken depth export from `web_video_server`.

#### Step 1: Create point correspondences

Copy the template:

```bash
cp tabletop_points.example.json tabletop_points.json
```

Fill `tabletop_points.json` with at least 3 visible tabletop points:

- `image_xy`: image pixel in the RGB camera frame
- `robot_xy`: robot XY position in meters for the same physical point on the table

#### Step 2: Build the affine calibration

```bash
python tabletop_affine_calibration.py --points tabletop_points.json
```

This writes:

- `tabletop_affine_calibration.json`

#### Step 3: Dry-run the pen pick

```bash
python pen_table_pick.py --table-z <robot_grasp_z_m>
```

Example:

```bash
python pen_table_pick.py --table-z -0.71
```

`--table-z` is the absolute robot Z in meters in the robot base frame, not the table height from the floor.

#### Step 4: Execute

Only after the dry-run pose looks correct:

```bash
python pen_table_pick.py --table-z <robot_grasp_z_m> --execute
```

## Orin helper

`orin_depth_probe.py` should run on the Orin, not the Mac.

Copy it from the Mac:

```bash
scp orin_depth_probe.py realman@192.168.127.113:~
```

Then on the Orin:

```bash
source /opt/ros/humble/setup.bash
source /home/realman/workspace/rm_robot_ws/install/setup.bash
python3 ~/orin_depth_probe.py 623 342 --topic /chest_depth_cam/depth/image_raw
```

## LingBot adapter

There is a separate integration folder:

```bash
lingbot_realman_adapter/
```

Use it when you want to drive the RealMan arm from a LingBot websocket policy server.

Start here:

```bash
sed -n '1,220p' lingbot_realman_adapter/README.md
```

## Important constraints

- `RM_API2` Python bindings in `Robotic_Arm` do not load on macOS. Use the raw JSON socket scripts on the Mac.
- The depth topics are alive in ROS on the Orin, but `web_video_server` depth snapshots are unreliable in this setup.
- Do not trust any vision-generated grasp pose unless the calibration is validated first.

## Git setup

Initialize the repo:

```bash
git init
git branch -M main
git remote add origin https://github.com/KaushikSiva/realman_bot.git
```

First commit:

```bash
git add .
git commit -m "Initial realman bot scripts"
git push -u origin main
```
