<h1 align="center">🦾 LeLab for UR5 and Teachbot</h1>

<p align="center">
  <b>The unofficial graphical interface for <a href="https://github.com/huggingface/lerobot">LeRobot</a>.</b>
</p>

<p align="center">
  <b>Integration with ROS 2 Universal Robots and Teachbot.</b>
</p>

<div align="center">

[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](https://github.com/huggingface/leLab/blob/main/LICENSE)
[![HF Space](https://img.shields.io/badge/🤗-Open%20in%20Spaces-yellow)](https://huggingface.co/spaces/lerobot/LeLab)
[![Discord](https://img.shields.io/badge/Discord-Join_Us-5865F2?style=flat&logo=discord&logoColor=white)](https://discord.gg/q8Dzzpym3f)

</div>

**LeLab** is a web app that puts the full LeRobot workflow — device setup, teleoperate, record, train, replay — into a single browser UI. Plug in your arm, open the app, and go. No CLI gymnastics, no keyboard prompts.

🤗 A web-native front door to LeRobot, designed so newcomers can get from "unboxing" to "training their first policy" in minutes.


## Quick Start
Install LeLab in a virtual environment:

```bash
# Check that Python 3.12 is available for ROS 2 Jazzy
python3 --version

# Create a virtual Python environment in the lerobot directory
mkdir ~/lelab
cd ~/lelab  
python3 -m venv .venv
source .venv/bin/activate

# Install the LeLab software
git clone https://github.com/AvansMechatronica/my_leLab.git
cd my_leLab
pip install -e .

```

## Start LeLab

To start LeLab, run the following command in your terminal:

```bash
cd ~/lelab  
source .venv/bin/activate
leLab
```



## What you can do

<div align="center">
  <table>
    <tr>
      <td>🎯 <b>Device setup</b></td>
      <td>Guided SO-101 calibration, or select a ROS 2 device integration that needs no calibration.</td>
    </tr>
    <tr>
      <td>🕹️ <b>Teleoperate</b></td>
      <td>Move a SO-101 leader, use keyboard/gamepad joint jogging, or use a ROS 2 leader. Live joint streaming.</td>
    </tr>
    <tr>
      <td>📹 <b>Record</b></td>
      <td>Capture episodes into a LeRobotDataset, with cameras.</td>
    </tr>
    <tr>
      <td>🔎 <b>Browse</b></td>
      <td>Watch the episodes of a dataset on disk — every camera, frame by frame, with a joint-motion trace. No upload required.</td>
    </tr>
    <tr>
      <td>🧠 <b>Train</b></td>
      <td>Kick off a LeRobot training job, watch logs live.</td>
    </tr>
    <tr>
      <td>🤖 <b>Run inference</b></td>
      <td>Execute a trained policy on the follower.</td>
    </tr>
    <tr>
      <td>⏪ <b>Replay</b></td>
      <td>Re-run any recorded episode.</td>
    </tr>
    <tr>
      <td>☁️ <b>Upload</b></td>
      <td>Push your dataset to the <a href="https://huggingface.co/">Hugging Face Hub</a> in one click.</td>
    </tr>
  </table>
</div>

## ROS 2 robot integrations

LeLab can use `lerobot-robot-ur` with `lerobot-teleoperator-teachbot` alongside SO-101 devices. Install both packages into the same Python environment as LeLab, following the ROS 2 prerequisites in the [integration repository](https://github.com/AvansMechatronica/my_lerobot_ros):

```bash
git clone https://github.com/AvansMechatronica/my_lerobot_ros.git
pip install -e my_lerobot_ros/lerobot-robot-ur
pip install -e my_lerobot_ros/lerobot-teleoperator-teachbot
```

Start the ROS 2 robot and Teachbot drivers before starting a LeLab session. Select **Universal Robot (ROS 2)** and **Teachbot (ROS 2)** in the device setup page; LeLab keeps their ROS connections open between teleoperation, recording, and replay sessions and closes them when the app exits.

Choose how the UR is driven with **UR control mode** in the robot profile. The default, **Direct Joint Position**, follows the Teachbot at up to about 1.5 rad/s but bypasses MoveIt Servo, so there is **no collision checking**; **MoveGroup Servo Jog** keeps collision checking but limits the robot to about 0.25 rad/s. See [control modes](https://avansmechatronica.github.io/my_lerobot_ros/documentation/movegroup_control_modes.html) for the trade-offs and settings. Switching the Teachbot off (button 1) stops the arm where it is.

## Keyboard and gamepad teleoperation

Select **Keyboard (joint jog)** or **Gamepad (joint jog)** as the teleoperator in the device setup page. These controls do not need a serial port or calibration file; connect the input device to the computer running LeLab.

For the keyboard, hold `Q/A`, `W/S`, `E/D`, `R/F`, `T/G`, and `Y/H` to jog the arm joints in opposite directions. `U/J` jogs the gripper. SO-101 uses the first five joint pairs; UR uses all six.

For a gamepad, the left and right sticks jog the first four joints, the left/right bumpers jog the fifth joint, the D-pad up/down jogs the sixth joint, and the two trigger buttons open/close the gripper. Controls for joints absent from a robot are ignored.

## Camera rotation

If a camera is mounted upside down or sideways, select its **Rotation** in the camera setup on the Calibration page.
Choose 0°, 90°, 180°, or 270° clockwise. For an upside-down wrist camera, choose 180°.

LeLab saves the rotation for each camera. Setup and teleoperation previews, recorded frames, and inference use the selected rotation.
Profiles without a rotation setting use 0°.

The resolution setting describes the camera's capture resolution. A 90° or 270° rotation swaps the output dimensions.
For example, a 640 × 480 capture becomes a 480 × 640 observation. The preview shows the complete rotated frame.

Before inference, select the same rotation used for the training dataset. Check it again if you change the camera binding.
Checkpoint image dimensions do not establish image orientation. For example, 0° and 180° have the same dimensions.
The setting applies to new observations; it does not change existing recordings or checkpoints.

## Resources

- **[LeRobot](https://github.com/huggingface/lerobot):** the underlying library — go here for everything beyond the UI.
- **[LeLab Space](https://huggingface.co/spaces/lerobot/LeLab):** try the UI in your browser.
- **[Discord](https://discord.gg/q8Dzzpym3f):** chat with the LeRobot community.
- **[CLAUDE.md](CLAUDE.md):** architecture rundown for contributors.


<div align="center">
<sub>Originally hacked together by <a href="https://www.linkedin.com/posts/nicolas-rabault-_lerobot-hackathon-lerobot-ugcPost-7341065019368828930-jTnl/">Team LeLab at the 2025 LeRobot Worldwide Hackathon 🏆</a>, now maintained by the <a href="https://huggingface.co/lerobot">LeRobot</a> team at <a href="https://huggingface.co">Hugging Face</a> with ❤️</sub>
</div>
