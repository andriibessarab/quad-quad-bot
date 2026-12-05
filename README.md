<p>
  <img src="media/logo_and_name.png" alt="logo" height="120"/>
</p>

<hr/>

## About

**Quad-Quad Bot** is a desktop-sized quadruped robot I designed, built, and programmed solo, from a SolidWorks assembly to a 3D-printed, hand-wired robot with 12 Feetech STS3215 serial bus servos and a Raspberry Pi 5.

- **Mechanical** — designed in SolidWorks and 3D printed on a Bambu P1S, with PLA+ for the body and TPU for the feet.
- **Electronics** — a 3S LiPo powers everything. The servo signal lines are daisy-chained to a Waveshare bus servo adapter.
- **Software** — a 7-package C++ ROS 2 Jazzy workspace. One launch argument runs the same gait planner and controllers in Gazebo or on the real robot, through a custom `ros2_control` hardware plugin.
  - **Gait planner** — runs at 100 Hz and turns velocity commands into per-foot steps from the robot's geometry, with Bézier swing paths and per-leg phase offsets for crawl and trot, so the robot walks and turns.
  - **Inverse kinematics** — closed-form 3-DOF leg IK that I derived geometrically, which clamps unreachable and singular targets to safe poses.
  - **Hardware interface** — drives all 12 servos over a 1 Mbps UART bus with synchronized writes, per-cycle joint and speed clamping, and position, velocity, and load readback. On startup it health-checks every servo, seeds commands from the current pose so no joint snaps, and writes EEPROM limits only when they change.

<i>Status: paused since July 2026. Crawl and trot gaits were validated in Gazebo, and the real robot walks with a teleoperated crawl, forward, backward, and turning. Next steps would be: closed-loop gait control, a new CAD design, an IMU, and vision.</i>

<hr/>

## Gallery

<table>
  <tr>
    <td align="center" width="50%">
      <img src="media/current_cad_body.png" alt="CAD render" style="width:360px;height:240px;object-fit:cover;"/>
      <br/><br/><b>CAD Model</b>
    </td>
    <td align="center" width="50%">
      <img src="media/gazebo_trot.gif" alt="Gazebo simulation" style="width:360px;height:240px;object-fit:cover;"/>
      <br/><br/><b>Gazebo Trot</b>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="media/physical.jpeg" alt="Physical robot" style="width:360px;height:240px;object-fit:cover;"/>
      <br/><br/><b>Assembled Robot</b>
    </td>
    <td align="center" width="50%">
      <img src="media/crawl_walk_demo.gif" alt="Walk Demo" style="width:360px;height:240px;object-fit:cover;"/>
      <br/><br/><b>Crawl Demo</b>
    </td>
  </tr>
</table>

<hr/>

## Repository Structure

```
quad-quad-bot/
├── ros2_ws/         # ROS 2 workspace — all software (nodes, controllers, bringup, tools)
├── design/
│   ├── cad/         # SolidWorks source files
│   └── slicer/      # 3D print slicer projects
└── media/           # Images and demo GIFs
```

<hr/>

## Quick Start

Requires ROS 2 Jazzy and Gazebo Harmonic (on the robot, this runs on a Raspberry Pi 5).

```bash
git clone --recurse-submodules https://github.com/andriibessarab/quad-quad-bot.git
cd quad-quad-bot/ros2_ws
rosdep install --from-paths src --ignore-src -y
./scripts/build.sh
source install/setup.bash

ros2 run bot_bringup launch_sim    # Gazebo simulation
ros2 run bot_bringup launch_real   # real robot (servo adapter on /dev/ttyACM0)
```

**Controls (Xbox):** hold **RB** (deadman) and use the **right stick** — up/down to walk forward/back, left/right to turn.

See [`ros2_ws/src/README.md`](ros2_ws/src/README.md) for a package overview and [`ros2_ws/scripts/README.md`](ros2_ws/scripts/README.md) for build and lint scripts.

<hr/>

<p><sub>Built by <a href="https://github.com/andriibessarab">Andrii Bessarab</a></sub></p>
