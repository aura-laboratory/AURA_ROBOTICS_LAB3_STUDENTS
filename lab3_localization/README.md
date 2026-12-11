# Lab 3 — Particle filter localization with ROS 2

Where is the robot if three corridors look alike? In this lab, the robot knows the floor plan but starts with an unknown position and heading. A particle filter uses wheel encoders and a 360° lidar (36 beams, 3.5 m maximum range) to track plausible poses as the robot moves. Compare the filter's estimate with the simulated robot in RViz2.

[Greek assignment and submission requirements](ASSIGNMENT_EL.md)

## Setup

From the repository root, run:

```bash
cd lab3_localization
```

### Docker on Linux or Windows with WSL2

On Linux, start Docker Engine and use a graphical session with X11 or XWayland. On Windows, start Docker Desktop, enable your Ubuntu distribution under **Settings → Resources → WSL Integration**, and select **Apply & restart**. Open Ubuntu from Windows Command Prompt:

```cmd
wsl --list --verbose
wsl -d Ubuntu-24.04
```

Run the remaining commands inside Linux or Ubuntu on WSL2. Check that `docker version` shows both a client and a server. For RViz2, `echo "$DISPLAY"` should print a display address. Windows uses WSLg for the graphical window.

From the lab folder, build the image. It includes ROS 2 Jazzy, the lab messages, RViz2, and the playback controls.

```bash
bash install_lab3.sh --docker
```

### Native Ubuntu 24.04

With ROS 2 Jazzy installed, run the installer from the lab folder. It installs the remaining dependencies and builds the lab messages and playback plugin.

```bash
bash install_lab3.sh
```

For native runs, omit `--docker` from the examples below.

## Inspect the ROS 2 messages

To print one synchronized snapshot of the wheel, lidar, true pose, and particle data without opening RViz2:

```bash
bash run_lab3.sh --docker --seed 4 --no-rviz --inspect-topics
```

The standard run prints the snapshot at step 1 during the weight update. Headless playback skips the display delay. Press **Ctrl+C** to exit when finished.

To inspect live topics, keep the lab running. For Docker, use `docker ps` in a second terminal and open a shell with `docker exec -it CONTAINER_ID bash`, replacing `CONTAINER_ID` with the running lab container's ID. Inside that shell, run:

```bash
source /opt/ros/jazzy/setup.bash
source /opt/aura-lab3/install/local_setup.bash
```

For a native run, open a second terminal in the lab folder and run:

```bash
source /opt/ros/jazzy/setup.bash
source .aura_runtime/install/local_setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

In either shell, list the topics and read the latest pose estimate:

```bash
ros2 topic list -t | grep '^/lab3/'
ros2 topic echo /lab3/estimated_pose --once --qos-durability transient_local
```

| Topic | Contents |
|---|---|
| `/lab3/sensors` | Wheel increments, lidar beams, and optional compass measurement |
| `/lab3/particles` | Particle poses and weights, step and stage, and scan likelihoods during the weight update |
| `/lab3/estimated_pose` | Filter estimate as a `geometry_msgs/msg/PoseStamped` in the map frame |
| `/lab3/actual_pose` | True robot pose for comparison |
| `/lab3/playback_state` | Current step, stage, and playback status |

## Troubleshooting

- **Docker cannot reach the server.** Start Docker Engine or Docker Desktop. On WSL2, check integration for the distribution shown by `wsl --list --verbose`, then rerun `docker version` inside Ubuntu.
- **RViz2 cannot open a window.** Check `echo "$DISPLAY"` and `ls /tmp/.X11-unix` in the terminal that launches the lab. Use a WSLg or X11/XWayland session for graphics, or run with `--no-rviz --inspect-topics` for terminal output.
- **ROS reports missing message fields or a missing playback plugin.** Rerun the installer for your setup from the current lab folder, then relaunch the lab.
