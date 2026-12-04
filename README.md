# Katana 400 in Gazebo with ROS 2: inverse kinematics (KKMM4833)

ROS 2 **Humble** + **Gazebo Fortress** or ROS 2 **Jazzy** + **Gazebo Harmonic** package for the Neuronics Katana 400 (6M90A, angle gripper) arm,
written for the KKMM4833 Manufacturing Automation lecture on inverse kinematics (Topic 9).
It follows the earlier ROS 1 package [katana400](https://github.com/UKMFKABRR/katana400) (same robot, same
joint names) but runs in simulation and adds a closed-form inverse kinematics (IK) solver that students
can check by hand.

| What | Where |
|---|---|
| Kinematics (FK + closed-form IK, pure Python) | `katana400_ros2/katana400_ros2/kinematics.py` |
| Move the tool to (x, y, z) | `ros2 run katana400_ros2 ik_move` |
| Visit the lecture's example points | `ros2 run katana400_ros2 ik_demo` |
| Print joint angles and the FK tool position | `ros2 run katana400_ros2 fk_monitor` |
| GUI controller (same PC or a second PC) | `ros2 run katana400_ros2 katana_gui` |
| Network setup for two PCs (by IP address) | `ros2 run katana400_ros2 network_setup` |
| Robot model (Katana 6M90A meshes, ros2_control) | `katana400_ros2/urdf/katana400.urdf.xacro` |
| Controllers | `katana400_ros2/config/katana400_controllers.yaml` |
| Gazebo launch | `katana400_ros2/launch/katana400_gazebo.launch.py` |

## 1. Install (Ubuntu 24.04 with ROS 2 Jazzy already installed)

```bash
sudo apt update
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers \
                 ros-jazzy-xacro ros-jazzy-robot-state-publisher python3-colcon-common-extensions \
                 python3-tk
```

`ros-jazzy-ros-gz` installs Gazebo Harmonic, the Gazebo version paired with Jazzy.

### ROS 2 Humble (Ubuntu 22.04)

Install the Humble versions instead. They install Gazebo Fortress, the Gazebo version paired with Humble:

```bash
sudo apt update
sudo apt install ros-humble-ros-gz ros-humble-gz-ros2-control ros-humble-ros2-controllers \
                 ros-humble-xacro ros-humble-robot-state-publisher python3-colcon-common-extensions \
                 python3-tk
```

Then use every command below as written, but with `source /opt/ros/humble/setup.bash` in place of
`source /opt/ros/jazzy/setup.bash`.

## 2. Build

```bash
mkdir -p ~/katana_ws/src
cd ~/katana_ws/src
git clone https://github.com/UKMFKABRR/2026katana400.git
cd ~/katana_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

## 3. Run

Terminal 1: Gazebo, the robot and its controllers

```bash
source /opt/ros/jazzy/setup.bash
source ~/katana_ws/install/setup.bash
ros2 launch katana400_ros2 katana400_gazebo.launch.py
```

The arm appears in a ready pose: upper arm vertical (θ2 = 90°), forearm and wrist horizontal (θ3 = −90°),
gripper pointing down, tool at (286.3, 0, 241.0) mm.

No graphics card or remote machine? Run the simulation without the Gazebo window:

```bash
ros2 launch katana400_ros2 katana400_gazebo.launch.py gz_args:="-s -r -v 1 empty.sdf"
```

Terminal 2 (and every new terminal): source both setup files first

```bash
source /opt/ros/jazzy/setup.bash
source ~/katana_ws/install/setup.bash

ros2 run katana400_ros2 fk_monitor                     # leave running: prints joints and tool position

ros2 run katana400_ros2 ik_move --ros-args -p x:=300.0 -p y:=200.0 -p z:=50.0
ros2 run katana400_ros2 ik_move --ros-args -p x:=250.0 -p y:=250.0 -p z:=60.0 -p elbow:=up
ros2 run katana400_ros2 ik_demo                        # the lecture's points, then home

ros2 run tf2_ros tf2_echo world katana_gripper_tool_frame   # tool pose from TF (metres)
```

`ik_move` parameters: `x`, `y`, `z` in **mm** (world frame, z from the table), `pitch` in degrees
(gripper direction, default `-90` = straight down), `elbow` = `auto` | `up` | `down`, `duration` in s.
It prints every IK solution, whether it is inside the joint limits and its FK check, then sends the chosen
one to `/arm_controller/joint_trajectory`.

## 4. Test the kinematics

```bash
cd ~/katana_ws
colcon test --packages-select katana400_ros2
colcon test-result --verbose
```

The tests check that (a) IK followed by FK returns the target, (b) the FK equals the Katana manufacturer's
forward kinematics (KNI 4.3.0, `Kinematics6M90G::directKinematics`) for 5000 random poses, (c) the URDF joint
chain gives the same tool position as `kinematics.py`, and (d) the lecture's worked example is reproduced.

## 5. GUI controller, on the same PC or from a second PC

`katana_gui` is a desktop window for the same tasks as `ik_move`:

- **Cartesian target (IK)**: type x, y, z (mm) and the gripper pitch, press **Solve IK**, see the IK steps and every
  solution with its joint-limit check and FK check, select one and press **Send selected**. Buttons load the lecture's targets.
- **Joint sliders (FK)**: move θ1 … θ5 inside their limits, see the FK tool position, press **Send joints**.
- **Robot now**: live joint angles and tool position from `/joint_states`, plus a connection indicator.

On the simulation PC itself, open a new terminal, source both setup files and run:

```bash
ros2 run katana400_ros2 katana_gui
```

### Two PCs: simulation on PC A, GUI on PC B

Both PCs need the **same ROS 2 version** (both Humble or both Jazzy), must be on the **same network**, and must have
this repository built (sections 1 and 2; PC B needs only ROS 2, `python3-tk` and colcon, Gazebo is not required there).

1. Find each PC's IP address with `hostname -I`, for example PC A = `192.168.1.10`, PC B = `192.168.1.20`.
2. On **both** PCs, run once with both addresses (same order, same domain number):

   ```bash
   ros2 run katana400_ros2 network_setup --peers 192.168.1.10 192.168.1.20 --domain 30
   ```

   This writes `~/.ros/katana_fastdds.xml` (Fast DDS looks for the other PC at these IP addresses, so it also
   works where multicast is blocked) and `~/.ros/katana_network.bash` (sets `ROS_DOMAIN_ID`, the Fast DDS middleware
   and the profile file).
3. In **every** terminal on both PCs, load ROS 2, the workspace and the network settings:

   ```bash
   source /opt/ros/humble/setup.bash          # or jazzy
   source ~/katana_ws/install/setup.bash
   source ~/.ros/katana_network.bash
   ```

4. PC A: `ros2 launch katana400_ros2 katana400_gazebo.launch.py`
5. PC B: check that PC A is visible with `ros2 topic list` (you should see `/joint_states` and
   `/arm_controller/joint_trajectory`), then run `ros2 run katana400_ros2 katana_gui`.
   The indicator at the top left turns green when the simulation is found.

The command-line tools work across the network too, e.g. `ros2 run katana400_ros2 ik_move ...` on PC B.

If PC B cannot see PC A:

- `ping` the other PC. If ping fails, fix the network first.
- Campus or public Wi-Fi often blocks traffic between devices (client isolation). Use a lab router, an Ethernet
  switch or a phone hotspot.
- A virtual machine needs a **bridged** network adapter (not NAT). On WSL 2, use mirrored networking or a native Ubuntu.
- If the firewall is on (`sudo ufw status`), allow the other PC: `sudo ufw allow from 192.168.1.20` on PC A and
  `sudo ufw allow from 192.168.1.10` on PC B.
- Check that both PCs show the same `ROS_DOMAIN_ID` (`echo $ROS_DOMAIN_ID`) and that you sourced
  `~/.ros/katana_network.bash` in that terminal, including the terminal running the simulation.

To stop using the network settings, open a new terminal and do not source `katana_network.bash`.

## Kinematic model

Dimensions from the Katana kinematics library KNI 4.3.0 (`Link_length_90A_G`) and katana_description:

| Symbol | Value | Meaning |
|---|---|---|
| D1 | 201.5 mm | table to shoulder (joint 2) axis |
| L2 | 190.0 mm | upper arm, joint 2 to joint 3 |
| L3 | 139.0 mm | forearm, joint 3 to joint 4 |
| L4 | 147.3 mm | joint 4 to wrist-roll centre, along the arm |
| L5 | 150.5 mm | angle gripper, wrist-roll centre to tool point, perpendicular to L4 |

Joint angles (degrees): θ1 base pan; θ2 upper-arm elevation above horizontal; θ3 elbow and θ4 wrist pitch,
each relative to the previous link, positive = up; θ5 wrist roll (θ5 = 0: gripper in the arm plane, pointing
90° clockwise from link 4). Zero pose: arm stretched horizontally along +x, gripper pointing down.
Joint 4 turns the same way as joints 2 and 3 in this package, so its sign is opposite to the ROS 1
katana_description.

IK (θ5 = 0), as taught in the lecture:

1. θ1 = atan2(y, x), r = √(x² + y²), h = z − D1
2. ψ = pitch + 90° (pitch of link 4). Step back to joint 4:
   r_w = r − L5 cos(pitch) − L4 cos ψ,  h_w = h − L5 sin(pitch) − L4 sin ψ
3. Two-link IK with L2, L3: cos θ3 = (r_w² + h_w² − L2² − L3²) / (2 L2 L3), θ3 = atan2(±√(1 − cos²θ3), cos θ3),
   θ2 = atan2(h_w, r_w) − atan2(L3 sin θ3, L2 + L3 cos θ3)
4. θ4 = ψ − θ2 − θ3

The solver also returns the two "reach-over" solutions (θ1 + 180°); `auto` picks the first solution inside
the joint limits in the order front elbow-up, front elbow-down, reach-over elbow-up, reach-over elbow-down.

Notes: the visual and collision meshes and the inertial values are those of the Katana 6M90A in
`katana_description` ([uos/katana_driver](https://github.com/uos/katana_driver), GPL, see
`katana400_ros2/meshes/katana/README.md`). The joint frames follow `katana_description` with this package's sign
conventions (θ1–θ3 = j1–j3, θ4 = −j4, θ5 = j5 − 180°). The effort limits are raised so the simulated arm can
hold itself. The gripper fingers are shown at a fixed opening and are not actuated.
