# spine_surgery_robot

ROS 2 (Humble) stack for an Elfin10 arm that aligns a tool on a pedicle screw planned in
IntraopPlanner (3D Slicer), tracked by an Aimooe optical camera.

| Package | What it does |
|---|---|
| `spine_interfaces` | Messages and the `AlignToTrajectory` action |
| `spine_camera_lock` | Locates the camera in the robot base frame from a tool on the end effector |
| `spine_controller` | MPC tracker: target pose → MoveIt Servo twists |
| `spine_align` | Align executive: approach, align, hold, retract |
| `slicer_bridge` | TCP/JSON link to Slicer (port 18950), gated by the dashboard |
| `spine_gui` | Dashboard server and Qt client with the Slicer panel |
| `spine_bringup` | `spine_align.launch.py` starts everything |

## Build

```bash
cd ~/faaiq/spine_robot_ws/src
vcs import < spine_surgery_robot/dependencies.repos
cd .. && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
```

Build the controller in Release: a debug MPC cannot hold 100 Hz.

## Run

```bash
ros2 launch spine_bringup spine_align.launch.py          # camera:=false / robot:=false for bench tests
```

`spine_bringup/config/spine_bringup.yaml` chooses simulation or hardware and the camera lock tool.
