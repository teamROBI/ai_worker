# Robot — Jetson Orin

The active onboard customization is grouped by purpose:

- `bringup/ffw_custom_robot/`: independent mixed-gripper robot package.
- `manager/`: lightweight browser manager for bringup, status, controls, video,
  Foxglove, and ROS topic inspection.
- `scripts/`: robot-side bringup and manager launchers.

Run the web manager on the Robot PC host (outside the Docker container):

```bash
custom/robot/scripts/run_custom_manager.sh
```

See the [manager guide](manager/README.md) for its browser URL, access token,
supported functions, and behavior alongside the official Cyclo Manager.

After entering the `ai_worker` container, build and launch with one command:

```bash
/root/ros2_ws/src/ai_worker/custom/robot/scripts/bringup_sg2l_sh5r_follower.sh
```

The script builds the custom package on first use in a container or after its
source files change, then skips the build when it is current. Run it after
recreating the container because build and install artifacts are container-local.
It starts the SG2 left / SH5 right bringup with the normal launch defaults and
forwards Ctrl-C to ROS launch, then checks for leftover launch processes.
See the [bringup package](bringup/ffw_custom_robot/README.md) for setup and launch
details. Use official ROBOTIS VR support; the previous custom package is retained
in [archive](../archive/README.md) and excluded from normal builds.

Recording uses the same implementation on either machine. From the repository
root in a sourced ROS shell on the robot:

```bash
python3 custom/shared/record/record_cameras_headless.py my_episode
```

Recordings go to `custom/shared/record/videos/` on the machine running the script.
See the [recording guide](../shared/record/README.md) for dependencies and network setup.
