# Custom mixed-gripper robot package

This package keeps the local SG2 left 2F and SH5 right hand configuration
separate from the ROBOTIS packages. It depends on the official `ffw_bringup`
and `ffw_description` packages for shared nodes, launches, meshes, and URDF
components.

In [AI Worker Console](../../manager/README.md), choose **SG2 left · SH5 right**
under **Bringup → Follower profile**, then start the follower. Use the health,
log, and 3D model views to check the launch.

After entering the `ai_worker` container, build and launch the mixed-gripper
bringup with one command:

```bash
/root/ros2_ws/src/ai_worker/custom/robot/scripts/bringup_sg2l_sh5r_follower.sh
```

The script sources ROS and the workspace, builds `ffw_custom_robot` when it is
missing or its source has changed, then launches the robot. A newly recreated
container needs this first build. You can pass normal launch arguments after the
script path. Ctrl-C is forwarded to ROS launch, and the helper checks for
leftover launch processes during shutdown.

To build and launch manually from the ROS workspace root:

```bash
colcon build --packages-up-to ffw_custom_robot
source install/setup.bash
```

Launch the robot with:

```bash
ros2 launch ffw_custom_robot ffw_sg2l_sh5r_follower_ai.launch.py
```
