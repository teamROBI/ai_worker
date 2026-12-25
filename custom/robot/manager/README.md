# AI Worker Console

AI Worker Console runs on the Robot PC host and connects to ROS 2 in the
`ai_worker` container through Docker. It supports SG2, SH5, and the mixed
SG2-left / SH5-right setup. Use the HTTPS dashboard in a browser or in the
[Ubuntu desktop app](../../pc/manager-app/README.md).

## Start

For a manual session, run the launcher from the repository root on the Robot PC host.

```bash
custom/robot/scripts/run_custom_manager.sh
```

Open one of the HTTPS addresses printed by the script in a browser on the
robot network. The default port is `8443`. Trust the robot's locally generated
certificate before connecting. Keep the terminal open and press Ctrl-C to exit.
You can also run the launcher by absolute path.

Run the console on a trusted robot network. Any device that can reach the
console port can use its robot controls. Submit commands from the console's
own HTTPS page.

The launcher requires host `python3`, Docker access, and `openssl`. It keeps its
HTTPS certificate and private key under `${XDG_STATE_HOME:-~/.local/state}`;
neither key is stored in this repository. Set `CUSTOM_MANAGER_HOST` and
`CUSTOM_MANAGER_PORT` to change the bind address or port. HTTPS is needed for
browser gamepad support.

## Managed service

Install the systemd user service on the robot to let the console run
independently of an SSH terminal. Run the installer from the repository root
as the user that runs Docker and accepts your SSH connection.

~~~bash
custom/robot/manager/install_service.sh
systemctl --user start ai-worker-robot-manager.service
~~~

Use `systemctl --user stop ai-worker-robot-manager.service` to stop it and
`journalctl --user -u ai-worker-robot-manager.service` to view its logs.
To set `CUSTOM_MANAGER_HOST` or `CUSTOM_MANAGER_PORT` for the service, put
one `NAME=value` assignment per line in
`~/.config/ai-worker-robot-manager/manager.env`. If you use `XDG_CONFIG_HOME`,
put the file under that directory. Restart the service to pick up configuration
and server changes after updating the robot checkout. Rerun the installer if
the checkout moves or the service unit changes.

The [Ubuntu desktop app](../../pc/manager-app/README.md) can start, stop, and
restart this same service over SSH. Its **Open offline preview** button loads
the bundled dashboard with sample data before connecting to a robot.

## Display layouts

Choose **Layout → Mobile** on an Ally, tablet, or phone. **Auto** uses Mobile
for narrow or short viewports and compact touch screens. Choose **Desktop**
to use the full panels. The manager saves this preference for the current
browser or desktop app.

Mobile puts navigation along the bottom in portrait and on the side on short
landscape screens. **Bringup** groups **Services**, **Health**, **Logs**, and
**3D model** so you can check the robot after a launch. **Controls** gives joints,
grippers, poses, and base keys their own views and keeps **Stop and disable**
visible as you scroll. **Video** has **Live**, **Record**, and **Library** views.
Choosing a single live camera sends image data only for that camera.

## Functions

- **Home** shows the follower profile, LG2 leader state, joint feedback, and
  robot PC metrics. **Software** lists Docker containers, installed software
  versions, and source update status from the locally fetched Git tracking
  reference. The console checks outbound HTTPS from the robot PC every 30 seconds.
- **Bringup** groups follower, LG2, and Zenoh start and stop controls, ROS health, a
  terminal-style view of the selected process command and its combined
  stdout/stderr as it runs, and a 3D view of the active URDF. Scroll up or turn
  off **Follow output** to read earlier logs. In the 3D view, drag or use the
  arrow keys to orbit, and scroll or press +/− to zoom. The browser renders
  STL, OBJ, and Collada meshes from the checked-out source packages and installed
  ROS shares, including symlinked assets within the ROS workspace or an ament
  install prefix. WebGL draws the complete mesh geometry on the GPU. Package and
  file URIs work offline; the model view does not depend on a CDN.
- **Bringup → Health** lists the head and wrist cameras, left/right and merged
  lidar feeds, `/joint_states`, joint command routes, and both battery
  percentages. It flags missing or stale battery data. Feed status checks the
  expected ROS publishers, and the joint check also reads message freshness.
- Start SG2, SH5, or mixed SG2-left / SH5-right follower bringup, including the
  selected camera and lidar launches and optional initial pose / RViz settings.
- Start or stop the LG2 leader and Zenoh daemon.
- **Bringup → VR teleop** starts the official motion controller in `ai_worker`
  and the VR publisher in the `robotis-applications` container with one button;
  **Stop VR** stops both. The follower must be running. Choose the **VR mode**:
  SG2 uses Quest controllers and SH5 uses hand tracking; the card preselects one
  from the follower profile. On the mixed setup, SG2 mode leaves the right hand
  still and SH5 mode leaves the left gripper still, and the motion controller's
  collision model never includes the right hand. Open the address on the card in the Quest browser,
  press **Enter VR**, then engage with the gesture the card describes. Stop the
  LG2 leader and manual controls first. A VR publisher or motion controller
  started by hand must be stopped before the console starts its own.
- Choose Browser + Keyboard to set arm, head, and lift joints with a slider or
  numeric target, open or close either gripper, save named joint presets, and
  drive the mobile base from the keyboard. Arrow keys move the base linearly;
  A/D turn. Joint target and pose moves use a selectable Slow / Normal / Fast
  speed, and their trajectory duration scales with the largest requested joint
  movement. The selected speed also scales repeated jog steps. Saved poses are
  grouped by profile and stored in `custom/robot/manager/state/joint_presets.json`
  on the robot PC.
- Choose Gamepad as the other control mode. The left stick drives linear X/Y;
  diagonal stick movement is combined and speed-limited. Right-stick X turns
  the base and right-stick Y moves the lift with the same continuous setpoint
  behavior as the official LG2 leader. The D-pad streams head movement. LT/RT
  set the left/right gripper position in base mode; they are ignored while
  LB/RB selects an arm to prevent unintended gripper commands.
  With LB or RB held, the sticks control that arm in Cartesian X/Y/Z after
  MoveIt starts. The browser polls gamepad input at 25 Hz; each arm update still
  makes a MoveIt IK request. It publishes short joint trajectories with bounded
  endpoint velocities and seeds each IK request from the previous joint target.
  Smoothness is still limited by per-update IK latency; a full MoveIt Servo path
  is a future improvement.
- Direct wrist gyro input reads the Ally X BMI323 through Linux IIO. Follow the
  [Ally gyro guide](../../pc/ally/README.md) to start the bridge and disable HHD
  motion input while it runs. Enable **Use the Ally gyro sensor directly** in
  Gamepad and hold LB or RB to select a wrist. The panel shows live roll, pitch,
  and yaw rates and stops sampling when control ends or its heartbeat expires.
- MoveIt arm control uses the SG2 arm kinematics, which also match the arms in
  the SG2-left / SH5-right custom profile. SH5-only MoveIt configuration is
  not currently available.
- Use **Remote Ops** to start the Foxglove bridge and open the operator workspace.
  Starting the bridge installs the
  `ros-jazzy-foxglove-bridge` package inside `ai_worker` if it is missing. That
  installation lasts for the current container; after container recreation,
  the manager installs it again the next time Foxglove starts. This requires
  outbound package-repository access from inside the container.
- **Video** previews the left wrist, head, and right wrist at up to 640×480 and
  about 2.5 frames per second. ROS preview subscriptions expire a few seconds
  after the last visible live view stops polling. Recording badges identify the
  selected cameras. **Library** groups their videos with shared playback and
  seek controls. New wrist recordings use portrait orientation, and the player
  rotates older landscape clips. See the [recording guide](../../shared/record/README.md).
- **ROS Topics** shows topic types and publisher and subscriber counts. Use
  **Inspect** to read the latest message for supported types. Use Foxglove for
  image, lidar, and point-cloud visualization.
- The Git checkout includes a profile-neutral operator layout at
  `custom/robot/manager/static/foxglove_robot_operator.json`. It follows the
  active `/robot_description` and `/joint_states`, so the same layout works for
  SG2, SH5, and mixed SG2-left / SH5-right when their sensor topics are present.
  Import that local file once on each Foxglove PC; Foxglove retains the layout
  locally. After starting the bridge here, run
  `custom/pc/foxglove/scripts/connect_foxglove.sh <robot-ip>` in a terminal on
  the control PC. The launcher checks Node.js/npm dependencies and locally
  installs or refreshes the extension when required, then opens the robot
  connection in Foxglove Desktop. After setup, **Open Foxglove Desktop** opens
  the local `foxglove://` link. The launcher supports
  `~/projects/ai_worker` and `~/ai_worker`. It also installs the official Foxglove Desktop
  `.deb` on Ubuntu/Debian if it is missing; `sudo` may ask for the PC user's
  password. Other systems need a manual Desktop install. Local extensions
  require a developer seat. See
  the [Foxglove operator guide](../../pc/foxglove/custom_robot_operator/README.md)
  for details.
  It arranges the live URDF and lidar point cloud on the left. On the right,
  the left and right wrist views sit side by side above the full-width head
  camera. The operator panel is below. Wrist camera images are rotated for
  portrait viewing and to keep them upright. The panel shows
  feedback and sensor health alongside bounded joint and gripper controls,
  local named poses, keyboard base control, and
  gamepad base/lift/head/gripper/Cartesian controls. When enabled, the panel
  also streams mapped Ally gyro RPY data while LB/RB selects an arm. Run
  `custom/pc/ally/scripts/start_ally_gyro_bridge.sh` on the Ally and turn off
  HHD motion input. The extension infers the manager HTTPS URL from the active
  Foxglove connection; trust that local certificate in the PC browser if the
  stream cannot connect. The manager accepts this stream request as sample-only
  access and still routes every robot command through the existing lease and
  validation checks.
  The manager-owned bridge exposes the TF, joint, robot-description, point-cloud,
  camera, and operator-state topics used by this layout. It allows client
  publishing only to `/custom_robot_manager/operator_command`; the manager
  forces Foxglove commands through its existing lease, readiness, topic-route,
  and robot-limit checks. Start the bridge through this manager so those
  restrictions are applied.
  In Foxglove, choose Layouts → Import from file and select the JSON from the
  Git checkout, then open the imported layout. Re-import only after we update it.

Camera, lidar, and topic health depend on the corresponding ROS publishers being
active. Video recording saves the selected camera feeds under the shared recording
directory on the robot PC.

ROBOTIS documents Zenoh startup before robot bringup and uses the
`zenoh_daemon` container when Cyclo Manager is installed. This manager detects
that container first and starts it before follower or LG2 bringup; if it is not
present, it starts `rmw_zenohd` inside `ai_worker`.
[ROBOTIS bringup guide](https://docs.robotis.com/docs/systems/aiworker/quick_start_guide/bringup/)
and [CLI bringup guide](https://docs.robotis.com/docs/systems/aiworker/quick_start_guide/in_depth_guide/cli_bringup_teleoperation/).

## Cyclo Manager coexistence

The manager detects the official `ai_worker_bringup` and `avatar_bringup` s6
services and displays their status and logs. It will not start a second follower
or LG2 leader over an active official service. Use the manager's stop controls
before starting a manager-owned replacement. Exiting the manager stops only
processes it started; an official service already running under Cyclo Manager is
left running.

The mixed follower launch uses
`custom/robot/scripts/bringup_sg2l_sh5r_follower.sh`. That script builds the
custom ROS package when its sources are new or the container build is missing,
then skips the build while the package remains current.

## Controls and safety

Browser + Keyboard and Gamepad are separate control modes. Enable one mode at a
time. In Gamepad mode, LB and RB select an arm, and the right stick moves the
lift while neither arm is selected.
Controls disarm when you leave the Controls page, the browser loses focus, or
the 1.5-second robot-side control lease expires. The browser reports which event
stopped them.
**Stop and disable** commands zero base velocity and holds previously commanded
joints at their latest fresh positions. The browser reports joints the bridge
could not send a hold command for, including when feedback is stale.
Keep the motion area clear and use the physical E-stop for emergency stopping.

The current SH5 hand mapping moves its 20 joints between the open posture and
their URDF limit-based closing targets. Confirm the hand's direction and range
with the robot in a clear area before using full closure; hardware behavior has
not been verified by this manager implementation.
