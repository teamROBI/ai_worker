# Custom Robot Manager

The lightweight manager runs on the Robot PC host. It serves a browser UI and
uses Docker exec to connect to ROS 2 in the `ai_worker` container. It does not
need a Cyclo Manager extension or a rebuild of the Docker image.

## Start

From the repository root on the Robot PC host, run:

```bash
custom/robot/scripts/run_custom_manager.sh
```

Open one of the HTTPS addresses printed by the script from a browser on the
robot network and trust the locally generated certificate once. No login is
required. Keep the script's terminal open and press Ctrl-C to exit. The script
can also be run by absolute path from any directory.

The manager has no access control. Any device that can reach its port can use
its robot controls, so run it only on a trusted robot network.

The launcher requires host `python3`, Docker access, and `openssl`. It keeps its
HTTPS certificate and private key under `${XDG_STATE_HOME:-~/.local/state}`;
neither key is stored in this repository. Set `CUSTOM_MANAGER_HOST` and
`CUSTOM_MANAGER_PORT` to change the bind address or port. HTTPS is needed for
browser gamepad support.

## Functions

- The Dashboard shows Robot PC health, the selected robot and LG2 leader, Docker
  containers, installed software versions, and the source update status against
  the locally fetched Git reference. Version information is read only; package
  and container registries are not queried.
  It also checks outbound HTTPS connectivity from the Robot PC every 30 seconds;
  this status reflects the host connection, not a separate check inside Docker.
- The System page groups follower/LG2/Zenoh bringup, live ROS health, a
  terminal-style view of the selected process command and its combined
  stdout/stderr as it runs, and a 3D view of the active URDF. The browser renders
  STL, OBJ, and Collada meshes from the checked-out source packages and installed
  ROS shares, including symlinked assets within the ROS workspace or an ament
  install prefix. WebGL draws the complete mesh geometry on the GPU. Package and
  file URIs work offline; the model view does not depend on a CDN.
- ROS health lists the head and wrist cameras, left/right and merged lidar
  feeds, `/joint_states`, each joint command controller route, and left/right
  battery state individually. Feed status checks the expected topic publisher;
  joint feedback also checks message freshness.
- Start SG2, SH5, or mixed SG2-left / SH5-right follower bringup, including the
  selected camera and lidar launches and optional initial pose / RViz settings.
- Start or stop the LG2 leader and Zenoh daemon.
- Choose Browser + Keyboard to set arm, head, and lift joints with a slider or
  numeric target, open or close either gripper, save named joint presets, and
  drive the mobile base from the keyboard. Arrow keys move the base linearly;
  A/D turn. Joint target and pose moves use a selectable Slow / Normal / Fast
  speed, and their trajectory duration scales with the largest requested joint
  movement. The selected speed also scales repeated jog steps.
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
- Direct wrist gyro input reads the Ally X BMI323 through Linux IIO. Run
  `custom/pc/ally/scripts/start_ally_gyro_bridge.sh` from an ai_worker checkout
  on the Ally and open this manager page in the Ally's browser. The bridge sleeps
  until the Controls page requests gyro data while an arm is selected, and stops
  sampling when control ends or the manager heartbeat is lost. Turn off HHD
  motion input while this bridge reads the sensor. Enable "Use the Ally gyro
  sensor directly" and hold
  LB or RB to rotate that wrist; live roll, pitch, and yaw rates appear below.
  HHD reads and maps the Ally gyro internally for controller motion features,
  but does not expose its raw live samples to this manager.
- MoveIt arm control uses the SG2 arm kinematics, which also match the arms in
  the SG2-left / SH5-right custom profile. SH5-only MoveIt configuration is
  not currently available.
- Start and stop the Foxglove bridge, record camera video, play saved video, and
  inspect ROS 2 topics in read-only mode. Starting Foxglove installs the
  `ros-jazzy-foxglove-bridge` package inside `ai_worker` if it is missing. That
  installation lasts for the current container; after container recreation,
  the manager installs it again the next time Foxglove starts. This requires
  outbound package-repository access from inside the container.
- The Video page shows simultaneous left-wrist, head, and right-wrist previews
  while the page is open. Preview frames are capped at 640×480 and about 2.5
  frames per second, and the ROS subscriptions stop when you leave the page or
  hide its browser tab. Recording badges identify exactly which cameras are
  being saved. Playback groups the camera files into one recording with shared
  play/pause and seek controls; old landscape wrist clips rotate at playback.
  Newly recorded wrist clips are saved in portrait orientation.
- The Git checkout includes a profile-neutral operator layout at
  `custom/robot/manager/static/foxglove_robot_operator.json`. It follows the
  active `/robot_description` and `/joint_states`, so the same layout works for
  SG2, SH5, and mixed SG2-left / SH5-right when their sensor topics are present.
  Import that local file once on each Foxglove PC; Foxglove retains the layout
  locally. After starting the bridge here, run
  `custom/pc/foxglove/scripts/connect_foxglove.sh <robot-ip>` in a terminal on
  the control PC. The launcher checks Node.js/npm dependencies and locally
  installs or refreshes the extension when required, then opens the robot
  connection in Foxglove Desktop. The launcher and the manager’s Open Foxglove
  Desktop button both use the local `foxglove://` link. The launcher supports
  `~/projects/ai_worker` and `~/ai_worker`. It also installs the official Foxglove Desktop
  `.deb` on Ubuntu/Debian if it is missing; `sudo` may ask for the PC user's
  password. Other systems need a manual Desktop install. Local extensions
  require a developer seat. See
  `custom/pc/foxglove/custom_robot_operator/README.md` for details.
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
active. Video recording saves camera video only; it does not record ROS data or
robot motion.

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
time; Gamepad mode does not use LB as a deadman because LB and RB move the lift.
Controls disarm when you leave the Controls page, the browser loses focus, or
the connection lease expires. The browser reports which event stopped them.
Keep the motion area clear and use the physical E-stop for emergency stopping.

The current SH5 hand mapping moves its 20 joints between the open posture and
their URDF limit-based closing targets. Confirm the hand's direction and range
with the robot in a clear area before using full closure; hardware behavior has
not been verified by this manager implementation.
