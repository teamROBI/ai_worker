# Custom Robot Operator for Foxglove

This local Foxglove extension adds the operator panel used by
`custom/robot/manager/static/foxglove_robot_operator.json`. It is installed
on the desktop PC running Foxglove, not in the `ai_worker` container.

## Set up and connect from the PC

Run the launcher on the control PC, from either checkout location:

```bash
cd ~/projects/ai_worker   # or: cd ~/ai_worker
custom/pc/foxglove/scripts/connect_foxglove.sh 192.168.6.2
```

The launcher checks for Foxglove Desktop, Node.js 22 or newer, and the locked
npm dependencies. If Desktop is missing on Ubuntu or Debian, it downloads the
official `.deb` and installs it with `apt`; `sudo` may ask for your password.
If Node.js is missing or too old, it installs the pinned release under
`~/.local/share/ai_worker/foxglove` without changing system packages. It runs
`npm ci` only when dependencies are missing or `package-lock.json` changed. It
builds and locally installs this extension only when it is missing or its
source changed, checks that the robot bridge is reachable, then opens the
Foxglove connection. It supports checkouts under `~/projects/ai_worker` and
`~/ai_worker`, and accepts the robot host as its argument or through
`ROBOT_IP`.

The first setup needs internet access to fetch Foxglove Desktop (if missing),
Node.js (if missing), and npm packages. Local extension installation also
requires a Foxglove developer seat. On other operating systems, install
Foxglove Desktop from <https://foxglove.dev/download>. If Foxglove was already
open while the launcher installed or refreshed the extension, restart Foxglove
and run the launcher again.

## Connect and load the operator layout

1. Start the Foxglove bridge from the Custom Robot Manager's Foxglove page.
2. Run `custom/pc/foxglove/scripts/connect_foxglove.sh <robot-ip>` in a
   terminal on the control PC. The manager page provides a copyable command
   with its current robot address. The command handles extension setup before
   opening `ws://<robot-ip>:8765`; a browser button cannot install software on
   the PC that runs Foxglove Desktop.
3. For the first setup on this PC, import
   `custom/robot/manager/static/foxglove_robot_operator.json` from this Git
   checkout using Foxglove's **Layouts → Import from file** menu. Foxglove keeps
   the imported layout locally, so this step is only needed again when the
   layout changes. This same layout follows the active robot description and
   uses the active profile's joint feedback; separate SG2, SH5, and mixed-profile
   layout files are not needed when those ROS topics stay the same.

Install the extension before importing the layout so Foxglove can resolve its
`Custom Robot Operator` panel. The layout puts the live robot model and point
cloud beside the left-wrist, head, and right-wrist camera views, with the
operator panel below them. Collapse Foxglove's global Topics sidebar when you
want more room for the robot view; a layout cannot control that application
sidebar.

## Panel functions

- Reports follower/LG2 readiness, joint-feedback freshness, camera/lidar feeds,
  left/right battery percentages, and MoveIt Cartesian availability.
- Browser + keyboard mode provides bounded joint sliders and numeric targets,
  left/right gripper targets, local named pose save/load, and arrow-key base
  movement with A/D turning.
- Gamepad mode uses the standard Xbox mapping or the raw six-axis ROG Ally X
  mapping. The left stick drives base X/Y, right stick X turns and Y moves the
  lift, D-pad moves the head, LT/RT command the left/right grippers, and LB/RB
  select left/right Cartesian arm translation. Gripper input is locked while an
  arm bumper is held and until both triggers return to release. When enabled,
  direct Ally gyro samples add mapped roll/pitch/yaw rotation while an arm is
  selected. The panel infers the manager HTTPS URL from the Foxglove connection;
  if needed, open that URL once on the PC to trust the manager's local certificate.
- The panel reads the active profile and live joint names to label the connected
  hands. The same layout works across the listed profiles when their standard
  ROS topics are active. MoveIt Cartesian jogging is supported for SG2 and the
  mixed SG2-left / SH5-right profile; on SH5-only, use Browser + Keyboard mode
  for bounded direct joint targets.
- Motion control must be explicitly enabled. The panel disarms on focus loss,
  controller disconnect, loss of state messages, or manual stop. Robot-side
  control is still subject to the manager's 1.5-second lease, fresh joint
  feedback, active controller checks, robot-description limits, follower state,
  and LG2 leader interlock.

To use direct gyro rotation, enable **Use the Ally gyro for wrist rotation** in
the gamepad panel, run `custom/pc/ally/scripts/start_ally_gyro_bridge.sh` on the
Ally, and turn off HHD motion input. The panel requests the manager's gyro stream
only while LB/RB selects an arm, then closes it on release or stop. The manager
maps the axes with the same tested roll/pitch/yaw convention as its Controls
page. The Foxglove extension receives only gyro samples; all robot commands
still go through the restricted manager operator topic.

The manager-owned Foxglove bridge exposes only the TF, joint feedback, robot
description, merged point cloud, three camera feeds, and operator status topics
needed by this view. It accepts client-published commands only on
`/custom_robot_manager/operator_command`. The manager forces the source to
`foxglove` and validates each request through the same control methods used by
its browser UI. If another bridge is already listening, stop it and start the
bridge from the manager so its topic restrictions apply. Run Foxglove only on a
trusted robot network. Never publish directly to actuator/controller topics
from Foxglove.
