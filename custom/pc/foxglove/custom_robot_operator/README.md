# Custom Robot Operator for Foxglove

This local Foxglove extension adds the operator panel used by
`custom/robot/manager/static/foxglove_robot_operator.json`. It is installed
on the desktop PC running Foxglove, not in the `ai_worker` container.

## Install on the PC

From this directory, run:

```bash
npm ci
npm run build
npm run local-install
```

Restart Foxglove Desktop if it was open. Local extension installation requires
a Foxglove developer seat. The first `npm ci` needs access to the npm package
registry; afterward the extension source and build can be reused offline on
that PC.

## Connect and load the operator layout

1. Start the Foxglove bridge from the Custom Robot Manager's Foxglove page.
2. Click **Connect Foxglove Desktop** in the manager; it opens Foxglove with the
   robot's `ws://<robot-ip>:8765` connection filled in.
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
