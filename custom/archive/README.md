# Retired custom code

Sources and supporting assets are preserved here for reference, grouped by
device and purpose. The active setup uses ROBOTIS support for VR and navigation
and the [AI Worker Console desktop app](../pc/manager-app/README.md) for launch
and offline preview on Ubuntu.

| Location | Contents |
| --- | --- |
| [robot/teleop/ffw_teleop_vr](robot/teleop/ffw_teleop_vr/README.md) | Custom VR package, including publisher, consumer, IK and launch files |
| [pc/map_nav](pc/map_nav/README.md) | Custom navigation scripts, parameters, maps and waypoints |
| [pc/deployment](pc/deployment/README.md) | Sync helper for the retired VR package |
| [pc/control](pc/control/) | Retired Ubuntu Start and Stop shortcut scripts, icons, and launcher mockup |

`COLCON_IGNORE` excludes this entire tree from normal Colcon package discovery
and builds. Keep that marker tracked. Archived documentation contains historical
setup and launch instructions. Follow the active device guides for current setup.
The private VR TLS key remains ignored.
