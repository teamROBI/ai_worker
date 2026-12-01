# AI Worker Console for Ubuntu

The Ubuntu app displays the robot's HTTPS dashboard in one window. Its
**Service** menu manages the console service over SSH, and **Open offline
preview** runs the bundled dashboard with simulated data.

## Ubuntu control PC setup

Build on a matching Ubuntu `amd64` or `arm64` system with Node.js 22.12 or later,
npm, and `dpkg-deb`. From this checkout, run the following commands.

~~~bash
cd custom/pc/manager-app
./build_deb.sh
version="$(node -p 'require("./package.json").version')"
sudo apt install "./dist/ai-worker-robot-manager_${version}_$(dpkg --print-architecture).deb"
~~~

Open **AI Worker Console** from the Ubuntu app grid. After an upgrade, close the
old app window and reopen it to load the new package. The installed package is
named `ai-worker-robot-manager` so upgrades reuse the existing launcher and
connection profile.

## Offline preview

Select **Open offline preview** on the robot connection screen or from the
**Service** menu. You can open it while the connection check is in progress.
The preview runs locally with sample bringup, health, 3D model, camera views,
recording playback, and simulated controls. The toolbar shows **Offline
preview**. Use the dashboard's **Layout** picker to test Mobile or Desktop.
Select **Exit preview** to return to the connection screen or live dashboard.

The preview uses the dashboard bundled with the installed package. Rebuild
and install the package to pick up local dashboard changes.

## Robot PC setup

On the robot host, use the same account that runs Docker and accepts your SSH
connection. Run the installer from the AI Worker checkout.

~~~bash
custom/robot/manager/install_service.sh
~~~

The installer registers a systemd user service and enables lingering so the
service can run after SSH disconnects. Use the current checkout on the robot.
If a manual console session is already using the port, stop it with Ctrl-C
before starting the managed service.

## Connect to the robot

The app defaults to the SSH alias `ai_worker` and `https://192.168.6.2:8443`.
Set a different SSH destination or HTTPS address under **Connection settings**.

Use SSH key authentication. Before the first connection, connect with
`ssh ai_worker` (or your own destination) and verify the robot’s SSH host key.
If your key has a passphrase, unlock it in your SSH agent first. The app
verifies the dashboard using the robot’s public certificate retrieved over SSH.
Use an IP address or hostname covered by that certificate.

Tap **Start console** to open the dashboard. **Service → Stop console** stops
the service and the ROS processes it started. You can also restart it or read
its logs from that menu. Closing the app leaves the service running. To stop
manual robot motion, use **Stop and disable** in the dashboard’s Controls page.

## Browser access

Open the robot's HTTPS address from a browser on the robot network. Start the
service with `systemctl --user start ai-worker-robot-manager.service` on the
robot, or use the [manual launcher](../../robot/manager/README.md#start).

## Development

Run `npm test` in this directory to check connection validation, HTTPS
readiness, and simulated preview actions. `npm start` uses the dashboard files
from this checkout for its preview.
