# ROG Ally gyro bridge

AI Worker Console can use the Ally X's BMI323 gyro directly for wrist
rotation. This process runs on the Ally PC, reads its local Linux IIO sensor,
and streams samples to the console service over the robot LAN.

From an `ai_worker` checkout on the Ally, run:

```sh
custom/pc/ally/scripts/start_ally_gyro_bridge.sh
```

Connect to the live console in the [Ubuntu app](../manager-app/README.md) or the
Ally's browser. In **Controls → Gamepad**, enable **Use the Ally gyro sensor
directly** and hold LB or RB to select a wrist. Turn off HHD motion input while
the bridge reads the sensor. Sampling stops when control ends or the heartbeat
expires.
