# ROG Ally gyro bridge

The custom robot manager can use the Ally X's BMI323 gyro directly for wrist
rotation. This process runs on the Ally PC, reads its local Linux IIO sensor,
and streams samples to the manager over the robot LAN.

From an `ai_worker` checkout on the Ally, run:

```sh
custom/pc/ally/scripts/start_ally_gyro_bridge.sh
```

Open the manager in the Ally's browser and turn off HHD motion input while the
bridge is reading the sensor. It only samples while the manager requests gyro
input and stops after control ends or its heartbeat expires.
