# How tightly does a moving gripper need to squeeze?

At steady speed a 200 g parcel stayed between the fingers at 2.24 N per finger. When the arm accelerated upward at the same squeeze, the parcel slipped 39 mm relative to the fingers. At 2.48 N it held throughout the lift. All 13 trials reproduced exactly after resetting the simulation.

| Parcel | Predicted minimum per finger at +2 m/s² | Measured squeeze that slipped | Measured squeeze that held | Nominal pressure, slipping / holding | First slip after reducing squeeze |
|---|---:|---:|---:|---:|---:|
| 100 g | 1.181 N | 1.120 N | 1.238 N | 2.33 / 2.58 kPa | 36.8 ms |
| 200 g | 2.362 N | 2.240 N | 2.477 N | 4.67 / 5.16 kPa | 34.6 ms |
| 400 g | 4.724 N | 4.481 N | 4.954 N | 9.34 / 10.32 kPa | 31.0 ms |

Each centered parcel presents a 20 × 24 mm face to each pad. The nominal pressures divide the observed force by the full face area. Local pressure can vary as contact shifts and the faces lose overlap. The values bracket the threshold for this pad, direction of motion and observation window.

## What was measured

The two sliding fingers and vertical arm move under applied forces. The gripper begins lifting at 100 ms and changes squeeze at 150 ms, when it is already moving upward at 0.10 m/s. The steady-speed control shares this approach. Contact and actuator commands advance together every 200 µs.

For a centered parcel of mass *m*, the two pads must together supply *m(g + a)* of vertical force. At friction coefficient 0.5, the predicted normal force per pad is *m(g + a)/(2 × 0.5)*. Each row compares commands 5% below and above that prediction. The table uses actual contact forces averaged 20–40 ms after changing the command. The independent Rust checker reads the generated SDF and raw observations, reconstructs the load and verifies the measured contact impulses against the parcel’s change in momentum.

Slip requires the parcel to fall at least 0.5 mm relative to the fingers and to move at least 3 mm/s slower than the fingers for five consecutive samples. Hold and slip runs continue to 460 ms. At one quarter of the predicted squeeze all three parcels fell onto the receiver. In three separate commanded-release trials both pads lost load at 270.4 ms, and the parcels reached the receiver at 470–476 ms.

As a separate whole-robot check, the jointed arm carried each mass more than 462 mm across a raised obstacle. Both pads supported the payload in every one of 4,001 traverse observations per mass. The 400 g parcel transferred its full 3.924 N weight to the shelf and the fingers opened at 9.798 s. At the 18 s endpoint the shelf carried 92–93% of the two lighter parcels’ weight and the fingers were still closed. Reliable release in that partial-transfer case is the next local phase.

## Run and watch

From a source checkout, choose a new output directory and run the two Rust commands.

```sh
RUSTC_WRAPPER= cargo run --locked --release --no-default-features -p gz-sim-cli --example loaded_arm_grip -- grip --verify-reset
RUSTC_WRAPPER= cargo run --release --locked --manifest-path tools/physics-audit/numerics/Cargo.toml --bin loaded_grip_force -- grip
```

With the Linux package, run the same study and serve the recording of the slipping parcel.

```sh
./bin/loaded_arm_grip grip --verify-reset
./bin/loaded_grip_force grip
./bin/gz-sim-rs --server --replay --web-viewer 9002 grip/200g-slip/replay
```

Open the viewer and press Play. Move the pointer over the viewport and press **3** for a side view. Switch to `200g-steady`, `200g-hold`, `200g-drop` or `200g-release` to see each outcome. Each trial includes its SDF, per-step journal, results and native recording. [Open the locally served replay](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F) · [Download the five recordings](https://github.com/gazebosim-rs/gz-sim-rs/releases/download/physics-mvp-v0.1.2/loaded-arm-grip-replays.tar.zst) · [View the gripper in gz-web-rs](https://github.com/gazebosim-rs/gz-sim-rs/releases/download/physics-mvp-v0.1.2/loaded-arm-grip.jpg)

To repeat the separate jointed-arm check with the package, choose a fresh directory per mass.

```sh
for mass in 0.1 0.2 0.4; do
  ./bin/serial_transfer clear-obstacle "shelf-$mass" --parcel-kg "$mass" --grip-friction 0.5
done
```
