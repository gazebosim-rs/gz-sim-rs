<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Landing on the opposite edge

In the [stationary edge example](anchored-ankle.md) a sliding foot came to rest at two corners and kept rocking. Here the raised side comes back down at **148.929 ms**. The landing heel takes **0.11642 N·s** of upward impulse and the toe takes **0.08757 N·s**. The other side lifts clear without an impact impulse. By 200 ms it is **0.343 mm** above the floor.

![Two mirrored landings in gz-web-rs with corner impulses, support forces and the analytical comparison](returning-ankle.jpg)

## Run the comparison

From the simulator checkout, run the Rust example and its tests. The example runs on the Bevy schedule and returns an error if any comparison fails.

```sh
export RUSTC_WRAPPER=
cargo run --locked --release -p gz-sim-cli --example returning_ankle > returning.json
cargo test --locked --release -p gz-sim-cli --example returning_ankle
cargo test --locked --release -p gz-physics-rapier --lib
```

The [summary](returning-ankle.json) lists each run and its independent prediction. The full output includes the instantaneous corner velocities and impulses, the reaction through the ankle and the continuous loads and motion at each sample.

## Watch in gz-web-rs

[Start the frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) on port 8082. Unpack the [four recordings](returning-ankle-replays.tar.gz) and serve the original slide.

```sh
mkdir -p returning-view
tar -xzf docs/measurements/local-manipulation/returning-ankle-replays.tar.gz -C returning-view
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  returning-view/original/replay --server --replay --web-viewer 9002
```

[Open gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F), click the scene and press the indicated keys. Restart the server with the chosen folder in place of `original`.

| Folder | Keys | Motion |
|---|---|---|
| `original` | 7 then F | Leftward slide and the four impact impulses |
| `reverse` | 7 then F | Mirrored slide with the opposite side landing |
| `side` | 3 then F | Continuous force on each side during the leftward slide |
| `matched` | 3 then F | Continuous force during the mirrored slide |

Pink rings preserve the last impact impulse in newton-seconds. The side gauges show the current support forces in newtons and exclude the instantaneous impact. The bodies move at physical scale. The rear inset in the comparison magnifies vertical motion 70 times.

## From first contact to the next pivot

The 2 kg foot and 6 kg lower leg start at 0.7 m/s forward and 0.3 m/s sideways on a floor with friction coefficient 0.48. The foot tips at 61.931 ms. Both loaded corners are stationary by 89.605 ms. The free side approaches the floor at 29.318 mm/s. After the strike the old supporting side rises at 26.120 mm/s and the new side holds. The impact dissipates 2.9903 mJ.

The solver locates the closing zero of the gap, integrates the reactions up to it, and solves the coupled four-corner impact with friction and zero restitution. It checks each normal impulse, the friction limits and the post-impact velocity of every corner. It then integrates the remaining time about the newly loaded edge. A single 200 ms command reproduces the slide, tipping, two stops, strike and subsequent motion.

## Analytical checks

For a symmetric upright leg the impact reduces to a compound pendulum changing pivots. Let M be total mass, b half the width of the sole, H the combined center-of-mass height, and I the combined roll inertia about the **new edge**. Conservation of angular momentum about that edge gives the outgoing roll rate ω′ = (1 − 2Mb²/I)ω. The upward impulse is Mb(|ω| + |ω′|), the signed transverse impulse is MH(ω − ω′), and the energy loss is I(ω² − ω′²)/2. The backend test checks both directions at two speeds, including the impulse split between heel and toe. The minimum friction coefficient for grip at impact is MbH/(I − Mb²). Tests just above and below that limit verify that the old edge can hold in both cases while only the higher friction permits the new edge to grip.

For the moving, pitched leg the independent calculation projects incoming momentum onto the two motions that remain possible after impact, roll about the new edge and rotation at the ankle. It solves two simultaneous equations for those rates and recovers the ground and hinge impulses from momentum changes. Smooth motion between events uses independent numerical integration. The full trajectory is a numerical comparison.

Across 43 runs and 6,193 steps, 27 strikes occurred. The largest discrepancies were below 4.70 × 10⁻¹³ s in strike timing, 1.34 × 10⁻¹² N·s in total normal impulse, 8.52 × 10⁻¹³ N·s at an individual corner and 1.57 × 10⁻¹² J in energy balance. The other 16 runs stop at earlier stages to check for false impacts.

## API and limits

Use `step_returning_ankle` for an isolated unpowered ankle on a level floor with positive friction and no bounce. `ReturningAnkleStep.impact` holds the optional instantaneous report. Its time is relative to the command. An impact exactly at the right endpoint belongs to that command. The next call sees the opening side and does not repeat the strike.

The `motion` field records the end supports and the integrated smooth ground impulses. The mean hinge force includes the impact over the whole command. The backend publishes the combined normal impulse once. A pause leaves the previous reactions intact.

Both corners on the old edge must hold before impact and both on the new edge must hold afterward. The method accepts one return per command. A second return, renewed sliding or a transfer that cannot hold rejects the whole command without advancing the scene. Ordinary robot stepping is unchanged.
