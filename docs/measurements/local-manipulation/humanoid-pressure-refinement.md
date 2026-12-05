# Choosing contact resolution from the load under a foot

On a 5 mm rise the pressure-guided walk reproduced the continuously fine robot’s weight transfer more closely. On a 10 mm rise it slightly improved the load estimate, but the center of pressure and the timing of the fall were less accurate. Both adaptive policies are available separately in the Rust humanoid terrain example.

## Measured results

The 30 s course uses four planned placements, a −60 N lateral chest push from 3.380 to 3.460 s and one controller update per millisecond. The reference uses four 0.25 ms solves every millisecond. The two adaptive runs start from the same observed state and use one or four solves. Their observations and schedules match through 3.794 s on the 5 mm rise and 3.701 s on the 10 mm rise. The continuous reference starts refining at world load.

| Platform and measure | Original transfer | Pressure-guided | Continuous fine |
|---|---:|---:|---:|
| 5 mm · Right-foot platform load, mean absolute error | 58.39 N | 27.43 N | Reference |
| 5 mm · Right-foot pressure center, 95th-percentile error | 125.29 mm | 52.38 mm | Reference |
| 5 mm · Forward motion recovered | 5.409 s | 5.257 s | 5.151 s |
| 5 mm · Native solves over 30 s | 37,050 | 35,292 | 120,000 |
| 10 mm · Right-foot platform load, mean absolute error | 17.99 N | 16.86 N | Reference |
| 10 mm · Right-foot pressure center, 95th-percentile error | 10.32 mm | 13.49 mm | Reference |
| 10 mm · First fall | 5.373 s | 5.407 s | 5.381 s |
| 10 mm · Native solves over 30 s | 31,125 | 35,985 | 120,000 |

The audit compares load across every millisecond from 3.381 s to 7.000 s at 5 mm, and to 5.372 s at 10 mm, the last tick before any of the three robots fell. It compares pressure centers in sole coordinates when both versions of the foot carry more than 1 N. The JSON also reports how often only one foot reading met this threshold. All three runs crossed the lower platform. None completed the higher one.

## How the decision works

The existing transfer detector switches to fine stepping when the body is moving toward a raised swing foot and the predicted lateral load shift threatens the stance foot. The new option changes when this interval ends. While the body moves horizontally faster than 10 mm/s and either foot’s measured center of pressure is beyond 75% of its half-length or half-width, the solver continues taking fine steps. To return to ordinary stepping, it needs 50 consecutive milliseconds of shared, balanced load with no such edge signal. A fall ends the current interval. The rule was fixed on the 5 mm walk before testing it at 10 mm.

Both adaptive runs started the same fine interval at 3.412 s. On the lower rise the original policy returned to ordinary stepping at 3.794 s, and the new policy at 5.176 s. The second transfer that had required refinement in the original trajectory did not trigger on the new trajectory. That accounts for the smaller total solve count despite the longer first interval.

## Measured step cost

The benchmark covers the first 7,000 one-millisecond steps on one pinned Ryzen 9 9950X3D core. It uses three rotating policy orders with the detailed pressure journal disabled. Values are medians of per-run 95th percentiles for choosing contact resolution and advancing the physics. The pressure-guided measurement includes collecting the solver impulses used by the selector. Trace serialization and replay export are outside the timer.

| Platform | Original transfer | Pressure-guided | Continuous fine |
|---|---:|---:|---:|
| 5 mm | 2.267 ms | 2.455 ms | 3.112 ms |
| 10 mm | 2.239 ms | 2.340 ms | 3.213 ms |

[Timing trials](https://github.com/gazebosim-rs/gz-sim-rs/releases/download/physics-mvp-v0.1.6/pressure-policy-cost.json)

## Run and watch

From the installed Linux package, run the following from a directory with fresh output paths. Omit `--foot-pressure` for an ordinary pressure-guided walk without the journal or markers. From source, build the example using `RUSTC_WRAPPER= cargo build --release --locked --no-default-features -p gz-sim-cli --example humanoid_terrain` and the audit using `RUSTC_WRAPPER= cargo build --release --locked --manifest-path tools/physics-audit/numerics/Cargo.toml --bin humanoid_foot_pressure`.

```sh
for h in 5 10; do
  ./bin/humanoid_terrain "$h-baseline" --height-mm "$h" --push-n=-60 --continuous --reference-substeps 4 --auto-transfer --foot-pressure
  ./bin/humanoid_terrain "$h-pressure" --height-mm "$h" --push-n=-60 --continuous --reference-substeps 4 --pressure-transfer --foot-pressure
  ./bin/humanoid_terrain "$h-fine" --height-mm "$h" --push-n=-60 --continuous --reference-substeps 4 --foot-pressure
  ./bin/humanoid_foot_pressure "$h-baseline" "$h-pressure" "$h-fine" > "$h-mm.json"
done
./bin/gz-sim-rs 5-pressure/replay --server --replay --web-viewer 9002
```

At 5.600 s, the platform carries 0 N, 57 N and 158 N under the right foot in the original, pressure-guided and continuous runs respectively. The orange marker shows the right foot's pressure center. [View the comparison](https://github.com/gazebosim-rs/gz-sim-rs/releases/download/physics-mvp-v0.1.6/pressure-policy.jpg) · [Open local playback](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F) · [Download all six replays](https://github.com/gazebosim-rs/gz-sim-rs/releases/download/physics-mvp-v0.1.6/pressure-policy-replays.tar.zst) · [Frontend setup](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend)
