<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Why the moving-step trial was declined

Giving the robot a ninth step changes what follows the lighter left-foot
landing on course 23003. The trial still reached sustained left-foot
support at +85 ms, compared with +87 ms for the reference. When the
right foot landed next, it slid farther and the left foot’s highest
20 ms impulse increased. This replay shows the declined trial
`8bbf4def` in teal and its reference `b5d35314` in orange. The final controller
keeps the orange response when another step follows. Its nine-step
result file matches the reference byte for byte. When the walk ends
after step eight, it retains the faster +85 ms catch.
[Open the nine-step diagnostic in gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12063%2F)
· [Watch the eight-step comparison](light-foot-return-replay.md)

![Native nine-step replay and the extra right-foot sliding that appeared after the ninth touchdown](light-foot-return-moving-preview.jpg)

The replay begins at 22.875 s and finishes at 29.000 s. The right foot
touches down at 25.995 s in the trial and at 25.996 s in the reference.
At 26.533 s the trial’s accumulated right-foot sliding since left
touchdown crosses above the reference. The picture shows the next
recorded pose at 26.550 s. Each colored sphere beside a robot tracks its
right foot’s accumulated sliding since the eighth touchdown at 22.913 s.
Neighboring white marks represent 5 mm. Poses are sampled every 25 ms
and the spheres integrate every 1 ms contact interval.

| Measurement | Reference | Declined trial |
| --- | ---: | ---: |
| Left foot starts sustained support on step 8 | +87 ms | +85 ms |
| Right foot starts sustained support on step 9 | +21 ms | +21 ms |
| Right loaded sliding, first second of step 9 | 4.447724 mm | 4.789330 mm |
| Left 20 ms peak impulse, first second of step 9 | 14.313781 N·s | 14.360592 N·s |
| Whole-walk left / right loaded sliding | 83.393910 / 52.041606 mm | 82.733621 / 52.210658 mm |

For this diagnostic, the existing SDF course, native solver settings
and 1 ms control interval were retained and the commanded step count
increased from eight to nine. Recording poses reproduced both original
diagnostic result files byte for byte. Each replay lane uses 31 native
humanoid visual poses per frame, with four shared terrain visuals.
The time before the eighth-step response matched the native eight-step
poses at both shared frame times, 22.900 and 22.950 s. In gz-web-rs,
the WebGPU playback check verified all 246 frames, 19,188 displayed
poses and gauge shapes, 246 lifecycle catalogs, and reset to 22.875 s.

## Play the archived comparison

The bundle contains the native replay, the nine-step SDF, the reference, declined and
guarded result files and the WebGPU readback. From the simulator checkout,
extract it and serve it with the public 1.4.0 playback server. The
frontend runs on port 8082. [Download the diagnostic](light-foot-return-moving-preview.tar.xz)
· [Start the frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend)

```sh
out=artifacts/nine-step-playback
mkdir -p "$out"
tar -xJf docs/measurements/local-manipulation/light-foot-return-moving-preview.tar.xz -C "$out"
gz=/path/to/gz-sim-1.4.0
"$gz/bin/gz-sim-rs" "$out/diagnostic" --server --replay --web-viewer 12063
```
