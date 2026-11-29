# Watch the missed catch and the first impact

The red parcel falls between the fingers and hits the edge of the blue stand. Starting from the same state at 525 ms, the branch with a 200 µs step leaves it balanced on the stand. The 0.5 µs branch tips it onto the gray tray. In the separate autonomous gripper run, refining the tumble changed its resting position error from 50.24 mm to **2.20 mm against continuous 1 µs steps**. With 0.25 µs steps both trajectories tipped the other way and finished **13.36 mm apart**. [Replay and measurement bundle](missed-catch-view.tar.xz) · [Matched impacts](missed-impact.md) · [Landing refinement](missed-landing.md)

[![Four pairs of gz-web-rs images show the first tip and final resting positions. In the first column the coarse matched run balances on the stand, while the other three parcels fall to the lower tray.](missed-catch-view.jpg)](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11608%2F)

| Phase | Native recordings | What to inspect |
|---|---|---|
| 116 | [Matched coarse](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11613%2F) · [Matched fine](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11607%2F) | The first native impulse on the 0.5 µs branch ended at 525.4265 ms, between the published 525.4 and 525.6 ms frames. Two points carried upward normal impulse totaling 0.2313 N·s. The 200 µs branch used four points and delivered 0.1039 N·s in its first loaded solve. |
| 117 | [Original miss](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11612%2F) · [Refined tumble](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11608%2F) · [0.25 µs run](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11614%2F) | Play to 680 ms and then to 1.44 s. The red box is still rotating on the tray well after the stand impact. The default adaptive run and continuous 1 µs solver differ by 20.17 mm at the worst shared replay frame and by 2.20 mm at rest. All public physics samples put the peak at 21.23 mm. |
| 118 | [Portable native frames, traces and browser receipts](missed-catch-view.tar.xz) | The readback rotates the parcel’s 4.5 mm inertial offset into world coordinates, independently measures box separation, checks the contact witnesses and compares the rendered position and quaternion with the native rigid state. |

Play, pause, step and rewind using the gz-web-rs controls. To inspect the contact closely, select the parcel row, move the pointer into the viewport and press **F**. Use **3** to see the edge in profile and **7** to compare lateral landing positions. The images are cropped from real playback. Physical times and boxes retain their original scale.

## Reproduce the comparison

From the gz-sim-rs checkout, unpack the recordings and verify their checksums. The Rust reader checks the indicated native frames at shared physical times. For original recordings, only the COM elevation and final summary were independently logged; the newer course adds full native rigid poses at each public tick. Every matched branch logs those poses from the cut onward. The signed separation uses all 15 separating axes for the two oriented boxes. A positive gap on the incoming frame measures physical separation before the solver step.

```sh
mkdir -p target/missed-catch-readback
tar -xJf docs/measurements/local-manipulation/missed-catch-view.tar.xz -C target/missed-catch-readback
course=target/missed-catch-readback/missed-catch-view
(cd "$course" && sha256sum --quiet -c SHA256SUMS)
RUSTC_WRAPPER= cargo build --release --locked --manifest-path tools/physics-audit/numerics/Cargo.toml --bin missed_catch_readback
audit=tools/physics-audit/numerics/target/release/missed_catch_readback
"$audit" impact "$course/matched/finer"
"$audit" course "$course/landing/adaptive"
"$audit" compare "$course/landing/adaptive/landing-replay" "$course/landing/fine/landing-replay"
target/cpu-tools/bin/gz-sim-rs --server --replay --web-viewer 9002 "$course/landing/adaptive/landing-replay"
```

The browser connects to the chosen local port through the standard viewer URL. Four independent reader tests cover missing and corrupt frames, invalid quaternions, incompatible clocks, incorrect box shapes, incomplete trajectories and impossible witnesses. LLVM covered **283/286 executable lines (98.95%) and 637/657 regions (96.96%)** in the standalone audit tool. [Open the recording on port 9002](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F)
