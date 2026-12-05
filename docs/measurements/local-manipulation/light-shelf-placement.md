# Placing light parcels on a shelf

The screw-driven arm carried each parcel over a bar and opened the fingers after the destination shelf took its weight. With v0.1.2, the 100 and 200 g parcels were still gripped at the end of the 18 s trial. Their shelf loads averaged 92.3% and 92.7% of their weights over the final half second. The small remaining force error moved the spindle too slowly to complete the transfer.

The controller now accounts for the fraction of the parcel’s weight still in the hand when adjusting the lowering speed. It retains the calibrated response for heavier loads and limits spindle correction to 0.008 rad/s. The fingers open only after 30 ms of qualifying contact with the **named destination shelf**, with a mean load between 94% and 125% of parcel weight and a relative vertical speed at or below 10 mm/s. The source and destination forces both inform lowering. On each native solve the controller also checks where the parcel’s center of mass lies and which bodies actually carry it. For the full 30 ms, the line of gravity through the center of mass must intersect loaded receiver geometry, and the only other loaded contacts allowed are the two fingers. This lets the arm keep hold of an overhanging parcel even when most of its weight has reached the shelf.

| Parcel | v0.1.2 release | v0.1.3 release | Mean shelf force at opening | Final shelf force | Maximum downward travel after opening |
|---|---:|---:|---:|---:|---:|
| 100 g | Still gripping at 18 s | 9.770 s | 0.9222 N | 0.981 N | 0.012 mm |
| 200 g | Still gripping at 18 s | 10.381 s | 1.8443 N | 1.962 N | 0.112 mm |
| 400 g | 9.798 s | 9.798 s | 3.6887 N | 3.924 N | 0.244 mm |

All three parcels stayed on the shelf through 18 s with zero final pad force. The 400 g recording and force measurements match v0.1.2. Each trial used finger friction 0.5, one Bevy thread, a 1 ms physics and command period, and 4,001 observations of the bilateral grip during traverse. Final loads average the last 500 ms.

Two controls kept the 200 g parcel gripped. On the split shelf the named receiver carried 0.626 N, and the adjacent face attached to the pickup stand carried 1.255 N. The two faces together carried about 96% of the parcel’s weight, but the receiver alone carried only 32%. On a missed approach the receiver carried zero. Both trials ended with about 14 N of combined finger squeeze.

The 100 g shared-shelf trial exposed why the force threshold alone was insufficient. With just the spindle correction the fingers opened at 16.267 s while the adjacent face still carried 0.023 N. In a second workcell a separate support lowered by 1 mm. The old decision would have opened with that support unloaded but the center of mass still 1.8 mm beyond the destination edge. The corrected arm retained both light masses on the fixed and moving split supports through 18 s. The clear placements still opened on the same ticks as with the spindle correction alone. [Independent fixed support SDF](https://github.com/gazebosim-rs/gz-sim-rs/releases/download/physics-mvp-v0.1.3/independent-shelf.sdf) · [Withdrawing support SDF](https://github.com/gazebosim-rs/gz-sim-rs/releases/download/physics-mvp-v0.1.3/withdrawing-support.sdf)

## Reproduce and watch

From the Linux package, run these commands with fresh output directories. Each run prints the result as JSON and writes a native recording to the named directory.

```sh
for kg in 0.1 0.2 0.4; do
  ./bin/serial_transfer clear-obstacle "shelf-$kg" --parcel-kg "$kg" --grip-friction 0.5 --threads 1 > "shelf-$kg.json"
done
./bin/serial_transfer clear-obstacle shared --parcel-kg 0.2 --grip-friction 0.5 --threads 1 --world share/gz-sim/local_robot_serial_shared_shelf.sdf > shared.json
./bin/serial_transfer missed-shelf missed --parcel-kg 0.2 --grip-friction 0.5 --threads 1 > missed.json
./bin/gz-sim-rs shelf-0.2 --server --replay --web-viewer 9002
```

Start the gz-web-rs frontend and press Play. The recording covers the entire approach, the first load on the shelf, and the fingers opening and lifting away. The archive includes the earlier 200 g run and both safety controls. [Frontend setup](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) · [Open local playback](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F) · [Download the recordings](https://github.com/gazebosim-rs/gz-sim-rs/releases/download/physics-mvp-v0.1.3/shelf-placement-replays.tar.zst) · [View the comparison](https://github.com/gazebosim-rs/gz-sim-rs/releases/download/physics-mvp-v0.1.3/shelf-placement.jpg)

From a checkout, use the example directly. The shared support fixture is in `examples/worlds`.

```sh
RUSTC_WRAPPER= cargo run --release --locked --no-default-features -p gz-sim-cli --example serial_transfer -- clear-obstacle shelf-0.2 --parcel-kg 0.2 --grip-friction 0.5 --threads 1
```
