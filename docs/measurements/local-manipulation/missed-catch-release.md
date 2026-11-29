# Twenty local physics phases after the missed catch

The narrow stand exposes two sources of error. Starting every run from exactly the same state isolates how the solver first loads the stand. Starting each robot from rest also includes small differences in how its moving fingers release the parcel. A good match on the first test does not establish a unique landing position in the second.

| Phases | What to run | Results |
|---|---|---|
| 101–108 | Branch the complete world just before impact and measure contact points, impulse, spin, first 10 ms and final support at four resolutions. | [Matched stand impact](missed-impact.md) |
| 109–115 | Refine the local robot only near the stand and lower tray after it loses the parcel, then return to ordinary steps. Test the original five catches and compare full runs at several resolutions. | [Selective landing](missed-landing.md) |
| 116–118 | Play the original, corrected and matched trajectories, check the archive against physical positions and orientations, then rewind. | [Viewer, downloads and reproduction](missed-catch-view.md) |
| 119 | Independently calculate first touch, test small receiver shifts and repeat the course with different Bevy worker counts. | See below. |
| 120 | Build a fresh installable CPU preview from the upstream source, regenerate the matched study and the moving robot, and measure changed-code coverage. | See the installed qualification below. |

## Independent first touch and edge impulse

The standalone Rust example reads the world SDF and a committed airborne state. It advances the center of mass under gravity and the offset box orientation using conserved world angular momentum. A separating-axis test compares the two oriented boxes on both sets of face normals and all nine cross axes. It brackets intersection along the free path and bisects the crossing. Reducing the rotation integration interval from 4 to 1 µs changed the crossing by less than 1 ns.

The first geometric touch was **525.426229 ms**. The center of mass was 299.506 mm high and the normal approach speed was 1.32249 m/s. At the coarse solver's first loaded interval end, the geometric crossing was still 26.23 µs in the future. Its four loaded points spanned both sides of the stand. The two finest clocks first applied load on the right edge, within 0.28 µs of the geometric crossing. These are end times of finite numerical intervals.

At the instant of touch the small measured roll resolves a first corner near (13, −10, 287.5) mm. Allowing a 1 nm approach brings a 20 mm line along the edge into play. Two idealized instantaneous impact models at that line predict **0.15518 N·s** total normal impulse with frictionless endpoints and **0.20456 N·s** with fully sticking endpoints. The latter conserves angular momentum about the fixed line and has a feasible endpoint split at a friction coefficient of 0.41411. These models describe the first ideal impact. The simulator uses discrete contacts and can deliver impulse over several solves. The measured first-step impulses and the 10 ms momentum totals are separate outputs. [Geometry, endpoints, model assumptions and impulses](parcel-first-touch.json)

```sh
RUSTC_WRAPPER= cargo build --release --locked --no-default-features -p gz-sim-cli --example moving_grip_catch --example parcel_first_touch
target/release/examples/moving_grip_catch miss target/stand-cut --impact-study
target/release/examples/parcel_first_touch target/stand-cut/world.sdf target/stand-cut/incoming.json
```

Five independent physics tests cover analytic free fall, a single-corner impulse, a two-point edge, a flat face, rotation and separation of finite boxes. They check both endpoint velocities and angular and linear impulse in the sticking calculation. LLVM covered 291/296 changed executable lines and 712/725 mapped regions in the standalone reference.

## How much does a small change to the stand matter?

The authored stand is 20 mm wide. We shifted it along world X while leaving the robot, starting pose, controller and time steps unchanged. Every trial correctly classified the miss and measured the parcel's final supported weight. The placement target requires less than 10 mm final error and less than 30 mm peak trajectory error. Only the unshifted trial passed both.

| Shift from authored X | Endpoint difference, selective vs continuous 1 µs |
|---:|---:|
| −100 µm | 56.55 mm |
| −25 µm | 60.33 mm |
| 0 | 2.20 mm |
| +25 µm | 19.06 mm |
| +100 µm | 69.63 mm |

In a separate clock comparison the continuous 0.5 and 0.25 µs runs both went toward negative Y and finished 15.69 mm apart. The selective 0.25 µs run also tipped that way and ended 13.36 mm from its corresponding continuous run. With the original 1 µs clocks, both went toward positive Y. The direction and resting position of this nearly symmetric three-dimensional impact remain unresolved. The eight-worker unshifted miss and delayed successful catch reproduced their one-worker physical traces and landing recordings byte for byte. [Five shifted-stand trials and exit codes](missed-placement-sensitivity.json) · [Time-step comparisons](missed-landing.json)

## Installed qualification

The Linux CPU preview was built from a fresh checkout of upstream candidate `c9de313`. A separate unprivileged Ubuntu 24.04 process with a read-only root and networking disabled verified all 792 package checksums. Using eight Bevy workers, the installed tool reproduced the four matched impact histories, the successful delayed catch, the original 1 µs landing comparison and the failed 0.25 µs comparison. The independent geometric reference reproduced byte for byte. Five gz-web-rs recordings played and rewound with 6,006 displayed pose and shape checks. [Package checksum and installed outcomes](missed-catch-install.json) · [Build the package](../../LOCAL_CPU_MVP.md#build-the-installable-preview)

The core, scene, CLI and multifidelity backend passed 562 release-mode CPU library tests. Earlier nominal, mirrored and wrong-receiver gripper tasks reproduced their physical tick histories and replay files. The GPU gripper's hardware release trace also reproduced after correcting two formatting differences from the previous preview. The full-repository hosted gate runs separately. [Hosted run for the tested source](https://github.com/gazebosim-rs/gz-sim-rs/actions/runs/46302129091)

| Changed Rust code | Executable lines | Mapped regions |
|---|---:|---:|
| gz-sim-cli | 836/847 (98.70%) | 1670/1726 (96.76%) |
| gz-sim-scene | 71/71 (100.00%) | 101/101 (100.00%) |
| missed_catch_readback | 283/286 (98.95%) | 637/657 (96.96%) |
