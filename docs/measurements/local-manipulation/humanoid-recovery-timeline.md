# What changes before the humanoid falls?

The chest push acts sideways, but the ordinary run first loses balance backwards. During the first stride, its right foot briefly shares load between the floor and the 5 mm platform. By 5.344 s, the floor carries the right foot on its own. The body keeps moving backwards, passes behind both heels at 6.724 s, then crosses the fall threshold at 7.686 s. With automatic refinement, the body starts moving forward at 5.409 s, before the right foot gives up its platform load. It completes all four placements. [Watch both native replays](humanoid-recovery-view.md)

## Timing of the first stride

All times below are seconds from world load. A dash means the event did not occur during the first stride, which ends at 7.000 s. The outcome column uses the full 30 s run.

| Solver | Right foot first loads platform | Right foot loads floor and platform | Floor alone carries right foot | Body moving forward again | Body behind both heels | Outcome |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| Ordinary, 1 ms | 3.572 | 3.818 | 5.344 | — | 6.724 | Fell at 7.686 s |
| Continuous, 0.5 ms | 3.583 | 3.847 | — | 5.259 | — | Crossed and recovered |
| Continuous, 0.25 ms | 3.582 | 3.866 | — | 5.151 | — | Crossed and recovered |
| Automatic touchdown, 0.25 ms when active | 3.572 | 3.837 | 5.306 | — | 5.855 | Fell at 6.822 s |
| Automatic transfer, 0.25 ms when active | 3.581 | 3.852 | 5.511 | 5.409 | — | Crossed and recovered |
| Fixed fine interval 3.460–3.569 s | 3.577 | 3.833 | 5.322 | — | 6.141 | Fell at 7.103 s |
| Fixed fine interval 3.460–3.589 s | 3.577 | 3.816 | 5.386 | 5.519 | — | Crossed and recovered |

At 5.500 s, the ordinary run’s center of mass was moving backwards at 15.7 mm/s. In the automatic-transfer run it was moving forwards at 26.2 mm/s. At 6.000 s their fore-aft positions were −81.1 and −13.4 mm respectively. The sustained change of direction distinguishes the first-stride outcomes in this table. In the longer fixed window, the body recovers even after the foot loses its platform load for at least 50 ms. [Position, velocity, support and tilt measurements](humanoid-recovery-timeline.json)

## Compare from a matched state

- **Continuous fine runs** entered the push at 3.380 s with an existing center-of-mass difference of 0.343 mm (0.5 ms) and 1.536 mm (0.25 ms) from the ordinary run. These are whole-trajectory references. Their landing differences include the finer integration before the push.
- **Automatic transfer vs ordinary** produced identical public physics observations through 3.412 s. The next sample differs. The runs first disagree on right platform load at 3.572 s and their center-of-mass positions first differ by more than 1 mm for ten consecutive samples at 3.592 s.
- **Fixed windows** isolate an additional 20 ms of refinement across impact. Both runs use four substeps from push release at 3.460 s through 3.569 s and agree byte for byte through that endpoint. Both land at 3.577 s. Extending refinement until 3.589 s changes the first right platform impulse from 0.1220 to 0.1288 N·s and the next from zero to 0.0406 N·s. Sustained center-of-mass disagreement exceeds 1 mm at 3.737 s and 10 mm at 5.443 s. Only the longer window regains forward motion. This pair establishes sensitivity to the interval on this course. It leaves individual contact rows, integration and feedback effects coupled.

The audit reads each 1 ms public sample. It counts a surface as loaded above 0.001 N·s vertical impulse, equivalent to an average of 1 N over that interval. Floor plus platform requires ten consecutive loaded samples and a later floor-only transfer requires fifty. Forward recovery requires at least 100 ms of backward travel faster than 10 mm/s followed by at least 50 ms forward faster than 10 mm/s. The heel measurement compares the center of mass in world X with the rearmost point of both transformed sole boxes for ten consecutive samples. It is a geometric indicator. The contact trace does not report center of pressure. Event times identify the first sample in each qualifying run.

## Reproduce the matched-window measurement

Run these commands at the repository root with fresh output directories. Both simulations use the same world, 1 ms actuator clock, and −60 N lateral chest push from 3.380 to 3.460 s. The audit checks the world bytes including the push, trace length, public clock, recorded fall and exact public history through the split.

```sh
export RUSTC_WRAPPER=
for end in 3569 3589; do
  cargo run --release --locked --no-default-features -p gz-sim-cli --example humanoid_terrain -- \
    "target/walk-end-$end" --continuous --push-n=-60 --reference-substeps 4 \
    --landing-window "3460..$end"
done
cargo run --release --locked --manifest-path tools/physics-audit/numerics/Cargo.toml \
  --bin humanoid_recovery_trace -- target/walk-end-3569 target/walk-end-3589 --match-through 3569
```

For the automatic policy, generate the two trials in the viewer guide and pass `target/walk-ordinary target/walk-recovery --match-through 3412` to the same audit. [Viewer guide and commands](humanoid-recovery-view.md)
