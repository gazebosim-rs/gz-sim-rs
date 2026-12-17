<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Watch the right foot take weight

![Native gz-web-rs replay with landing-foot loads, both complete support intervals and the measured impact and slip](earlier-support-1061.jpg)

The orange humanoid runs Gazebo Rust 1.3.0. The teal humanoid runs the
1.4.0 single-pulse controller. Both land on course 1061 at 19.906 s. One slider tick
advances both recordings by one millisecond.

The large colored dot shows the current upward normal force from both
feet. The white line marks standing weight, and the blue line shows the
trailing 20 ms average force. Beside these gauges, a smaller dot shows
the landing foot alone. Its gray bar marks 10% of standing weight. A
green flag beside it rises for the first 30 ms interval when the foot
continuously carries that load. The bar's name includes the onset time after
touchdown. The onset is determined from the full 400 ms observation.

The first revised command differed at 19.956 s, 50 ms after touchdown.
The 1.3.0 foot took weight at 20.013 s (+107 ms). The revised foot took
weight at 20.011 s (+105 ms). At that frame only the teal walker's green
flag is raised. The last recorded pose is at +108 ms. The figure uses
the full force trace through +145 ms to show all 30 samples in each
hold, starting at +105 or +107 ms. Peak impulses use both feet and
loaded sliding uses the landing foot over the first second.

The two runs matched 19,908 native samples and 12 cached contact points
through loss of support. Both had a 2.819 N·s peak in 1 ms. The worst
20 ms impulse moved from 19.330 to 19.259 N·s and loaded slide from
20.980 to 19.166 mm. The independent momentum balance differed from the
sum of measured normal and friction impulses by 0.00231 N·s in vector
magnitude during the revised 20 ms peak.
[Held-out courses and step cost](earlier-foot-support.md)

## Play or reproduce the packaged landing

Extract the Linux x86-64 package into a new directory and check both the
archive and its installed files. Then start the paired recording. The
package includes the complete 1.3.0 probe output used for the orange
walker. Its `PROVENANCE.txt` gives hashes for the public Linux archive
and the probe executable.

```sh
repo=gazebosim-rs/gz-sim-rs
asset=gz-sim-physics-mvp-linux-x86_64.tar.xz
mkdir gz-sim-1.4.0 && cd gz-sim-1.4.0
gh release download v1.4.0 --repo "$repo" -p "$asset" -p "$asset.sha256"
sha256sum -c "$asset.sha256" && tar -xJf "$asset" && sha256sum --quiet -c SHA256SUMS
./bin/gz-sim-rs share/gz-sim/earlier-support-replay --server --replay --web-viewer 12034
```

Start the separate gz-web-rs frontend on port 8082 and open the local
comparison. [Frontend setup](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend)
· [Open the walking comparison in gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12034%2F)

To regenerate the combined clip in a second terminal, start inside the
extracted 1.4.0 directory. The probe checks the incoming state against the
bundled 1.3.0 reference. Comparing both replay files checks the poses,
timestamps and load gauges of every frame.

```sh
ref=share/gz-sim/earlier-support-1061
./bin/soft_touchdown_probe revised --return-peak=1061 --ground-reactions --reference "$ref/result.json"
./bin/terrain_walk comparison --compare-return-peak "$ref" revised --show-support
cmp share/gz-sim/earlier-support-replay/frames.jsonl comparison/frames.jsonl
cmp share/gz-sim/earlier-support-replay/manifest.json comparison/manifest.json
```

## Watch an unseen full walk

On course 1821719 the second tread is 1 mm higher than on the matched
course. The two viewers play all eight steps in their native terrain,
with 521 frames spanning 26 seconds at 50 ms intervals. The impulse
and slide measurements use one sample per millisecond. All 521 pose
frames matched byte for byte. Both runs took weight at 96 ms on step
seven and 20 ms on step eight. Their peak impulses were identical
at each step, as was loaded slide (11.042 mm and 4.109 mm).
[Open the 1.3.0 walker](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12031%2F)
· [Open the single-pulse walker](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12033%2F)

From the extracted 1.4.0 directory, install 1.3.0 beside it as the
whole-course control and run both walkers. These commands use `jq` to
read the verifier's report.

```sh
repo=gazebosim-rs/gz-sim-rs
asset=gz-sim-physics-mvp-linux-x86_64.tar.xz
mkdir ../gz-sim-1.3.0
(cd ../gz-sim-1.3.0 && gh release download v1.3.0 --repo "$repo" -p "$asset" -p "$asset.sha256" &&
  sha256sum -c "$asset.sha256" && tar -xJf "$asset" && sha256sum --quiet -c SHA256SUMS)
../gz-sim-1.3.0/bin/terrain_walk full-v130 --unseen-seed 1821719 --cushion-recontact
./bin/terrain_walk full-v140 --unseen-seed 1821719 --cushion-recontact
cmp full-v130/seed-1821719/cushioned/replay/frames.jsonl full-v140/seed-1821719/cushioned/replay/frames.jsonl
```

The verifier exits with status 1 when the selected step ties 1.3.0.
Check that the report contains all eight landings and that every support,
impact and slide measurement is identical.

```sh
status=0
./bin/verify_footholds full-v140 --unseen-seed 1821719 --cushion-recontact \
  --previous-cushion full-v130 --earlier-support-step 7 > unseen.json || status=$?
test "$status" -eq 1 && jq -e '
  .evidence_complete and .verified_paired_placements == 8 and
  (.courses[0].earlier_support | .all_steps_preserved_support_impact_and_slip
    and (.selected_step_earlier | not) and all(.steps[]; .previous == .current))
' unseen.json
```

Run each server in its own terminal in the extracted 1.4.0 directory.

```sh
./bin/gz-sim-rs full-v130/seed-1821719/cushioned/replay --server --replay --web-viewer 12031
```

```sh
./bin/gz-sim-rs full-v140/seed-1821719/cushioned/replay --server --replay --web-viewer 12033
```

## Why the first trial was rejected

The broader response in the first trial let the foot take weight on
step seven of course 1821719 in 90 ms instead of 96 ms. Slide fell from
11.042 to 9.169 mm and the 20 ms impulse from 19.499 to 19.468 N·s.
On step eight, both took weight at 20 ms, but slide increased from
4.109 to 4.546 mm, the 1 ms impulse from 1.147 to 1.240 N·s and the
20 ms impulse from 15.839 to 15.863 N·s.
[Watch that trial on the unseen steps](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12032%2F)
