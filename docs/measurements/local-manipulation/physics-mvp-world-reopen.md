# Reopening 64 GPU physics worlds

The RTX 2070 previously lost access to Vulkan as the simulator opened and closed worlds. The corrected simulator created 64 independent worlds on the same device. The first and last ran nine contact fixtures for 600 one-millisecond steps each. Every one of the 5,400 comparisons of full fixture state matched. The other 62 worlds each reproduced their first step. [Measurement and clean installation receipts](physics-mvp-world-reopen.json)

The blue sphere is the rigid load, and the orange sphere is the end of the constrained material. The five dots show the distance between that end and its anchor. Teal and orange anchors distinguish the two compliance ranges. The replay shows the 64th world from 0 to 600 ms. The gz-web-rs browser checked all 121 frames against the recording and returned to time zero on reset.

![Nine GPU contact fixtures in gz-web-rs at 215 milliseconds](physics-mvp-world-reopen.jpg)

## Play the recorded run

With the local CPU package installed and gz-web-rs serving on port 8082, run these commands from the simulator checkout. Put the package's bin directory on PATH.

```sh
mkdir reopened-worlds
tar -xJf docs/measurements/local-manipulation/physics-mvp-world-reopen.tar.xz -C reopened-worlds
gz-sim-rs reopened-worlds/replay --server --replay --web-viewer 9002
```

Open the viewer and press Play. The installer guide also gives the frontend startup command. [Open gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F) · [Installation guide](../../LOCAL_CPU_MVP.md)
