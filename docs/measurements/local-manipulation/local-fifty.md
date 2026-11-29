# Fifty local physics development phases

This campaign follows the release roadmap from contact accuracy through single-machine observation, GPU batching and a wheeled robot on mixed surfaces. Each group has an executable, independent checks and a gz-web-rs recording. The numbered guides record which limits the measured workloads meet.

| Phases | Runnable increment | Evidence |
|---|---|---|
| 1–12 | Measure a suspended gripper as its grasp begins slipping on CPU and GPU | [Gripper slip course](gripper-slip-course.md) |
| 13–24 | Read the motions of a large Bevy warehouse in bulk and compare with the public ECS data | [Warehouse observations](warehouse-bulk.md) |
| 25–36 | Drive and observe two different robot topologies in the same GPU population | [Mixed GPU robot course](gpu-mixed-course.md) |
| 37–46 | Drive a stock Gazebo robot across mixed-traction surfaces | [Wheel contact and braking](traction-course.md) |
| 47–50 | Verify repeatable solver outcomes, coverage, native playback and the installable preview | See below |


## Run the previews

| Course | Open gz-web-rs | What to look for |
|---|---|---|
| Suspended gripper | [Release the load](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11588%2F) | A weakening grip lets the suspended sphere slide and land. CPU and GPU recordings for each case are included. |
| Warehouse | [Watch the swept sensors](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11589%2F) | The viewer samples three decks while the simulator reads motions from the full fleet. |
| Mixed GPU batch | [Watch the arms and grippers](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11590%2F) | The arms reverse direction. Grippers with friction lift the sphere, while open or frictionless controls leave it on the table. |
| Wheels on ice | [Governor on](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11591%2F) · [Governor off](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11592%2F) | The left wheel spins on the blue low-friction tile. Limiting spin trades travel distance for heading accuracy. |

The links use the local viewer on port 8082. Press Play once the scene loads. The package guides explain how to reproduce or serve each recording after moving the preview to another machine. [CPU preview](../../LOCAL_CPU_PACKAGE.md) · [Optional GPU programs](../../LOCAL_GPU_PACKAGE.md)
