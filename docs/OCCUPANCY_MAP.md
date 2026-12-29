<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Occupancy map export

```sh
gz-sim-rs world.sdf --world warehouse --export-map maps --map-height 0.3
```

writes `maps/map.pgm` and `maps/map.yaml`, which ROS map servers read, and exits
without stepping. It needs no GPU, display or transport, so a build can run it.

| Option | Default | Meaning |
| --- | --- | --- |
| `--map-height` | 0.5 m | Middle of the slab; whatever touches the slab is occupied |
| `--map-half-thickness` | 0.1 m | Half the slab's thickness |
| `--map-resolution` | 0.05 m | Side of a cell |
| `--map-padding` | 1 m | Free margin around everything the slab cuts |

`gz_sim_scene::occupancy_map` gives the same map of a loaded `Simulation`.

- The map shows collision shapes, which are what lidars and contacts meet, not visuals.
- A cell is occupied if any part of it overlaps a shape. Boxes, spheres, cylinders
  and capsules are filled. A mesh is a surface, so a cell inside it is free. Round
  shapes are cut as 64-sided polygons.
- Only fixed bodies are on the map. Bodies that can move are left out, wherever they
  stand, and so is a link welded to the world by a joint. The TPE engine does not tell
  the two apart, so the export refuses it.
- A plane below the slab is free ground. A plane that touches the slab is an error,
  and so is a slab that cuts nothing.
- Every cell is free or occupied; none is unknown.
