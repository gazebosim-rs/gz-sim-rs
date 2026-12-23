# v2.2.0: drive, sense, reset and replay

R26 delivers one complete wheeled-robot workflow built on the accepted 2.1/Main
foundation. This is implementation scope, not an acceptance record.

Run instructions: [wheeled workflow](WHEELED_WORKFLOW.md).

## User outcome

Launch a differential-drive robot in a small obstacle course, using the existing
Rapier-backed multifidelity path for its freely rotating caster. Drive, turn and
brake; inspect odometry and mounted-lidar observations. A simple controller stops
before an obstacle using the scan, including a separately placed obstacle not
encoded into the controller. Reset restores robot, sensor and controller state;
the same command sequence reproduces the outcome within stated numeric tolerances.
Record and replay the motion in gzweb with time-correlated observations explaining
why the controller stopped. Supply a reproducible setup from the tagged source.

The release also includes the already accepted eleven-step walking improvements
on Main. Additional walking development is not on this release's critical path.
No SLAM, general navigation, ROS integration, fleet coordination or new physics
backend is included. The obstacle controller is a simulation example, not a
physical robot safety system.

## Acceptance

- Complete implementation, meaningful regression source, documentation and
  independent Source review before one consolidated required check cycle.
- Exercise actual Rapier motion, turning, odometry, sensor-driven braking at two
  obstacle placements and reset repetition; malformed, absent and stale sensor
  observations must not authorize forward motion.
- Demonstrate live controls and recording/replay in the real gzweb application,
  including pause/reset and owned qualification shutdown. Preserve the owner's
  separate persistent demo unchanged.
- Pass normal staged hooks, strict coverage, exact hosted/downstream checks and
  independent local/official audits using existing procedures. Reuse unchanged
  evidence only where the maintained gates permit it.
- Publish qualified Main and a new immutable source tag v2.2.0 with changelog.
  The existing v2.1.0 tag and historical evidence remain unchanged.

## Verification performance

Investigate executable retention/relink cost under the existing authenticated
cache budgets. The previous hosted cycle took 47m47s; its critical renderer job
spent 13m52s compiling despite a cache hit. Target a complete warm verification
cycle below 45 minutes without deleting tests or weakening gates. Record actual
local, hosted and inclusive delivery time; distinguish controlled measurements
from observations on changed source or different runners. Failed attempts remain
failed and their time remains included. No new receipt or launcher framework.

## Status

The first candidate failed course admission and formatting. The caster correction
then exposed stale entity handles after world reset, two version-related
verification fixtures and a missing explicit CLI companion in runtime qualification. Those failed candidates and their evidence remain intact.
The current correction resolves reset entities through stable public IDs and
updates the exact version fixtures and companion roster without weakening their checks. Required
qualification, application proof, audits and publication remain pending.
