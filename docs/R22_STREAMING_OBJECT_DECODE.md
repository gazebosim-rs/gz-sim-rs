# R22: bounded streaming decode of authenticated coverage objects

R21 is accepted at Main `a7cfec412961250caccdc4aa7dc31ca506b8b263`.
Its original review run 50968726707/1 measured 219.309 seconds in selected-object
decode out of 435 seconds in the core verifier. Nested decompression took
83.341 seconds and extraction 113.237 seconds. Each profile selected one archive;
parallelizing separate archives would not improve that observed workload.

## Bounded change

Stream the authenticated zstd object archive directly into validated extraction,
avoiding the intermediate expanded-tar write and read. Extend the maintained
process owner narrowly for bounded binary consumption and concurrent stderr
draining. Keep profile order and logical object mapping unchanged. Do not create
an unmanaged pipeline or a new transport, launcher or reporting framework.

Preserve compressed input size, SHA256 and custody; exact member allowlists,
regular-file type, mode, sizes, PAX restrictions, duplicate/link/traversal/sparse
rejection; extracted hashes and ELF checks; all source, RAW and coverage proof.
Count every expanded byte, including metadata and padding, against the existing
expanded-byte bound. A tar parser stopping does not prove decoder success:
require complete member closure, valid bounded end padding, decoder EOF and
actual zero exit. Truncation, extra data, overflow and nonzero exit must fail.

Keep bounded buffering and stderr, fresh and dynamic resource floors, the
original operation deadline and decompressor cap, owned process-group
termination/reaping and identity-guarded cleanup. Preserve Fuel, the persistent
demo, pending/frozen trees, compiler products and all original evidence.

## Verification and performance

Complete implementation, meaningful regression source, documentation and
independent review before one consolidated required check cycle. Batch real
failures before affected reruns; reuse valid checks and warm compiler products.
Regress successful equivalent extraction plus malformed/truncated/extra/oversized
streams, parser failure, cancellation, stderr pressure, timeout and nonzero decoder
exit. Keep staged hooks, strict coverage, hosted CI, independent local/official
audits and actual Main reuse/downstream proof before acceptance.

Use the existing stage logs to compare the same outer selected-object-decode
boundary with R21, and report core/companion verifier, whole hosted cycle and
inclusive delivery time. Nested stages overlap and must not be added twice.
Report observed seconds and percentages, including regressions; different hosted
runners are not a controlled benchmark. No speedup is promised before results.
Forty-five minutes remains a performance goal, not an extensible operation
watchdog. Ship checked R22 to Main without a new version, package or tag.
