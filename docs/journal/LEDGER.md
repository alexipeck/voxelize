# Conversation Ledger

Date-ordered record of what was claimed, disputed, decided, built and tested.
Append-only: newest date last, and existing entries are never rewritten. A past
entry stands even when it turned out to be wrong — correct it with a new entry
that references it.

Format and conventions: the `journal` skill.

---

## 2026-10-21

### 15:14 · Critique of the live-scene implementation plan against the `live` branch
`session b8a64a31` · `live` @ `858a388` · [transcript](transcripts/2026-10-21--b8a64a31.jsonl)

- **test** — Quality gates on `live` vs `master`.
  - evidence: `cargo test --all-targets` passes (40 unit + 1 integration). `cargo +1.95.0 check --all-targets` passes (MSRV holds). `cargo clippy --all-targets -- -D warnings` fails with 8 errors and `cargo fmt --check` fails, all in offline files (`lib.rs`, `pipeline.rs`, `voxel_grid.rs`, `cancel.rs`, `main.rs`). `master` fails the same way, so these failures were already there before the live work. The new `src/live/` code passes both.
- **claim** — The plan contradicts itself here. Phase 6 acceptance requires clippy and fmt to pass, but §1 says to document baseline failures and not rewrite offline code. The implementer left the failures in place and did not report them.
- **test** — Ran `bench_live` in release at HEAD on an M4. The numbers match `docs/live-benchmarks.md` within run-to-run noise, even though that doc says it was measured before 858a388. Ray throughput is about 68–83 M cell events/s.
- **test** — Wrote a synthetic scan benchmark in the scratchpad (not committed). Setup: 0.2 m voxels, uniform directions, one source per 230k-ray scan, publishing each scan.
  - evidence: with 1–30 m range, 89.4 cells/ray, 0.65 M rays/s, 57.9 M events/s. Publish averaged 1.9 ms (max 5.4 ms, about 1,439 chunks), which is 0.5% of writer time. With 1–10 m range, 31.9 cells/ray and 2.10 M rays/s.
  - evidence: the per-scan unique cell count is 7.5× (30 m) to 30× (10 m) smaller than the event count. Hits are placed throughout the volume rather than on surfaces, so treat the factor as indicative.
- **test** — Reader/writer coupling: with 200k published chunks, `snapshot_all` takes 7.3 ms end to end. While 2 readers loop on it, `publish` p50 stays at 0.007 ms but max rises to 3.2 ms. A reader can stall the writer thread through the index lock.
- **claim** — The plan's cost model is wrong for ray mode. It anchors on 5–40 cells/ray and puts most of its risk text on publication. Measured, per-cell DDA updates dominate (≥99% of writer time), and the plan rules out both levers that address that cost: per-scan dedup semantics and spatially sharded writers.

### 15:49 · User answers on the plan critique: quantization, ordering, sharding, readers
`session b8a64a31` · `live` @ `858a388` · [transcript](transcripts/2026-10-21--b8a64a31.jsonl)

Continuation of the 15:14 entry above.

- **rebuttal** — On ray cost: "I'm well aware of the costs of this." The user's earlier DDA project only needed line of sight, so it could stop early. Here every traversed voxel is needed.
- **decision** — The user wants endpoint quantization as an explicit opt-in feature: snap source and hit to voxel centres, collapse to unique voxel→voxel pairs, and run one full DDA per pair. Its precision effects must be discussed before it is built.
- **note** — The user asked whether that is what I meant by "merging duplicates". It is not. I meant collapsing cell updates within a scan (OctoMap style, exact geometry). Theirs collapses rays and trades geometric precision. The two can be combined.
- **rebuttal** — The user's reading of "do not reorder" was: "to ensure that the time we have for each point is correct so that it can be registered correctly".
- **decision** — Spatially sharded writers, each owning separate chunks: the user likes the idea. Design to be discussed before building.
- **decision** — Change notification is not needed. The reader runs voxel path planning (possibly A*) and does not track what changed.
- **note** — The user will have the ROCK 5T within a few days.
- **decision** — Authorised to fix the other problems from the critique. Anything the user discussed, or anything that changes precision, comes back for discussion first.
- **test** — Endpoint quantization vs. exact rays, measured on the synthetic warehouse scan (`examples/bench_scan/scene.rs`). Setup: 10 scans of about 221k returns, log-odds ±0.85/−0.4. A "surface cell" is any voxel that contains a return.
  - evidence: at 0.2 m, voxel→voxel pairs mean 3.4–4.2× fewer traversals but only 2.2–2.6× fewer cell events, because long rays rarely share a pair. At 0.4 m it is 9.4× fewer traversals and 5.7× fewer events. At 0.1 m, 1.8× and 1.3×.
  - evidence: surface cells left free after 10 scans:
    - exact per-ray: 39–52%
    - pairs traced centre-to-centre: up to 61–66%, worst when a surface lies on a voxel boundary
    - pairs traced to the centroid of their sources and hits: within 1 point of exact
    - per-scan cell dedup with hit-wins, exact geometry: 12–26%, with 5.5–59× fewer model updates
  - evidence: DDA stepping alone runs at about 3.4 M rays/s (about 310 M cell steps/s). The full library path runs at 58–71 M cell events/s. So about 80% of per-cell cost is the store/model update, not stepping. The promotion threshold (1/64/256) makes no difference for rays.
- **claim** — Grazing-angle surface erosion comes from the update rule, not from DDA precision. Even exact per-ray traversal frees 40–50% of surface cells. This should go to the user as a formula decision, ahead of quantization.
- **decision** — Fixed the pre-existing clippy and fmt failures in the offline code without changing behaviour. Changes: `#[allow(clippy::too_many_arguments)]` on two pipeline functions, `is_multiple_of`, `div_ceil` on a `u32`, dropped a `.clone()` on a `Copy` type, struct-literal `Point` init, plus `cargo fmt`. The user authorised fixing the non-design problems.
  - evidence: CLI outputs before and after were compared by header and sorted point set on a seeded 300k-point LAS and LAZ fixture: voxel sizes 0.25 and 0.7, and with `--counts-as-intensity --include-classification 2,3,5`. All 4 match. Byte comparison isn't possible because output point order varies from run to run (HashMap). `clippy -D warnings` and `fmt --check` are now clean.
- **decision** — Added a board benchmark: `examples/bench_scan` (synthetic warehouse scans, paced or max-rate, per-thread CPU and RSS from /proc, publish percentiles, an A*-style reader) plus `scripts/bench_board.sh` (core pinning, system and thermal capture, generic vs `cortex-a76` builds, a soak run). The plan required ROCK 5T numbers, which an agent cannot produce, so this replaces that criterion with a script the user runs.
- **test** — `bench_scan` host matrix on the M4 (8 s per case, 0.2 m, 40 m, 2.3 M returns/s sensor). Point presence 53.8 M/s. Rays 0.85 M/s at 89 cells/ray (77 M events/s). Paced at 2.3 M/s, the ray writer was late on 79 of 80 scans. At 0.5 M/s it kept up. Voxel 0.1 m: 0.42 M rays/s, publish p99 11.6 ms. Voxel 0.4 m: 1.66 M rays/s. Region-snapshot reader: 50–65 M lookups/s. The `/proc` CPU and RSS paths and the shell script are untested here (no Linux machine available).
- **decision** — Wrote `docs/live-scene-plan.md`, replacing the 2026-10-20 plan. It states each invariant once as MUST/SHOULD, gives the measured cost model, and documents the API as implemented. It corrects the integration example and adds a board measurement procedure. The user's points and anything that changes precision are listed as open decisions D1–D9 with options and recommendations, not implemented: update rule/erosion, scan cell dedup, endpoint quantization, shard writers, reader structure, dropping the journal, recency, budgets, no-return beams.
- **deviation** — Small library change: `ray.rs` lost two unreachable error branches. An internal traversal failure now always returns `Err` with stats, never `Ok` counted as invalid. The `TraversalFailed` message now says the ray may be partly applied.
- **test** — Final gates on the working tree: fmt, clippy `-D warnings`, `cargo +1.95.0 check --all-targets` and `cargo test --all-targets` (40 + 1) all pass. Nothing is committed.

### 18:57 · Follow-up: quantization dropped, 0.1 m voxels, order-independent votes, path-change trigger
`session b8a64a31` · `live` @ `858a388` · [transcript](transcripts/2026-10-21--b8a64a31.jsonl)

Continuation of the 15:49 entry above.

- **verdict → I was right** — Centre-to-centre endpoint quantization erodes surfaces. User: "I do see the issue with my endpoint quantization idea. Maybe we won't do that."
- **decision** — Voxel size is 0.1 m for now (user).
- **note** — The user asked whether the path traced for one voxel→voxel pair can be reused as a hint for another ray with the same pair.
- **decision** — Each ray must still count. The user framed hits and frees as votes: "collapsing into fewer results could be considered as votes blocked vs votes free. But we still need each to count."
- **rebuttal** — On ordering: "I don't think it should matter what order we process the points in, they should get roughly the same result regardless of the order within reason depending on what we store for each voxel... I do think it should be deterministic."
- **decision** — Change notification is not needed in general. The use case that does need it: once a path is planned, an update on that path should trigger a replan.
- **test** — Order sensitivity and vote counts (`examples/vote_order_study.rs`, 10 scans, about 2.2M exact rays).
  - evidence: clamped log-odds with rays shuffled within each scan changes the class of 0.004% of voxels at 0.1 m (0.056% at 0.2 m), but some cells swing the full range (8.0). Integer votes (hits, misses) give a bit-identical map under shuffling.
  - evidence: surface cells left free at 0.1 m: clamped log-odds 39.3%. Votes with blocked at a hit share of ≥50 / 20 / 10 / 5%: 46.3 / 27.7 / 13.6 / 3.5%. Spurious returns are not modelled, so low thresholds look better here than they will in the field.
  - evidence: the user's pair-hint with votes (each unique voxel pair traced once along its first ray, weighted by its count) gives 1.81× fewer traversals and 1.33× fewer cell writes at 0.1 m (3.4× / 2.18× at 0.2 m). Voxel classes differ from exact votes in 0.06–0.09% of voxels at 0.1 m.
  - evidence: the most-crossed voxel took 145k misses in 10 scans (about 14.5k per scan), so u16 counters would overflow within one scan. u32 lasts hours.
- **test** — `bench_scan` at 0.1 m, 20 s max rate: 178 cells/ray mean, p95 395. Chunk side 16: 79 M events/s (0.44 M rays/s), publish p99 5.7 ms, about 87 MB working + 87 MB published for 15.7 M observed voxels. Side 32: 89 M events/s (+12%) but 135 MB per copy (+55%). The two-u16 evidence cell runs at the same speed as f32.
- **test** — Capping how far each ray marks free space, at 0.1 m in the warehouse (median range 11.5 m): 10 m cap gives 1.6× fewer cells, 20 m gives 1.09×. Small lever in an enclosed scene.
- **claim** — At 0.1 m the target needs about 416 M cell events/s, 4.7–5.3× one M4 core. Expected levers: shard writers (≤ cores), store-path work, pair-hint 1.3×, side 32 1.12×. Board numbers are needed before choosing.
- **decision** — Updated `docs/live-scene-plan.md` to revision (b). Decided: 0.1 m voxels, centre quantization dropped, every ray counts, deterministic and order-independent by default. Recommended: votes as the default model (D1), and a `wait_for_generation` replan trigger in place of the chunk journal (D6). Optional: pair-hint (D3). Withdrawn: scan cell dedup (D2). New decisions: memory growth at 0.1 m (D10) and free carving range (D11). Nothing in the library changed.
- **decision** — `bench_board.sh` now defaults to 0.1 m (`--voxel` overrides), with a 0.2 m comparison case. A paced `bench_scan` run now also stops at its wall-clock length and reports the backlog. Before this, a writer that could not keep up made the case run several times longer. The host paced row was refreshed: 31 of 32 scans late at 0.2 m.
- **test** — Gates after these changes: fmt, clippy `-D warnings`, MSRV 1.95.0 check and `cargo test --all-targets` all pass. Nothing is committed.

### 19:30 · Follow-up: runtime voxel size, caching dropped, scene renders, publish once per pass
`session b8a64a31` · `live` @ `858a388` · [transcript](transcripts/2026-10-21--b8a64a31.jsonl)

Continuation of the 18:57 entry above.

- **rebuttal** — On 0.1 m: "0.1m voxels is not a hard limit, it should be parameterizable at runtime, it's just what I want to use." The plan's "decided" wording overstated it. Voxel size is already a runtime parameter (`VoxelGeometry::new`); chunk side is compile-time.
- **decision** — The user drops path caching (pair-hint): "caching in this case may be futile because the sensor is scanning approximately an entire hemisphere per pass. I know that caching causes quite a lot of branching."
- **note** — The user's sensor covers roughly a hemisphere per pass, every 100 ms. The synthetic sensor so far is a ±22.5° band.
- **decision** — The user proposes publishing once per completed pass, with the planner checking its path once per pass. A faster sensor would publish and check at its own faster pass rate.
- **note** — The user asked for screenshots of the test environment.
- **test** — Field of view at 0.1 m with u32 votes (`bench_scan --model votes`, max rate). Band ±22.5°: 178 cells/ray, 72 M events/s, publish p50 7.2 ms over about 4,600 chunks, 144 MB per copy. Upper hemisphere (0–90°): 150 cells/ray, publish p50 7.2 ms, about 4,100 chunks. Lower hemisphere (−90–0°): 58 cells/ray, 1.24 M rays/s, publish 1.3 ms.
- **test** — Publish cost per pass with an upper hemisphere at 0.1 m, at the same 2.3 M returns/s. Votes: about 4,100 / 4,060 / 3,960 dirty chunks and p50 7.5 / 6.3 / 6.1 ms per publish at 10 / 20 / 40 Hz passes. Log-odds: about 4.1 / 4.0 / 3.8 ms. A pass dirties almost everything in view however few points it has, so publish CPU per second grows linearly with pass rate (votes on the host: about 7.5% → 12.7% → 24% of a core).
- **verdict → partly wrong (mine)** — My "surface cells left free = dangerous false free space" metric overstates the risk. The scene renders show why. With the floor exactly on a voxel boundary, the layer above it is genuine free space; a return lands there only through noise. With the floor mid-voxel, the voxel is partly free space. The dangerous case is thin obstacles thinner than a voxel, and the synthetic scene has none yet. Votes with a read-time threshold still give the planner the control.
- **decision** — Added `examples/scene_render.rs` and its output in `docs/images/test-scene/`: top view, two perspective views (band and upper hemisphere) and two 0.1 m vote-map slices. `bench_scan` gained `--elevation-min/--elevation-max` and `--model votes`.
- **decision** — Plan revision (c). Voxel size is a runtime parameter with 0.1 m as the operating value. D3 (quantization and path caching) is dropped. D6 is now "publish once per sensor pass" (already how `publish()` works) plus the `wait_for_generation` recommendation. New D12 covers per-pass publish cost: (a) raw cells, (b) a minimum interval, (c) a 2-bit class grid that copies only chunks whose class flipped and lists the flipped voxels for the replan trigger; recommend (a), then (c) if the board needs it. D1 now notes the thin-obstacle caveat. Library code unchanged; gates pass; nothing committed.

### 22:21 · Follow-up: thin obstacles, larger voxels, voxel renders, per-pass test data
`session b8a64a31` · `live` @ `858a388` · [transcript](transcripts/2026-10-21--b8a64a31.jsonl)

Continuation of the 19:30 entry above.

- **rebuttal** — On thin obstacles: "if a point hits within one of those voxels, it still becomes a member of that voxel. So in theory, it's fine as long as it's something hits it." True in point mode and under an "any hit" or "at least N hits" rule. In ray mode, under a hit-share rule, rays passing beside a thin object inside the same voxel add misses that can outvote its hits.
- **decision** — The vehicle is about 55–60 cm wide and should not fly close to anything, so 0.1 m voxels may be excessive. The user is considering 0.2–0.25 m, possibly larger. Voxel size stays a runtime parameter.
- **note** — The user observed that none of the rendered images showed a voxel scene. They took the warehouse to be a generator of test point clouds. The last two images were in fact 2D slices of the voxel map.
- **decision** — Test data should be a point cloud split into 100 ms sensor passes, matching the real sensor's samples.
- **test** — Voxel size with u32 votes on the host (8 s, max rate). Band / upper hemisphere: 0.2 m 89 / 75 cells/ray, 0.87 / 1.02 M rays/s, publish p50 about 0.9 ms, about 25 MB per copy. 0.25 m 72 / 60 cells/ray, 1.07 / 1.25 M rays/s, publish p50 about 0.5 ms, about 14 MB. 0.4 m 1.62 / 1.88 M rays/s. At 0.25 m with a hemisphere sensor, one host writer is about 1.8× short of 2.3 M/s.
- **decision** — Added `examples/export_passes.rs`: one binary PLY per 100 ms pass (x y z hit, sx sy sz sensor origin at fire time, t in pass) plus `passes.csv`. Checked on 3 hemisphere passes: about 226k returns each, 6.3 MB, ranges 1.5–40 m, t 0–0.1 s. `scene_render` now also draws the vote map as 3D voxels (`map-voxels.png`, 0.2 m) and takes a voxel-size argument.
- **decision** — Plan revision (d): 0.2–0.25 m is the likely voxel size, and the cost-model table now covers 0.1, 0.2, 0.25 and 0.4 m. D1 now recommends a hit-count floor in the planner's rule so thin obstacles stay blocked. D10 and D12 are de-emphasised at 0.2–0.25 m. `bench_board.sh` defaults to 0.2 m and adds hemisphere vote cases at 0.2 and 0.25 m. Gates pass; library code unchanged; nothing committed.

### 22:40 · Follow-up: configurable threshold, hit-share images, copies, board GPU
`session b8a64a31` · `live` @ `858a388` · [transcript](transcripts/2026-10-21--b8a64a31.jsonl)

Continuation of the 22:21 entry above.

- **decision** — The 10% hit-share threshold must be configurable.
- **decision** — The user wants an image of hit share per voxel as a scalar field, "this will basically become a probability".
- **verdict → I was right** — On thin obstacles, the user agreed that rays through a voxel count as misses: "you are right that lines that go through the voxel count as a non-hit". Their operating mode is the safest one: blocked if there is any non-zero chance of a hit, i.e. any hit.
- **note** — The user asked whether "MB per copy" means keeping two or three copies of the scene, like double buffering where the latest can be read while processing continues in lock step. Requirement: nothing should truly block ingestion, but reads must be possible.
- **note** — The board has 4 performance (A76) and 4 efficiency (A55) cores, plus a GPU that runs OpenCL, with unified memory.
- **decision** — Added `VoteModel`, `Votes { hits, misses }` (`hit_share()`) and `BlockedRule::new(min_hits, min_hit_share)` / `BlockedRule::any_hit()` to the library (`src/live/votes.rs`, new `LiveError::InvalidBlockedRule`). The 10% threshold is now configurable here and in `scene_render` (`--blocked-share`, `--min-hits`). This is the first library change since the critique, made because the user settled on votes, hit share as a probability, and a configurable rule.
  - evidence: 3 new tests: rule thresholds and validation, saturation, and maps bit-identical when rays arrive forwards, reversed or interleaved. 43 unit + 1 integration tests pass; fmt, clippy `-D warnings` and MSRV 1.95.0 pass.
- **test** — Hit share at 0.2 m after 10 passes: 174k of 1.53 M observed voxels have hits; share p10 5.3%, p50 53.7%, p90 100%. Spread is wide enough for a linear colour bar. New images: `share-voxels.png`, `share-slice-1m.png`, `share-slice-floor.png`.
- **decision** — Answered the copies question in plan §4. There are two resident copies (working and published), double-buffered at chunk level by copying only changed chunks on publish. A slow reader keeps a transient third copy of only the chunks that changed while it held them. Readers never block inserts. The only remaining wait is the brief index write lock in publish (D5 (c) would remove it). Whole-map lock-step double buffering would need a full copy or double ingestion, and would make the writer wait for readers.
- **decision** — Added plan D13 (GPU ingestion via OpenCL on the Mali-G610, unified memory). Votes make GPU atomics deterministic. A rolling dense window would give flat storage. Risks: contention at the sensor and ray-length divergence. Prototype only if the CPU falls short. `bench_board.sh` now records the GPU driver and `clinfo`, runs one A55 case and 2- and 4-scene parallel cases on the A76 cores. Its helpers were tested with a fake `taskset`; the full script is still untested on Linux.

### 22:50 · Follow-up: every traversed voxel, heatmaps, division-free arithmetic
`session b8a64a31` · `live` @ `858a388` · [transcript](transcripts/2026-10-21--b8a64a31.jsonl)

Continuation of the 22:40 entry above.

- **note** — The user pointed out that the scene images only drew voxels with hits, though every traversed voxel takes part in the calculation. The map does store every traversed voxel; only the renders filtered them. At 0.2 m after 10 passes there are 1.53 M observed voxels, 174k of them with hits. A render is not needed now, but a heatmap would be wanted in a visualiser.
- **note** — The user asked whether cells can be kept so that updates use multiplication and path planning uses multiplication or other simple arithmetic, instead of the division that hits ÷ (hits + misses) implies.
- **test** — Cost of a blocked test per voxel on the M4 (16 M cells, black-boxed loads). Load only 0.43 ns. Any hit 0.66 ns. Integer cross-multiply 0.42 ns. Old f64 `BlockedRule` 0.98 ns. f64 division 0.66 ns. Integer log-odds score 0.41 ns. All variants agree on 221,719 blocked cells. Map lookup is about 15–20 ns, so division is not the bottleneck for path planning.
- **decision** — `BlockedRule::is_blocked` is now integer only: `hits << 16 >= floor(share · 65536) · total`, rounding the threshold down so it can only block more. It measures 0.43 ns.
  - evidence: new test `integer_rule_matches_exact_ratios` checks shares 1/10, 3/10, 1/4, 1/2 and 1/20 against exact rationals for every hits, misses in 0..300. Saturated counts are covered. 44 unit + 1 integration tests pass; clippy, fmt and MSRV pass.
- **claim** — No division is needed anywhere. Updates are integer adds. Any threshold on hit share equals a linear log-odds score `(D−N)·hits − N·misses ≥ 0`, so votes already hold the additive log-domain form. Graded A* costs should be additive `−log(1−p)`, precomputed per changed voxel at publish or computed lazily with a lookup table. Recorded in plan D1, with u16 counters plus halving decay in D7 and the heatmap visualiser in §9.

### 23:00 · Follow-up: why decay; GPU kept in reserve
`session b8a64a31` · `live` @ `858a388` · [transcript](transcripts/2026-10-21--b8a64a31.jsonl)

Continuation of the 22:50 entry above.

- **rebuttal** — "Why are you suggesting adding decay? As in, I presume that this is over time that that matters less."
- **verdict → both partly right** — Decay is about old evidence mattering less, but driven by new evidence rather than by the clock. Under any-hit, a voxel hit once stays blocked forever, however many later rays pass through it. Moved objects, stray returns and pose-drift smears therefore accumulate as permanent blocks. My plan wording ("a requirement") was too strong: in a static scene, with short flights and good LIO, it may not be needed. It depends on the environment.
- **decision** — The GPU stays in reserve. User: "I don't believe it'll be more efficient to use the GPU. I've done this exact DDA math on CPUs, and they are very good at it." It is there if compute ever becomes the constraint. This fits the measurements: DDA stepping alone runs at about 310 M cells/s on one host core, and the per-voxel store write is about 80% of the cost.
- **decision** — Plan revision (g). D7 now explains decay as evidence-triggered and conditional on the environment. It recommends cap-triggered halving if decay is needed, because it only forgets voxels still being observed. Time-based decay is not recommended, because it forgets obstacles out of view. D13 (GPU) is parked in reserve. No code changed.

### 23:10 · Follow-up: decay representation and modes; memory and flight area
`session b8a64a31` · `live` @ `858a388` · [transcript](transcripts/2026-10-21--b8a64a31.jsonl)

Continuation of the 23:00 entry above.

- **decision** — "maybe decay is necessary." The user asked whether a different stored value would update more efficiently with decay, allowing exponential decay "such as inverse square or inverse cubed". If cap-halving is better, they suggested configurable decay modes.
- **note** — Memory is not the main constraint. The flight area is about 50 × 50 m, but the LiDAR will see a much larger area.
- **claim** — Inverse-square and inverse-cube are power laws, not exponentials. Only exponential decay can be kept in a fixed-size cell with one multiply per step. A power law needs the vote history, or an approximation as a sum of two or three exponentials.
- **decision** — Prototyped decay in the examples, not the library: `examples/bench_scan/decay.rs`. Counts are fixed-point (1/256 vote) with a per-voxel pass stamp, and decay is applied on a voxel's first update in each pass. Modes are `none`, `exp:keep` and `cap:votes`, configurable as the user suggested. Power-law decay (1/age², 1/age³) is not offered: it cannot be kept in a fixed-size cell and would need two or three exponential accumulators.
- **test** — Ingest cost on the host at 0.25 m, upper hemisphere, two runs. `VoteModel` 74.6–74.9 M events/s; prototype `none` 70.4, `exp:0.9` 70.3–70.8, `cap:1000` 70.6–71.0. Publish p50 0.52 ms → 0.65–0.71 ms. The decay maths is free; the 12-byte cell costs about 5–6% ingest and about 30% publish.
- **test** — `examples/decay_study.rs` at 0.25 m: hovering sensor, 1 × 1 × 1.5 m box present for 20 passes then removed for 60. Box voxels are those with no hits when the box is absent.
  - evidence: without decay, any-hit never clears the box and a 10% share rule clears half in 38 passes. With `exp:0.7`, any-hit clears all in 29 passes, a 0.5-vote floor in 18, and the share rule in 5. With `exp:0.9` and any-hit, not within 60 passes. With `cap:200` and any-hit, 41 passes.
  - evidence: other blocked voxels kept at the end: 96.2–100%.
  - evidence: the first version of the study wrongly counted floor voxels next to the box; it was fixed with a no-box reference run before these results were taken.
- **decision** — Plan revision (h): D7 now carries the modes, cost and behaviour tables, and recommends library-level configurable decay defaulting to `none`. D10 is deprioritised: the user's flights are about 50 × 50 m (the LiDAR covers about 130 × 130 m), and memory is not the constraint. Gates pass; nothing committed.

### 23:33 · Decay modes moved into the library
`session b8a64a31` · `live` @ `858a388` · [transcript](transcripts/2026-10-21--b8a64a31.jsonl)

Continuation of the 23:10 entry above.

- **decision** — The user asked to "Move the decay modes into the library as a configuration on the vote model (none, exponential, cap-halving; default none), with the pass boundary at publish, and keep cells at 8 bytes if practical."
  - Library: `VoteDecay::{None (default), Exponential { keep }, CapHalving { cap_votes }}` and `VoteModel::new(decay)`. `Votes` is now in 1/256 vote (`Votes::UNIT`, `from_votes`, `hit_votes`, `miss_votes`); `BlockedRule::new(min_hits: f64 votes, share)`; new `LiveError::InvalidVoteDecay`.
  - `RayUpdateModel` gained `needs_pass_end()` and `pass_end(&mut cell)`, both defaulting to no-op. `RaySceneWriter::publish()` calls `pass_end` for the observed cells of dirty chunks before copying them. `WorkingChunk::for_each_observed_mut` supports this.
  - The examples use the library model (`bench_scan --decay`); the prototype `examples/bench_scan/decay.rs` was deleted.
- **deviation** — Semantics differ slightly from the prototype: decay is applied after the pass's votes (at publish) rather than before them. Share-based results are identical; absolute-hit rules clear about one pass sooner.
- **test** — First library design: a separate 1-bit-per-voxel touched array. Measured: none 73.2–73.9 M events/s; exp:0.9 67.6–68.3; cap:1000 67.5–68.9 (about −7.5%). Publish p50 about 0.55 ms in every mode.
- **decision** — Replaced it with a flag in the top bit of `misses`. Overflow halving moved from 2^31 to 2^30 units (about 4.2 M votes), so the bit is free. `publish` clears the flag before copying, so readers never see it. Cells stay 8 bytes, with no extra memory.
  - evidence: none 74.4–75.3 M events/s; exp:0.9 73.9–74.3; cap:1000 73.3–74.9, about 1–2% and within noise. Publish p50 0.52–0.58 ms in every mode.
- **test** — 48 unit tests pass (chunk visit across promotion; validation; 8-byte cell; overflow halving and flag clearing; decay once per publish and only for updated voxels; cap only above the cap; maps identical under three ray orders and batchings for all three modes, with the flag never published), plus the integration test. fmt, clippy `-D warnings` and MSRV 1.95.0 pass.
  - evidence: `decay_study` with the library: keep 0.7 with any hit clears the box in 28 passes, the 0.5-vote floor in 17, share 10% in 5; other surfaces kept at 96.2–100%. `scene_render` output is pixel-identical to before the unit change.
- **decision** — Plan revision (i): D7 is marked implemented, with the cost and behaviour tables; the README and API section are updated. Nothing committed.

## 2026-10-22

### 14:46 · Commit of the session's work
`session b8a64a31` · `live` @ `858a388` · [transcript](transcripts/2026-10-21--b8a64a31.jsonl)

Continuation of the 23:33 entry on 2026-10-21.

- **decision** — The user asked to "Commit the working tree changes with a sensible message." Everything from the session goes in as one commit on `live`: library votes and decay, example harnesses and studies, the board script, docs, images, legend and this ledger. Chat transcripts stay out (their folder is git-ignored).
- **test** — Before committing: fmt, clippy `-D warnings`, `cargo +1.95.0 check --all-targets`, 48 unit + 1 integration tests and `bash -n scripts/bench_board.sh` all pass. All untracked files' modification times match edits made in this session.
- **deviation** — Pushing `live` (37f832a) from this session failed for lack of credentials. Over HTTPS there is no stored GitHub login and no `gh`. Over SSH, GitHub rejected `~/.ssh/id_ed25519` with "Permission denied (publickey)". The key may not be registered, or may need a passphrase the agent hasn't loaded. The user is to push from their own terminal; no credentials were entered or configured here.

### 14:55 · Idea: dual-resolution maps with cheap derivatives
`session b8a64a31` · `live` @ `37f832a` · [transcript](transcripts/2026-10-21--b8a64a31.jsonl)

Continuation of the 14:46 entry above.

- **note** — The user proposed running two maps:
  - a coarse ray map (about 0.2 m) with votes, as discussed;
  - a fine map at half the voxel size (8× the cells), tracking hit membership only, without DDA, as a high-resolution no-go map;
  - a derivative of both that weights the 8 fine voxels inside each coarse voxel.
  Planning would run on the coarse map. The goal is computationally cheap derivatives.
- **test** — Cost of the fine hit-only map, measured on the host (hemisphere sensor, 8 s): point presence at 0.1 m, chunk side 32, versus the coarse vote ray map at 0.2 m, side 16.
  - evidence: fine presence takes 2.7 ms per 230k-point pass at max rate (86 M points/s) and 10.5 ms per pass when paced at 2.3 M/s (the host is slower when idle between passes). Publish 0.2–0.7 ms. 745k hit voxels take 2.1 MB after 8 s paced.
  - evidence: the coarse ray map takes 241 ms per pass (0.96 M rays/s). At max rate, the fine map adds about 1% to the coarse map's work.
  - evidence: at 0.1 m, presence with chunk side 32 is 2.5× faster than side 16 (86 vs 35 M points/s).
- **claim** — Same grid origin, fine size exactly half the coarse, and fine chunk side 32 against coarse side 16 give identical chunk keys and 3.2 m chunks. The 8 sub-voxels of a coarse voxel are then bits in one paired fine chunk, so per-coarse-voxel masks and weights need no lookups. Risk: the fine map has no misses, so it never forgets; coarse free evidence could be used to clear its bits.

### 16:06 · Paired maps prototype
`session b8a64a31` · `live` @ `37f832a` · [transcript](transcripts/2026-10-21--b8a64a31.jsonl)

Continuation of the 14:55 entry above.

- **decision** — The user asked to "Prototype the paired maps: a coarse vote ray map and an aligned half-size hit-only map published together under one generation, with the 8-bit sub-voxel mask derivative and clearing of fine hits from coarse free evidence. Measure the cost."
  - Built `PairedSceneWriter` / `PairedReader` / `PairedSnapshot` / `ClearRule` in `src/live/paired.rs`: coarse `RaySceneWriter<VoteModel,16>` plus fine `PointSceneWriter<Occupied,32>` at half the size and the same origin. Both maps share chunk keys, and one `RwLock` index holds coarse, fine and mask layers with one generation.
  - Crate-internal helpers added: `WorkingChunk::{for_each_observed_mut(local, cell), for_each_observed_local, remove_local}`, `ChunkStore::{chunk, chunk_mut, forget_cells}`, writer `parts_mut`, `votes::was_updated`, and `PublishedSnapshot::new` made `pub(crate)`. New `LiveError::InvalidClearRule`.
- **test** — 56 unit tests pass, 8 of them new:
  - children and parents agree for all 4096 coarse locals;
  - fine keys divided by 2 equal coarse keys for 4 origins × 4 sizes × 4000 points;
  - one generation, and masks equal those rebuilt from the fine snapshot;
  - region bounds are applied at both resolutions;
  - the range filter applies to both maps;
  - clearing works with decay and does nothing without it;
  - `ClearRule` validation;
  - chunk removal, sparse and dense.
  fmt, clippy `-D warnings`, MSRV 1.95.0 and the integration test pass.
- **test** — Unexpected result: in the default release build, paired ingest (204–205 ms per pass) was faster than the coarse map alone (243.5–244.5 ms). With fat LTO and `codegen-units=1`, coarse alone is 207–208 ms and paired 210–211 ms. The ray path is about 15% slower when its generic code is instantiated in the example crate rather than the library. So every earlier ray rate from `bench_scan` (default build) is about 15% pessimistic. `bench_board.sh` now also builds with LTO, and the plan's §7 recommends LTO for applications.
- **test** — Cost of the paired maps with LTO (host, 0.2/0.1 m, hemisphere): ingest +1–2%, publish 7.2 ms vs 1.1 ms (fine copies plus masks about 3 ms, decay plus clearing about 3 ms), about 4% more CPU overall; memory +10% working, +15% published. The first clearing loop tried 8 children for every free coarse voxel and took 9.5–10.4 ms per publish. The current loop walks only existing fine voxels and checks their parents; `paired_study` results are identical.
- **test** — `paired_study` (coarse 0.2 m, hover, box removed after 20 passes).
  - evidence: keep 0.7 with clear (0.25, 1) clears half the box's 2081 fine voxels in 13 passes; 406 are left after 60.
  - evidence: 93 of the leftovers share a coarse voxel with a real surface, so they cannot be cleared through the coarse map. This is a structural limit.
  - evidence: real fine voxels present after the removal average 99.2–99.9%; surfaces hit only intermittently are cleared and re-added.
  - evidence: no decay means no clearing. keep 0.9 clears half in 47–53 passes.
- **decision** — Plan revision (j) adds D14 with cost and behaviour tables; README, benchmark doc and legend (Paired maps, Sub-voxel mask, Clear rule) are updated. Nothing committed.

### 17:01 · Commit of the paired-maps prototype
`session b8a64a31` · `live` @ `37f832a` · [transcript](transcripts/2026-10-21--b8a64a31.jsonl)

Continuation of the 16:06 entry above.

- **note** — The user pushed 37f832a themselves; `live` matched `origin/live` before this commit.
- **decision** — The user asked to "Commit the working tree changes with a sensible message." The paired-maps prototype goes in as one commit on `live`: library, bench mode, study, board script cases, docs, legend and ledger. Not pushed.
- **test** — Before committing: fmt, clippy `-D warnings`, `cargo +1.95.0 check --all-targets`, 56 unit + 1 integration tests and `bash -n scripts/bench_board.sh` pass. All changed files were last modified by 16:06, matching this session's edits. `examples/export_passes.rs` and `examples/vote_order_study.rs` were flagged as changed but have no diff from HEAD.

## 2026-10-28

### 18:42 · Scan accumulator prototype and the first ROCK 5T runs
`session 776d99f4` (run from the UAV repository; its transcript stays there, see `~/projects/UAV/docs/journal/LEDGER.md`, 28 Oct 18:04 to 18:42) · `live` @ `5be47ec`

- **test** — First ROCK 5T runs of `scripts/bench_board.sh` cases, from binaries cross-built on a Mac (the card has no Rust or internet): `bench-results/20261028T212626Z-rock5t` (quick) and `…T213635Z-rock5t` (full), each with the no-build copy of the script and its provenance. One A76: 0.23 M rays/s at 0.2 m, 40 m, band (20.8 M cell events/s, 3.7 times slower than the M4); four scenes on four A76 1.04 M/s together; A55 0.07; no throttling in 600 s; `-C target-cpu=cortex-a76` and fat LTO gave nothing on rays. `docs/live-benchmarks.md` not updated.
- **test** — Where a ray's time goes, one A76 (`bench-results/20261028-voxsplit`, scratch program over `bench_scan`'s scans): traversal 10.3 ns a cell event, traversal plus a flat hit/miss array 12.1 ns, the writer 50.9 ns. About 38 ns an event is the store path, not memory. A scan makes 20.8 M events on 1.11 M distinct voxels (18.7 each); within 5 m of the sensor 37% of events fall on 2.2% of voxels.
- **decision** — The user: "Yes, prototype it" (count each scan's events per voxel, write each voxel once, split rays across threads). Built `src/live/scan.rs`: `CountedRayModel` (implemented for `VoteModel` in `votes.rs`), `RaySceneWriter::insert_scan_from_source` and `insert_scan_from_source_threads`, `SCAN_BATCH_RAYS`. `ray.rs`: writer fields `pub(super)`, a `scan` field for the accumulators, `segment_length` and `attach_stats` `pub(super)`. No change to the per-ray path. README, plan D15 and legend (scan accumulator, CountedRayModel) updated.
- **test** — 3 new tests: maps and statistics equal to per-ray insertion on 1, 3 and 8 threads, for 4 configurations (default, range filter, 40-cell cap with promotion at 1, `max_chunks` fallback) × 3 vote models (none, exponential 0.7, cap 40), with a zero-length ray, a NaN hit and a far ray that uses the spill map; `apply_counts` equal to single updates for 2000 random cases, including starts past 2^30. fmt, clippy `-D warnings`, `cargo +1.95.0 check --all-targets`, 59 unit + 1 integration tests pass.
- **test** — ROCK 5T A76, 0.2 m, 40 m, 10 scans, map identical to the per-ray writer in every run: band per-ray 50.9 ns an event (0.217 M rays/s), scan 1 thread 24.8 (0.445, 2.0×), 2 threads 14.2, 3 threads 11.1, 4 threads 8.8 (1.26 M rays/s, 5.8×); hemisphere 51.1 / 25.4 / 8.8 ns (0.245 / 0.493 / 1.43 M rays/s). Mac M4: 12.7 / 6.6 / 2.3 ns.
- **deviation** — My estimate was 3.3× on one thread. On the A76, counting into 16³ blocks found through the chunk table costs 20.1 ns an event against 12.1 for a flat array (Mac 5.1 vs 3.4). Tried and kept: no touched bitset, one contiguous block array, per-cell locals, the last chunk cached (465 vs 499 ms a scan). Tried and dropped: padding blocks by a cache line (no change). A flat array per scan would be faster but grows with the scan's box (about 0.9 GB at 0.2 m for 60 m range); blocks use what is touched (about 26 MB a scan). Merging takes about 38 ms a scan on one thread.
- **note** — Nothing committed. Backups of the touched files in the UAV session's scratchpad (`backup-voxelize-scan`).

### 18:58 · Commit of the scan accumulator prototype
`session 776d99f4` · `live` @ `5be47ec`

Continuation of the 18:42 entry above.

- **decision** — The user: "Commit it". The prototype goes in as one commit on `live`: `src/live/scan.rs`, the `votes.rs`, `ray.rs` and `mod.rs` changes, README, plan D15, legend and this ledger. `bench-results/` stays out (untracked). Not pushed.
- **test** — Before committing: fmt, clippy `-D warnings`, `cargo +1.95.0 check --all-targets`, 59 unit + 1 integration tests pass. The working tree held only this session's changes; `live` matched `origin/live` at 5be47ec.

### 21:45 · Scan timing, chunk-parallel merge and threaded publishing; the forest numbers
`session 776d99f4` (run from the UAV repository; see its `docs/journal/LEDGER.md`, 28 Oct) · `live` @ `a558c85`

- **change** — `ScanTiming` and `scan_timing()`; the merge made chunk-parallel (`merge_scans`: store slots found in first-touch order on the calling thread, each chunk merged by one thread in slice order, straight into the chunk with `with_local`); `CountedRayModel` requires `Sync` and `apply_counts` takes `&self`; `publish_threads` (`publish_dirty_parallel`: chunks copied on N threads, committed in the same order under one lock); store `slot_of`, `chunks_mut`, `add_observed`. README and plan D15 updated.
- **test** — 59 unit + 1 integration tests: scan maps and statistics still identical to per-ray on 1/3/8 threads, now with `publish_threads`; clippy `-D warnings`; `cargo +1.95.0 check --all-targets`.
- **test** — Through the UAV `flight` crate, synthetic JT128 in a forest (60 m, 107 visits a ray, 5 a voxel), 0.2 m. Apple M4: per-ray 113 ms a sweep; one thread 74 (merge 19.4 before the parallel merge, 10.9 after); four threads 28.5, publish 3.0. ROCK 5T, four A76: per-ray 431 ms a sweep; four threads 113 (count 96, merge 17), publish 17 a period. Counting scales 2.8 times over four A76 cores.
- **claim** — The largest remaining costs are the walk's division per step (about 10 ns a visit on an A76) and counting into chunk blocks (about 8 ns a visit over a flat array on an A76), then publishing's copy of every changed chunk (about 100 MB a period at 0.2 m). A faster walk changes the tie rules; that is the maintainer's decision.
- **note** — Nothing committed since a558c85.
- **decision** — The user: "Yes, you may commit these changes." The changes since a558c85 go in as one commit on `live`: `ScanTiming`, the chunk-parallel merge, `publish_threads`, the store helpers, README, plan D15 and this ledger. `bench-results/` stays untracked. Not pushed. Checks re-run first: fmt, clippy `-D warnings`, `cargo +1.95.0 check --all-targets`, 59 unit + 1 integration tests pass.

## 2026-12-26

### 16:04 · Pipefitter integration: reading, baseline and design
`session f7b6c0fc` · `live` @ `664fbbb` · [transcript](transcripts/2026-12-26--f7b6c0fc.jsonl)

- **note** — Task handed over from the UAV review session, quoting the user: "we have the global run for Voxelize and we have the live run, which I believe behave differently. Really, we should do integration for both of them." Branch `pipefitter` made from `live`.
- **test** — Baseline at `664fbbb` on the desktop: `cargo test --all-features` passes, 69 unit + 1 integration.
- **test** — File run at `664fbbb`, release build, one 382 MB LAZ forest plot (plot 19 of the Gollob et al. 2020 PLS set), 0.05 m, `--counts-as-intensity`: 11.0 s wall, 14.8 s user + 0.9 s system, 78 MiB peak, in each of two runs. The two outputs differ: 20,218,899 and 20,212,753 bytes, first difference at byte 428. Desktop only, and its memory is under suspicion, so this is to be repeated on a second machine.
- **claim** — The difference is not a fault. `VoxelGrid::drain` walks `self.roots.drain()`, a `HashMap` seeded at random per map. The plan's §2 rule 7 already says outputs are compared as sets. So the handover's "byte-identical output file before and after" cannot be the test as stated.
- **decision** — Equality for the file run is proven two ways instead: the two engines' grids compared exactly in one process, roots read in sorted order; and files compared as header plus point set. Sorting the roots at drain, which would make files repeatable, is left to the maintainer.
- **claim** — The handover said `point.rs` starts two long-lived threads near lines 482 and 495. They are inside the test `publication_does_not_wait_for_a_snapshot_holder`. The library's only live-run threads are three scoped bursts: count and merge in `scan.rs`, publish in `published.rs`.
- **decision** — Design in `docs/pipefitter-integration.md`. File run: reader thread, a `decode` stage, ordered results, grid insert on the calling thread. Live run: the bursts stay scoped, except count, which is tried on a standing pool; a new optional `ScanPipeline` at the scan-after-scan level. Pipefitter sits behind an optional cargo feature and both engines stay selectable.
- **claim** — Pipefitter gaps to confirm while integrating: no scoped run (checked: every item and closure is `'static`), no stage as the source under ordered results, no final state back from an ordered chain.
- **note** — `perf record` could open no events on the desktop, so where the file run's time goes is not measured yet.

### 16:40 · File run on Pipefitter: built, compared, first timings cut by a restart
`session f7b6c0fc` · `pipefitter` @ `5cbd6a6` · [transcript](transcripts/2026-12-26--f7b6c0fc.jsonl)

Continuation of the 16:04 entry above.

- **change** — `5cbd6a6`: `FileEngine`, `voxelize_with_engine`, `--engine`; `src/file_pipefitter.rs` (reader thread, `decode` as a described ordered pipeline with an in-flight limit of 16 MiB, blocks of 8,192 points, grid filled on the calling thread); `pipeline.rs` split into `fill_grid` and `write_grid`; `VoxelizeError::Pipeline` under the feature. Pipefitter 0.1.0 from crates.io as an optional dependency.
- **test** — Default build 71 unit + 2 + 1 tests, with `--features pipefitter` 75 + 2 + 1; clippy `-D warnings` and `cargo +1.95.0 check --all-targets` pass both ways. `cargo fmt --check` already failed at `664fbbb` on `src/live/scan.rs` (7 places) and is left as found.
- **test** — `both_engines_build_the_same_grid` passes. With `coordinates.reverse()` added to `decode` it fails at voxel 0, so it does see order inside a block.
- **deviation** — My first end-to-end test asserted more than 1,000 voxels for the filtered case and failed at 338. The tool was right: the test's generator gives values in [0, 0.5), and an independent count from the input also gives 338. The assertion is now that independent count.
- **test** — Forest plot, 0.05 m, counts kept, desktop before the restart: `compare_las` reports the same 10,281,181 records and header figures, in a different order, for old binary against new threads engine, old against Pipefitter engine, and old against old.
- **test** — One run of the Pipefitter engine with `VOXELIZE_REPORT`: 36,971,082 points in 4,514 blocks, grid built in 7.68 s; reader 7.65 s reading and 0.01 s held back; `decode` 1.47 s computing, 6.20 s waiting for input, 1 worker; grid thread 4.58 s inserting, 3.10 s waiting.
- **claim** — LAZ decompression on the reader thread is the file run's limit, as the design expected. Moving decode off that thread is all this step can gain.
- **test** — `scripts/bench_file.py`, cut by the restart at 16:27 after three full rounds: wall seconds baseline 12.3, 12.5, 11.3, 12.9; threads 11.0, 11.4, 10.9, 11.8; pipefitter 9.2, 14.8, 9.3. Peak memory 76 to 78, 78 to 79, 83 to 84 MiB. Not quotable: the machine was being prepared for the restart, and one Pipefitter run took 14.8 s for a reason not yet known.
- **note** — After the restart the machine runs an hour-long memory test under load, so no timings until it ends. The second machine is switched off. The comparisons waiting for it are listed in `docs/pipefitter-integration.md`.

### 16:44 · Live run: the count burst on a standing Pipefitter pool
`session f7b6c0fc` · `pipefitter` @ `db5ea5f` · [transcript](transcripts/2026-12-26--f7b6c0fc.jsonl)

Continuation of the 16:40 entry above.

- **change** — `ScanEngine { Scoped, Pool }` with `set_scan_engine`; `src/live/scan_pool.rs`, one Pipefitter stage in fixed mode with as many workers as the scan has slices, kept by the writer between scans; each slice's accumulator is moved to a worker and back; `insert_scan_shared` takes the hits in an `Arc`. Merge and publish unchanged. `persist::HEADER_LEN` made `pub(crate)` for a test.
- **deviation** — The design put "measure what making the threads costs" (step 4) before the pool (step 5). The pool was built first, because no timing may be taken on the desktop until its memory test ends. The measurement still decides whether the pool is kept.
- **test** — Default build 72 unit + 2 + 1 tests, with `--features pipefitter` 78 + 2 + 1; clippy `-D warnings` and `cargo +1.95.0 check --all-targets` pass both ways; `cargo fmt --check` reports the same 7 places in `scan.rs` as at `664fbbb` and none in new code. Desktop, during the memory test, so preliminary.
- **test** — The pool gives the per-ray map and statistics for 4 configurations, 3 vote models, 1, 3 and 8 threads, with lent and with shared hits; the saved vote map is the same bytes after the header's time of saving; a writer switched between engines and thread counts mid-run ends with the same map; a two-batch scan of 1,052,577 rays is equal on both engines.
- **test** — Teeth: with one ray dropped from each slice sent to the pool, 4 tests fail; with the batch offset held at 0, the two-batch test fails. Both changes reverted.
- **deviation** — My saved-map test first asserted a file over 100,000 bytes and failed at 74,444. The file was right; the check is now that the saved voxel count equals the map's and the byte count equals what `save` reported.

### 18:22 · Live run: the scan-after-scan pipeline, a timing tool, and where the checks stand
`session f7b6c0fc` · `pipefitter` @ `f656860` · [transcript](transcripts/2026-12-26--f7b6c0fc.jsonl)

Continuation of the 16:44 entry above.

- **note** — From the UAV review session at 18:04 and 18:15: the desktop's memory test passed after the restart (0 wrong words in 6,237 passes at the lower speed), so work there is allowed again, through a queue that runs one heavy job at a time and pauses it when the processor is hot. Results that decide something are to be made twice. Anything built or compared before the restart is to be made again. The laptop is out of use from 18:15 because it ran hot.
- **test** — Laptop, before it went out of use (18:05 to 18:07), fresh clone of `d390b4d`, each twice: 72 + 2 + 1 tests without the feature, 78 + 2 + 1 with it, all passing. This is the only second-machine result so far.
- **change** — `f656860`: `examples/bench_scan_engines` and `scripts/bench_live.py`, which time the scan engines in turn and check that every run ends with the same map.
- **change** — `ScanPipeline` (`src/live/scan_pipeline.rs`): a `count` stage of workers and an ordered `merge` stage in Pipefitter's epoch mode, one epoch per batch of a scan. `scan_inner` split so that the pipeline merges with the same code (`merge_counted`). `try_submit` never waits and hands a scan back when the pipeline holds its limit; `submit` waits. The timing example gained the pipeline as an engine, a paced mode, and two figures all engines share.
- **decision** — The writer is not the state of the `merge` stage. Pipefitter drops a stage's state when a pipeline fails, and a map must survive that, so the writer sits behind an uncontended lock beside the pipeline and `finish` returns it on every path.
- **claim** — Pipefitter's `EpochSender` (0.1.0) has no way to refuse or to say it would wait: `send` waits when the window of open epochs is full. `ScanPipeline` therefore counts the scans in flight itself. Recorded as a finding for Pipefitter's maintainer, with the dropped state.
- **test** — Without the feature 72 + 2 + 1 tests, with it 80 + 2 + 1; clippy `-D warnings` and `cargo +1.95.0 check --all-targets` pass both ways; `cargo fmt --check` still reports only the 7 old places in `scan.rs`. Desktop, after the restart, once. The pipeline gives the per-ray map, statistics and saved bytes on 1, 3 and 8 threads for the 4 configurations and 3 vote models; a two-batch scan, scans of rays without a return, scans without rays and a publication every sixth scan match the writer's own calls.
- **test** — Teeth: with one ray dropped from each slice the pipeline sends, 4 tests fail; with a long scan marked finished after its first batch, the two-batch test fails. Both reverted.
- **deviation** — Clippy refused the first version three times over (two enums with one large variant, one long type); the large variant is the usual one, so it is allowed with a comment and not boxed.
- **note** — No timing yet. The desktop has been loaded by other sessions since the restart (load 20 to 46 on 32 hardware threads, processor at 85 C at 18:19), and the job that rebuilds from clean and makes every check twice has been waiting in the queue since 18:08.
- **test** — Added after `6b8cf7a`: `a_pipeline_that_fails_still_hands_the_writer_back`. A vote model made to panic stops the `merge` stage in the second scan; the third scan is handed back, `finish` names the stage and returns the writer, and readers still see the map published after the first scan. With the feature the suite is now 81 + 2 + 1.

### 19:53 · The clean rebuild's checks, one failed test, and a start that may fail
`session f7b6c0fc` · `pipefitter` @ `e59eb77` · [transcript](transcripts/2026-12-26--f7b6c0fc.jsonl)

Continuation of the 18:22 entry above.

- **test** — Clean rebuild of `951ac1f` and of the baseline `664fbbb` on the desktop, 18:45 to 19:07, every check made twice. Without the feature 72 + 2 + 1 tests passed in both rounds. With it 81 + 2 + 1 passed in the first round; in the second, 80 of 81 unit tests passed and one failed (next line). The forest plot (36,971,082 points, 0.05 m) gave 10,281,181 identical voxels from both file engines, with and without counts, in both rounds.
- **test** — Files, both rounds, at 0.05 m with counts and at 0.25 m: the unchanged tool run twice gives different bytes and the same set of point records; the unchanged tool, the hand-made engine and the Pipefitter engine give the same header figures and the same set of records; each tool's file of round one holds the same set as its file of round two.
- **test** — Failed once: `file_pipefitter::tests::both_engines_build_the_same_grid`, second round, at the line that unwraps the Pipefitter engine's result. The engine returned an error; no grids were compared. The message is lost.
- **deviation** — The message is lost because my script kept only a filtered summary of each test run. The script now writes every test run's whole output to a file.
- **claim** — The failed test was most likely a Pipefitter start that was frozen. The queue's heat guard froze the job for about 10 s inside that test run, and `Pipefitter::start` fails when its first workers have not reported within 10 s by the clock. Not proven: the message is lost, and a freeze must fall inside one of 84 short starts.
- **test** — One core. The test alone passes, and passes twice with a 12 s stop signal put into it. A probe: many short pipelines, 12 freezes, no error; a slow reader with an in-flight limit, 4 freezes, no error; a pipeline of 1,500 workers held at the lowest priority, 5 freezes, 2 errors, both "initial workers were not ready before startup completed", both when the freeze fell inside the start. The probe was scratch code and is not in the repository.
- **claim** — Pipefitter 0.1.0 has two limits measured by the wall clock that end in an error: the start's 10 s (fixed in the code) and the budget deadlock watch (10 s by default, settable). Read in its source; no third was found. Recorded as finding 7 in `docs/pipefitter-integration.md`.
- **change** — A start that fails is no longer a panic. `ScanPool::start` returns the reason, the scan is counted on scoped threads and `scan_pool_failures()` counts it. `ScanPipeline::start` returns the writer in a boxed `StartFailed`. Two tests, with a test-only switch that refuses the next start on the test's thread.
- **test** — One core, each twice: 72 + 2 + 1 tests without the feature, 83 + 2 + 1 with it, all passing. Clippy `-D warnings` and `cargo +1.95.0 check --all-targets` pass both ways; `cargo fmt --check` still reports only the 7 old places in `scan.rs`.
- **note** — From the lead session at about 19:30: the desktop was overloaded and my checks job had held the heavy-work queue since 18:45. I stopped it at 19:33 and released the queue. Every timing it took is marked as taken under load and none is reported. From now: nothing heavier than one core outside the queue, and timings one round a call, only when the machine is quiet.
- **decision** — No hand-made path is proposed for removal, and no Pipefitter engine becomes a default: speed and memory are unmeasured and finding 7 is open.

### 21:07 · Checks repeated with the head's programs, the failed test chased, and a hand-over
`session 5e96c460` · `pipefitter` @ `0caa6eb` · [transcript](transcripts/2026-12-26--5e96c460.jsonl)

Continues the 19:53 entry above, in a new session that rebuilt its picture from the files.

- **test**: Release programs of `0caa6eb`, clean clone, one core, each check twice. On the forest plot at 0.05 m and 0.25 m both file engines give the same set of records as the unchanged tool, as each other and as their own file of the other round. The four ways of the live run end with one map in 16 runs (5,431,498 voxels on whole scans, 1,697,728 on scans of 8 rays).
- **test**: The whole unit-test program with the feature, one core, 20 runs, each stopped once for 10.1 s at a random moment: 83 of 83 passed every time.
- **test**: Tried to repeat the one failure of `both_engines_build_the_same_grid`. 45 trials, each frozen once for 10.2 s in the test's first 5 s on a crowded core: no failure. One whole run frozen 45 times: passed.
- **claim**: The frozen start stays the only cause found, and it is now less likely than the 19:53 entry says. The wait inside a start is 0.2 % of the test on idle cores and about a quarter of its first 8 s on a crowded core, yet no aimed freeze made it fail.
- **verdict → I was wrong**: The 19:53 entry counts four freezes of a probe with a slow reader as evidence about Pipefitter's budget deadlock watch. That probe had no budget, and the watch is made only for a pipeline with a budget, a pool or a cache. So it tested nothing. For the same reason the watch cannot touch Voxelize.
- **note**: Still no timing on a quiet machine. A watcher now makes the 16 rounds one at a time when the desktop is quiet. It has not completed one yet.
- **change**: `docs/pipefitter-where-i-am.md`, a hand-over note for the next session.

### 02:55 (27 Dec) · A start on the laptop, stopped at once
`pipefitter` @ `decc1f6`

- **note**: The lead session cleared the laptop for the second-machine repeat and for the timings at 02:52. I wrote scripts for it, copied the forest plot to its scratch drive (checksum matched the desktop's copy), stopped the desktop's timing watcher and started the laptop's run through its queue at 02:53.
- **note**: At 02:53 the lead session put the laptop on hold: it had stopped suddenly twice that night, at 97 and 100 C. I stopped the laptop's job at 02:54 and started the desktop's watcher again as it was.
- **test**: In that minute the laptop passed the suite without the feature once (72 + 2 + 1) and was part way through the suite with it. It reached 95 C during the first suite and 100 C just before it was stopped. Not counted as a repeat.
- **note**: The release builds on the laptop took 4 s each, so its build cache under `/mnt/crucial/cargo-build` held earlier work: removing the target folder does not clear it. A later laptop run should clear that cache first if it is to count as a clean build.

### 18:55 (27 Dec) · The timing watcher gave up with no round made
`pipefitter` @ `cbd1442`

- **test**: The desktop watcher waited from 02:53 to 18:54 and made none of the 16 rounds. In 32 looks, half an hour apart, the heat queue always held 3 to 12 other jobs. Load and temperature alone would have allowed a round at several looks (for example 08:04, 10:39, 13:14, 14:47, 16:20).
- **note**: Started again at 18:55 with the same rules; it gives up at about 10:55 on 28 Dec. With the queue as busy as it has been, it is not expected to make a round unless the rule "nobody else in the queue" is changed.
- **note**: Proposed to the lead session: drop that one rule. The queue runs one job at a time across all sessions, so jobs waiting in it use no processor. The round would wait its turn and then check, when it actually starts, that the load is under 8 and fewer than 3 threads are busy, as it already does. Not changed without their word.

## 2027-01-01

### 02:40 · Two additions from the flight planner's copy of this crate, on `live` and merged here
`live` @ `2741db3`, merged into `pipefitter`

A flight planner in another repository had flown since November 2026 with a copy of this crate (branch `live` at `664fbbb`) that held three additions. The owner said on 1 Jan 2027 that they go into the library itself, with care because the crate is public.

- **change** — `SceneReader::frozen`: a reader that stays at the publication it was made at. It shares the published chunks and copies no voxels. Taken as written, with a test added.
- **change** — The cargo feature `rayon`, off by default: a scan is counted and merged on rayon's global pool in place of threads made for each call. In the copy this replaced the scoped threads outright and made rayon a dependency of every build. Here a build without the feature is unchanged.
- **decision** — The third addition, a parallel-map helper on a Pipefitter pipeline, is not taken. It is no voxel function, it reads the planner's own environment variables, and it ends the process if its pipeline fails. It moved into the planner.
- **test** — On `live`: 70 + 1 tests pass without the feature and with it. After the merge into `pipefitter`: 73 + 2 + 1 without features and with `rayon`, 84 + 2 + 1 with `pipefitter` and with both. Each run once, on the desktop.
- **note** — `rayon` and `ScanEngine::Pool` both stand in for the scoped threads. With both built and the pool chosen, the pool counts and rayon merges. No timing compares them.
- **note** — Nothing was published to crates.io, where 0.2.0 (the file tool, before the live scene) is still the newest.
