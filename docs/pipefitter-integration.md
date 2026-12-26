# Pipefitter in Voxelize: design

Started 26 Dec 2026 on branch `pipefitter` (made from `live` at `664fbbb`). This page is the plan and the running record: each section says what is proposed, what is built, and what is measured. Where a figure is missing it says so.

[Pipefitter](https://crates.io/crates/pipefitter) runs a graph of stages on threads. It sizes each stage from its measured cost, keeps memory within budgets, and can give results in a fixed order. Voxelize does not use it yet. It makes its threads by hand, differently in each of its two runs.

- **The file run** reads a whole LAS or LAZ file and writes the voxelised file (`voxelaz::voxelize`, the `voxelize` tool). It is a stream with a start and an end.
- **The live run** is a scene that grows as scans arrive (`voxelaz::live`). It is the same short piece of parallel work repeated for every scan, on a map that one writer owns.

The two are different jobs, so they get different designs.

## Rules for the work

- **The output must not change.** Each step is checked against the hand-made path before it is kept.
- **Both paths stay selectable** until the new one is shown to be at least as good. The switch is called the *engine*: `threads` (hand-made, today's code) or `pipefitter`.
- **Pipefitter is an optional cargo feature**, `pipefitter`, off by default. A build without it is today's crate with today's dependencies. Pipefitter brings in `serde`, `serde_json`, `parking_lot`, `crossbeam-channel` and a procedural-macro crate; a flight computer that only wants the live scene should not have to compile them until the gain is shown.
- **Measure before and after**, and report a slower result as plainly as a faster one.

## The file run

### Today

`src/pipeline.rs` starts two threads with `std::thread::spawn`:

- the **producer** opens the file, reads 64 points at a time and turns them into `las::Point` values;
- the **consumer** puts each point that passes the classification filter into the `VoxelGrid`, then walks the grid and writes the output file.

A bounded channel (`sync_channel`, 64 buffers) carries points one way, and an unbounded channel hands the empty buffers back for reuse.

Measured on the desktop at `664fbbb` (one 382 MB LAZ file of a forest plot, 0.05 m voxels, counts kept): 11.0 s by the clock, 15.7 s of processor time, 78 MiB peak memory, the same in two runs. The run is held to the pace of one thread; which thread is not measured yet.

### Something the brief assumed that is not so

**The output file is not the same from one run to the next, today, with no change at all.** Two runs of the unchanged tool on that file gave outputs of 20,218,899 and 20,212,753 bytes. The cause is in the code: the grid keeps its top-level blocks in a hash map, Rust seeds each hash map at random, and the file is written in the map's order. The points are the same; their order is not. The live-scene plan already records this (§2, rule 7: "outputs are compared as sets").

So "byte-identical before and after" cannot be the test. What is tested instead:

1. **In one program, exactly:** the grid built by the new engine equals the grid built by the old one, including the order of the points inside every block. Both are read out with the top-level blocks in sorted order and compared value for value.
2. **On files:** the old and the new tool give the same header and the same set of point records.

The writing of the file is the same code in both engines and is fed the same grid, so nothing else can differ. Making the tool write its blocks in sorted order would give byte-identical files from then on. It is a one-line change, but it changes what the published tool does, so it is left for the maintainer to decide.

### Proposed graph

```mermaid
flowchart LR
  reader([reader thread]) -- raw blocks --> decode
  decode -- coordinates, in file order --> insert([calling thread: grid insert, then write])
```

| Today | With Pipefitter | Why |
|---|---|---|
| Producer thread reads and decodes | A reader thread of ours reads raw blocks; a `decode` stage turns them into coordinates and applies the classification filter | Decoding moves off the one reading thread, and Pipefitter gives it as many workers as it needs |
| Bounded channel of 64 buffers | A limit on the bytes in flight | A count of 64 small buffers is the kind of bound Pipefitter's tuning page warns about: on a busy machine both sides sleep waiting for each other |
| Unbounded channel handing buffers back | Pipefitter's reusable outputs, if measurement shows allocation matters | Same purpose, no second channel to keep in step |
| Order kept because there is one producer and one consumer | Ordered results (one group per block) | With several decode workers the blocks finish out of order; the grid must still get them in file order |
| A cancel flag checked in both loops | The same flag, plus `abort()` on the pipeline | Unchanged behaviour: the partial output is removed |

**What stays as it is, and why.**

- **One thread puts points into the grid, in file order.** The order of the points inside a block of the output is the order they arrived in, so a different order would change the file. The grid also has one owner and takes no lock.
- **Reading stays on a thread of ours.** With ordered results the source of a Pipefitter graph is a thread outside it (see "What Pipefitter lacks").
- **Walking the grid and writing the file stay serial.** The LAS writer takes one point at a time.
- **The public constants `CHUNK_SIZE` and `BOUNDED_QUEUE_CAPACITY`** stay exported; the new engine does not use them.

**What to expect.** If reading and decompressing is the slow part, this step changes nothing by the clock: one thread still does it. Pipefitter's own telemetry will say so (the `decode` stage will read "waiting for input"). The step that would then help is to decompress LAZ blocks as a stage of their own. LAZ files are made of blocks that decompress independently, but the `las` reader we use does it on one thread, so that step means reading the blocks ourselves. It is proposed as a second step and decided by the telemetry of the first.

## The live run

### Today

The library starts no long-lived threads for the live scene. The two `std::thread::spawn` calls in `src/live/point.rs` are inside a test. What the library does have is three short bursts of scoped threads (`std::thread::scope`), all inside one scan:

| Burst | Where | What each thread is lent |
|---|---|---|
| **Count** a scan's rays, one slice per thread | `scan.rs`, `scan_inner` | Its own accumulator (`&mut`), a slice of the caller's hits |
| **Merge** the counts into the map, one group of chunks per thread | `scan.rs`, `merge_scans` | Chunks of the map (`&mut`), blocks of the accumulators (`&mut`) |
| **Publish**: copy the changed chunks | `published.rs`, `publish_dirty_parallel` | The map (`&`), a slice of keys |

One level up, a caller feeds scans to the writer one after another. `examples/bench_scan` does that with a producer thread, a bounded channel of 2, a second channel handing buffers back, and the writer on the main thread.

### Two levels, two answers

**Inside one scan (the three bursts): Pipefitter does not fit as it stands.** Everything given to a Pipefitter stage must be owned and `'static`. The bursts work on things lent from the writer for the length of the call. Scoped threads exist for exactly that, and Pipefitter has no scoped form. The README of Pipefitter says the same of "one function over a slice in memory".

What a standing set of workers could save is the making of threads: three bursts of *n* threads per scan. That cost will be measured first, because it is the most this level can gain.

- **Count** can be done without borrowing: the accumulators are owned values, so they can travel to a worker and back, and the hits can be shared if the caller hands the scan over whole. It will be built on a standing Pipefitter pool behind the engine switch and measured against the scoped threads.
- **Merge and publish** stay on scoped threads. To move them, the chunks of the map would have to be taken out of the store, sent through the pipeline and put back for every scan. That is a rewrite of the store for a gain that cannot exceed the cost of making the threads.

**Scan after scan (the stream): Pipefitter fits.** This level has what Pipefitter is for: a source that must not be held up, stages of different cost, and results that must come out in order.

```mermaid
flowchart LR
  feed([sensor thread: try_send]) -- scan --> count
  count -- counted slices --> merge["merge and publish (ordered, owns the map)"]
  merge -- one report per scan --> out([reports])
```

- One group per scan, one item per slice of its rays. `count` works on the slices in parallel.
- `merge` is an ordered stage that owns the writer. It takes the slices in slice order, adds them to the map, publishes when due and emits one report per scan. The map therefore does not depend on how many workers counted.
- The input is bounded, so a sensor thread is never held up: `try_submit` hands back a scan that does not fit, and counts it. Pipefitter's sender for ordered work can only wait, so the pipeline keeps its own count of the scans it holds (see "What Pipefitter lacks").
- While `merge` finishes scan *k*, `count` can already work on scan *k+1*. Today nothing overlaps.

This is a new, optional way to drive the writer (`ScanPipeline`), beside the existing calls, so the hand-made path stays as it is. It replaces what `bench_scan` does by hand: its producer thread, its bounded channel and its buffer hand-back.

**What to expect.** On a machine with spare cores the overlap should lower the time per scan when scans arrive faster than one can be finished. On the ROCK 5T the four fast cores are already all used by counting, so the gain there may be nothing. No board is available in this work, so that stays unmeasured.

### How "the same scene" is proven

- The existing test compares maps and statistics against per-ray insertion on 1, 3 and 8 threads, for 4 configurations and 3 vote models. Every new engine is added to that test.
- `live::persist::save` writes a vote map to a file. The same scans through each engine must give the same file, byte for byte.

## What Pipefitter lacks

Findings for its maintainer. Each is marked *checked* once the integration has run into it, and *expected* until then.

1. **No scoped run** (*checked in the source*: every item and closure is `'static`). Work lent from the caller for one call, such as the three bursts above, cannot be given to Pipefitter's workers. A scoped fork-join on a standing pool would cover them.
2. **With ordered results, the source cannot be a stage** (*expected*). A stage that reads a file would take one input and emit every block, and all of them would be one ordered group, held whole. So the reader has to be a thread of ours.
3. **An ordered chain cannot hand back a final state** (*expected*; the guide lists "a final state from `join`" as not built for descriptions and "untested" for ordered graphs). The file run's grid therefore lives on the calling thread, not in a stage.
4. **The dependency set is heavy for a small user** (*checked*): `serde`, `serde_json` and a procedural-macro crate come with every use.
5. **The sender for ordered work cannot refuse, only wait** (*checked in the source of 0.1.0*: `EpochSender` has `send`, `send_with_seq` and `close_epoch`, and `send` waits when the window of open epochs is full). A sensor thread that must never wait therefore needs its own count of what is in flight. `ScanPipeline` keeps one. A `try_send`, or a way to ask whether `send` would wait, would remove it.
6. **A stage's state does not survive a failure** (*read in the documentation of `Node::cleanup`*: after an abort or a failure the states are dropped without `cleanup`). A map that took a flight to build must not be lost because a worker failed. So the writer is not the state of the `merge` stage: it sits beside the pipeline behind a lock that nothing contends for, and `finish` hands it back on every path. A test makes the stage panic and gets the writer back that way. The documentation of `ordered_node` says `join` can return its state after a clean end; that was not tried, because it does not cover a failure.

## Order of the work

Each step is a small commit that builds and passes the tests (69 unit tests and 1 integration test at the start; the count must not fall).

1. This page.
2. File run: the engine switch and the Pipefitter engine, with the two equality tests. Waits on nothing.
3. File run: a script that times both engines in turn and records peak memory. Its result decides whether the LAZ-block stage is worth proposing in detail.
4. Live run: measure what making the threads costs per scan. That figure decides how far the count burst is taken.
5. Live run: the count burst on a standing pool, behind the switch, in the existing equality test.
6. Live run: `ScanPipeline`, with the saved-map comparison, and the scan path added to `bench_scan` so time per scan and its spread can be compared.
7. The deciding comparisons repeated on a second machine, and this page filled in with the figures.

## Results

Every figure here says where it was measured and whether it has been repeated. The desktop's memory was found unsound under load on 25 and 26 Dec, was set to a lower speed at a restart on 26 Dec at 16:27, and is being tested again. Until that test reports no wrong words, results from the desktop that depend on exact values are *preliminary*. The second machine was not reachable on 26 Dec.

### File run

**Built** (`5cbd6a6`): the engine switch (`voxelize_with_engine`, `--engine`), and the Pipefitter engine in `src/file_pipefitter.rs`.

**Same grid** (desktop, preliminary): the test `both_engines_build_the_same_grid` compares the two engines' grids value for value, blocks read in sorted order, on 7 synthetic files (LAS and LAZ, point formats 0, 1, 3 and 6, from 0 to 120,000 points) at 3 voxel sizes, with and without counts, with and without a class filter. All equal. The test is shown to see order: with the points of each block fed in reverse (same points, other order) it fails at the first voxel.

**Same file contents** (desktop, preliminary): on the forest plot (36,971,082 points in, 10,281,181 voxels out at 0.05 m), `compare_las` finds the same header figures and the same set of point records between the tool before the change, the hand-made engine after it, and the Pipefitter engine. Two runs of the unchanged tool also hold the same set in a different order.

**Where the time goes** (desktop, one run before the restart, to be repeated): the Pipefitter engine built the grid in 7.68 s. Its own report:

| Thread | Working | Waiting |
|---|---|---|
| Reader (reading and decompressing) | 7.65 s | 0.01 s held back by the pipeline |
| `decode` stage, 1 worker | 1.47 s | 6.20 s waiting for input |
| Grid thread (inserting) | 4.58 s | 3.10 s waiting for blocks |

Reading and decompressing the LAZ file on one thread is the limit: that thread never waits, and both others wait for it. In the hand-made engine the same thread also decodes, so the new engine is faster by about the decode time and no more.

**Time and memory:** a first comparison was cut short by the restart after three rounds and is not quoted. It will be run again when the machine is quiet (`scripts/bench_file.py`).

### Live run

**Built:** the engine switch for the count burst (`ScanEngine`, `RaySceneWriter::set_scan_engine`) and the standing pool in `src/live/scan_pool.rs`. `Scoped` is today's code and stays the default. `Pool` keeps one Pipefitter stage of *n* workers alive between scans; each slice's accumulator travels to a worker and comes back. `insert_scan_shared` takes the hits in an `Arc`, so the pool does not have to copy them. Merge and publish are untouched.

**Same scene** (desktop, preliminary):

- `scan_insertion_matches_per_ray_insertion` now runs every engine. Maps and statistics equal per-ray insertion for 4 configurations, 3 vote models and 1, 3 and 8 threads, on the scoped threads, on the pool with lent hits and on the pool with shared hits.
- `every_scan_engine_saves_the_same_map`: the file `live::persist::save` writes is the same bytes from every engine and from per-ray insertion. The time of saving in the header is the one field left out.
- `a_writer_can_change_its_scan_engine_between_scans`: one writer goes through pool of 3, pool of 8, scoped, pool with one thread and pool of 2, and ends with the per-ray map.
- `the_pool_counts_a_scan_of_more_than_one_batch`: a scan of 1,052,577 rays (two batches) gives the same map and statistics on both engines.
- The tests are shown to see a difference. With one ray dropped from each slice sent to the pool, the four tests above fail. With the second batch counted from the wrong place, the last one fails.

**Built, scan after scan:** `ScanPipeline` in `src/live/scan_pipeline.rs`, with the feature. It takes a writer and gives it back at `finish`. A scan is handed over with `try_submit` (never waits; hands the scan back when the pipeline holds its limit) or `submit` (waits for room). A `count` stage of *n* workers counts the scan's slices. An ordered `merge` stage merges them in scan order with the writer's own merge code, publishes after every *k* scans and emits one report per scan: what the writer's own call would have returned, the publication, and the times. Scans of rays without a return and scans without rays are taken too. A writer with a chunk limit inserts ray by ray, so for it each scan goes to the `merge` stage whole.

**Same scene, scan after scan** (desktop, preliminary):

- The pipeline is one more engine in `scan_insertion_matches_per_ray_insertion` and in `every_scan_engine_saves_the_same_map`: the same map, statistics and saved bytes as per-ray insertion, for 1, 3 and 8 threads.
- `the_pool_counts_a_scan_of_more_than_one_batch` also sends the 1,052,577-ray scan through the pipeline: two batches, one report, the same map.
- `the_pipeline_matches_the_writers_own_calls_for_every_kind_of_scan`: 15 scans (returns, rays without a return, no rays), a free-space range limit, a publication after every sixth scan, handed over with `try_submit` and offered again when handed back. Same map, same per-scan results, same publication count as the writer's own calls; reports in scan order; the writer works on after `finish`.
- `a_full_pipeline_hands_the_scan_back`: a pipeline allowed to hold no scan hands back the very scan it was given.
- `a_pipeline_that_fails_still_hands_the_writer_back`: a vote model made to panic stops the `merge` stage in the second scan. The next scan is handed back, `finish` names the stage that failed and returns the writer, and readers still see the map as published after the first scan.
- Shown to see a difference: with one ray dropped from each slice, four tests fail; with a long scan reported after its first batch, the two-batch test fails.

**Time per scan:** not measured yet. `examples/bench_scan_engines` and `scripts/bench_live.py` time every engine in turn (count, insert, the time from a scan being ready until it is in the published map, the wall time of a run a scan, peak memory) and check that every run ends with the same map. The order of the work changed here: the pool and the pipeline were built before the cost of making threads was measured, because no timing could be taken on the desktop. First its memory was being tested; since then other work has kept it loaded and hot. Whether the pool and the pipeline are kept is still decided by the figures.

### Repeated on a second machine

The whole test suite at `d390b4d` (the file run's engines and the count pool), on the laptop, twice: 72 + 2 + 1 tests without the feature and 78 + 2 + 1 with it, all passing both times. That covers `both_engines_build_the_same_grid` on the synthetic files and the count pool's four "same scene" tests. The laptop has been out of use since (it ran hot), so nothing later is repeated there.

### Not yet repeated on a second machine

1. That the unchanged tool gives a different file on each run (the same set of points in another order).
2. `both_engines_build_the_same_grid` on the forest plot (`VOXELAZ_TEST_CLOUD`).
3. The file comparison of the three tools on the forest plot.
4. Every timing.
5. The `ScanPipeline` tests (six, counting the two it shares with the other engines).
