# Where I am: Pipefitter in Voxelize

Written on 26 Dec 2026 at 21:10, for a reader who knows nothing of the work so far. Branch `pipefitter`, made from `live` at `664fbbb`. The design, the findings and every result are in `docs/pipefitter-integration.md`. The dated record is in `docs/journal/LEDGER.md`.

## The goal

Voxelize makes its threads by hand. Pipefitter is the owner's own library for stages of work on threads. The task is to run both of Voxelize's paths on Pipefitter, without changing the output, and to measure before and after.

- **File run:** reads a whole LAS or LAZ file and writes the voxelised file.
- **Live run:** a scene that grows as scans arrive.

The hand-made paths stay, and stay the default, until the new ones are shown to be at least as good.

## Finished

All of this is committed and pushed. The last commit that changes code is `02389d8`. The cargo feature `pipefitter` is off by default.

- **File run:** `voxelize --engine pipefitter` (`src/file_pipefitter.rs`).
- **Live run, inside one scan:** `ScanEngine::Pool`, a standing pool for the counting step (`src/live/scan_pool.rs`).
- **Live run, scan after scan:** `ScanPipeline` (`src/live/scan_pipeline.rs`).
- **A start that fails** no longer loses the map or panics.

How it was tested, all on the desktop unless said otherwise:

- **Test suite:** 72 + 2 + 1 tests without the feature and 83 + 2 + 1 with it (69 + 1 at the start). At `02389d8` all passed twice, on one core.
- **File run, a real forest plot of 37 million points:** both engines and the unchanged tool give the same set of points. Checked twice at `951ac1f` and twice again with the programs of `0caa6eb`. The bytes differ from run to run, and did before this work, because the tool writes its blocks in a random order.
- **Live run:** every way gives the same map and the same saved file as adding the rays one by one. Whole runs of the timing tool also end with one map.
- **Second machine:** only the suite at `d390b4d` was repeated on the laptop. Nothing later was.

## Half done

- **Timings: none exist.** Speed and memory are not measured. Figures taken on 26 Dec from 19:07 to 19:33 were made under heavy load. They are not results and must not be quoted.
- **One test failed once.** `both_engines_build_the_same_grid` failed in one of two rounds at `951ac1f`: the Pipefitter engine returned an error, and the message was lost. A freeze of over 10 s during a Pipefitter start is the only cause found. 45 aimed attempts did not repeat the failure, so the cause is not confirmed.

## Running now

One job, the user unit `voxpf-timings` on the desktop. It waits for a quiet machine and makes 16 timing rounds, one at a time, through the heat queue. It was stopped at 02:52 on 27 Dec for a move to the laptop, then started again as it was at 02:53, when the laptop was put on hold. It gave up at 18:54 on 27 Dec with no round made: the heat queue was never empty. Started again at 18:55 with the same rules; it gives up at about 10:55 on 28 Dec. See the ledger entry of 18:55 on 27 Dec for a proposed change to its rules.

- Check it: `systemctl --user status voxpf-timings` and `cat ~/work/voxelize-pipefitter/timings-0caa6eb/STATUS.txt`.
- Stop it: `systemctl --user stop voxpf-timings`.
- Start it again: the command is at the top of `~/work/voxelize-pipefitter/timing-watch.py`. Rounds that already count are not repeated.
- It has not completed a round yet, so look closely at the first one.

The run folder `~/work/voxelize-pipefitter` has its own `README.md`, which says what each part is.

## Next steps, in order

1. Wait for the timing rounds. If the watcher gave up, start it again when the machine is quiet.
2. Run `python3 ~/work/voxelize-pipefitter/timing-summary.py`. It uses only the rounds that count.
3. Put the figures in `docs/pipefitter-integration.md`: the table under "Timings", and the two entries marked "not measured". Report a slower result as plainly as a faster one.
4. From those figures, say which hand-made paths could be removed, under "What can be removed". Remove nothing without the owner's word.
5. If the failed test fails again, keep its whole output and read the message first.
6. Repeat the deciding checks on a second machine when one is allowed. The list is at the end of `docs/pipefitter-integration.md`. On 27 Dec at 02:53 this was started on the laptop and stopped after a minute: the laptop is on hold, because it stopped suddenly twice that night at 97 to 100 C. During the minute it reached 95 to 100 C. Nothing from it counts as a result. The scripts for the laptop are ready in `~/work/voxelize-pipefitter/laptop/` (`lappy-run.py`, `lappy-checks.sh`, a copy of `timing-round.sh`); the forest plot is copied to the laptop's scratch drive. Start them only when the laptop is cleared.
7. Write the final report for the owner.

## Open questions for the owner

- Should the file tool write its blocks in sorted order? Two runs would then give the same bytes. It changes the published tool's output once.
- `docs/pipefitter-integration.md` lists seven findings about Pipefitter itself. The most pressing is number 7, the fixed limit of 10 s on a start.

## Rules that bind the work

- Commits name only the repository's owner. No assistant or tool trailer of any kind.
- This repository is public. Read every diff for personal details before a push. Push only this branch.
- Commit each repository separately.
- Heavy runs on the desktop go through `~/work/heat/cool-run.sh`. Outside it, use one core at most. Work on the graphics card follows `~/work/desktop-card-order.md`.
- Take timings only on a quiet machine: 1-minute load under about 8 and nobody else in the queue.
- Run nothing on the laptop. Run nothing on the Mac on the night of 26 Dec.
- Keep more than 100 GB free on `/home`. It had 124 GB free at 21:07.
- Make every deciding result twice.
- Leave other sessions' files and processes alone.
- Write plain British English in short sentences, with no em dashes.
