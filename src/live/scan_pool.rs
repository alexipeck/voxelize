//! The scan path's counting on a standing set of workers (feature `pipefitter`).
//!
//! `std::thread::scope` makes its threads for every scan. A Pipefitter pipeline in fixed
//! mode keeps them: one `count` stage with as many workers as the scan has slices. A
//! Pipefitter worker can only be given what it owns, so each slice's accumulator travels
//! to the worker and back, and the hits are shared through an `Arc`.

use std::ops::Range;
use std::sync::{Arc, Mutex};

use pipefitter::{
    NodeContext, PipefitterReceiver, PipefitterSender, PipelineGraphBuilder, inline_node,
};

use super::error::LiveError;
use super::scan::{RayLimits, ScanAccumulator};
use super::stats::BatchStats;

/// One slice of a scan to count, with the accumulator to count it into.
struct CountJob<const SIDE: usize> {
    slice: usize,
    scan: ScanAccumulator<SIDE>,
    limits: RayLimits,
    source: [f64; 3],
    hits: Arc<[[f64; 3]]>,
    range: Range<usize>,
}

/// A counted slice: its accumulator back, with what `accumulate` returned.
struct CountDone<const SIDE: usize> {
    slice: usize,
    scan: ScanAccumulator<SIDE>,
    stats: BatchStats,
    error: Option<LiveError>,
}

type Pipeline<const SIDE: usize> = pipefitter::Pipefitter<CountJob<SIDE>, CountDone<SIDE>, String>;

/// The standing workers. Dropping it stops and joins them.
pub(crate) struct ScanPool<const SIDE: usize> {
    // In a mutex only so that the writer that holds the pool stays `Sync`; it is reached
    // through `&mut self` and never contended.
    inner: Mutex<Inner<SIDE>>,
    workers: usize,
}

struct Inner<const SIDE: usize> {
    pipeline: Option<Pipeline<SIDE>>,
    sender: PipefitterSender<CountJob<SIDE>>,
    receiver: PipefitterReceiver<CountDone<SIDE>>,
}

impl<const SIDE: usize> ScanPool<SIDE> {
    /// Starts `workers` counting threads. Like a thread that cannot be spawned in the
    /// scoped path, a pool that cannot start is a panic.
    pub(crate) fn start(workers: usize) -> Self {
        let mut builder = PipelineGraphBuilder::<CountJob<SIDE>, String>::new();
        builder.fixed_mode();
        let input = builder.input();
        let count = inline_node(
            "count",
            || Ok(()),
            |_: &mut (),
             mut job: CountJob<SIDE>,
             ctx: &mut NodeContext<CountDone<SIDE>, String>| {
                let (stats, error) =
                    job.scan
                        .accumulate(&job.limits, job.source, &job.hits[job.range.clone()]);
                ctx.emit(CountDone {
                    slice: job.slice,
                    scan: job.scan,
                    stats,
                    error,
                });
                Ok(())
            },
        )
        .fixed_threads(workers);
        let output = builder.add_node(input, count);
        let pipeline = Pipeline::start(
            pipefitter::PipefitterConfig::default(),
            builder.finish(output),
        )
        .unwrap_or_else(|error| panic!("the scan pool could not start: {error}"));
        Self {
            inner: Mutex::new(Inner {
                sender: pipeline.sender(),
                receiver: pipeline.receiver(),
                pipeline: Some(pipeline),
            }),
            workers,
        }
    }

    pub(crate) fn workers(&self) -> usize {
        self.workers
    }

    /// Counts `hits[batch]` in slices of `per_slice` rays, one accumulator of `scans`
    /// per slice, and returns each slice's result in slice order, as the scoped threads
    /// do. A worker that panicked is a panic here.
    pub(crate) fn count(
        &mut self,
        scans: &mut [ScanAccumulator<SIDE>],
        limits: &RayLimits,
        source: [f64; 3],
        hits: &Arc<[[f64; 3]]>,
        batch: Range<usize>,
        per_slice: usize,
    ) -> Vec<(BatchStats, Option<LiveError>)> {
        let inner = self
            .inner
            .get_mut()
            .unwrap_or_else(|poison| poison.into_inner());
        let mut sent = 0;
        let mut start = batch.start;
        for (slice, scan) in scans.iter_mut().enumerate() {
            if start >= batch.end {
                break;
            }
            let end = (start + per_slice).min(batch.end);
            let job = CountJob {
                slice,
                scan: std::mem::replace(scan, ScanAccumulator::new()),
                limits: *limits,
                source,
                hits: Arc::clone(hits),
                range: start..end,
            };
            if inner.sender.send(job).is_err() {
                inner.fail();
            }
            sent += 1;
            start = end;
        }
        let mut parts = vec![(BatchStats::default(), None); sent];
        for _ in 0..sent {
            let Ok(done) = inner.receiver.recv() else {
                inner.fail();
            };
            scans[done.slice] = done.scan;
            parts[done.slice] = (done.stats, done.error);
        }
        parts
    }
}

impl<const SIDE: usize> Inner<SIDE> {
    /// The pipeline has stopped by itself, which only a panic in a worker does.
    fn fail(&mut self) -> ! {
        let cause = match self.pipeline.take().map(Pipeline::join) {
            Some(Err(error)) => error.to_string(),
            _ => "it stopped without an error".to_string(),
        };
        panic!("the scan pool failed: {cause}");
    }
}

impl<const SIDE: usize> Drop for ScanPool<SIDE> {
    fn drop(&mut self) {
        let inner = self
            .inner
            .get_mut()
            .unwrap_or_else(|poison| poison.into_inner());
        if let Some(pipeline) = inner.pipeline.take() {
            pipeline.shutdown();
            let _ = pipeline.join();
        }
    }
}
