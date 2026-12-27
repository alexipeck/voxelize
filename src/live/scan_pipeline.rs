//! Scans through a Pipefitter pipeline, one after another (feature `pipefitter`).
//!
//! `insert_scan_from_source_threads` takes a scan from start to end on the calling
//! thread: it counts the scan, merges the counts into the map and returns, and the
//! caller publishes. With a [`ScanPipeline`] the caller hands a scan over and goes on.
//! A stage of workers counts the scan's slices. A second, ordered stage holds the
//! writer: it merges the slices in scan order, publishes when due and reports. While
//! it merges one scan, the workers already count the next.
//!
//! The map is the one the writer's own calls give for the same scans in the same
//! order. The slices are cut as the writer cuts them, counted by the same
//! `accumulate` and merged by the same `merge_counted`.

use std::collections::VecDeque;
use std::ops::Range;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

use pipefitter::{
    EpochEvent, EpochReceiver, EpochSender, Node, NodeContext, Pipefitter, PipefitterConfig,
    PipelineGraphBuilder, RecvOutputError, inline_node, ordered_node,
};

use super::error::LiveError;
use super::ray::RaySceneWriter;
use super::scan::{CountedRayModel, RayLimits, SCAN_BATCH_RAYS, ScanAccumulator, ScanTiming};
use super::stats::{BatchStats, PublishStats};

// The far ends of a scan's rays, shared with the workers that count them.
type Ends = Arc<[[f64; 3]]>;

/// What a scan's rays are.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ScanKind {
    /// Rays that ended on a surface, as for `insert_scan_from_source_threads`.
    Returns,
    /// Rays that met nothing, as for `insert_free_scan_from_source_threads`.
    NoReturns,
}

/// One scan to hand over: rays from one source.
#[derive(Clone, Debug)]
pub struct Scan {
    pub source: [f64; 3],
    /// The far end of each ray.
    pub ends: Arc<[[f64; 3]]>,
    pub kind: ScanKind,
}

impl Scan {
    /// A scan of rays that ended on a surface.
    pub fn returns(source: [f64; 3], hits: impl Into<Arc<[[f64; 3]]>>) -> Self {
        Self {
            source,
            ends: hits.into(),
            kind: ScanKind::Returns,
        }
    }

    /// A scan of rays that met nothing.
    pub fn no_returns(source: [f64; 3], ends: impl Into<Arc<[[f64; 3]]>>) -> Self {
        Self {
            source,
            ends: ends.into(),
            kind: ScanKind::NoReturns,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ScanPipelineOptions {
    /// Workers that count, and the slices a scan is cut into.
    pub count_threads: usize,
    /// Threads for merging and for publishing.
    pub merge_threads: usize,
    /// Scans the pipeline holds, in work or waiting, before `try_submit` hands one back.
    pub max_in_flight: usize,
    /// Publish after every this many scans; 0 never publishes.
    pub publish_every: usize,
}

impl ScanPipelineOptions {
    /// `threads` for counting and for merging, two scans in flight, a publication after
    /// every scan.
    pub fn threads(threads: usize) -> Self {
        Self {
            count_threads: threads,
            merge_threads: threads,
            max_in_flight: 2,
            publish_every: 1,
        }
    }
}

/// What became of one scan. Reports come in the order the scans were handed over.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ScanReport {
    /// The scan's number: 0 for the first one handed over.
    pub scan: u64,
    /// What the writer's own call returns for the scan.
    pub result: Result<BatchStats, LiveError>,
    /// The publication made after this scan, when one was due.
    pub published: Option<Result<PublishStats, LiveError>>,
    /// Counting the scan's slices, summed over the workers.
    pub count_ns: u64,
    /// Merging the counts into the map.
    pub merge_ns: u64,
    /// Publishing, when one was due.
    pub publish_ns: u64,
    /// From the hand-over until the scan was merged and, when due, published.
    pub latency_ns: u64,
}

/// Why a scan was not taken. Both hand the scan back.
#[derive(Clone, Debug)]
pub enum SubmitError {
    /// The pipeline already holds `max_in_flight` scans.
    Full(Scan),
    /// The pipeline has stopped by itself; `finish` says why.
    Stopped(Scan),
}

/// What `ScanPipeline::finish` returns.
pub struct FinishedScans<M: CountedRayModel, const SIDE: usize = 16> {
    pub writer: RaySceneWriter<M, SIDE>,
    /// The reports not taken before, in scan order.
    pub reports: Vec<ScanReport>,
    /// Why the pipeline stopped by itself, if it did. Scans without a report are then
    /// not in the map, or only in part.
    pub failure: Option<String>,
}

/// A pipeline that could not start. The writer comes back as it was given. It is
/// returned in a box because a writer is large.
pub struct StartFailed<M: CountedRayModel, const SIDE: usize = 16> {
    pub writer: RaySceneWriter<M, SIDE>,
    pub reason: String,
}

impl<M: CountedRayModel, const SIDE: usize> std::fmt::Debug for StartFailed<M, SIDE> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "the scan pipeline could not start: {}", self.reason)
    }
}

// What the merge stage must know about the batch an item belongs to.
#[derive(Clone, Copy)]
struct Header {
    scan: u64,
    rays: u64,
    kind: ScanKind,
    first_batch: bool,
    last_batch: bool,
    submitted: Instant,
}

// The slice is the large variant and the usual one; a box would cost an allocation a slice.
#[allow(clippy::large_enum_variant)]
enum Work<const SIDE: usize> {
    /// One slice of a batch, with the accumulator to count it into.
    Slice {
        header: Header,
        scan: ScanAccumulator<SIDE>,
        limits: RayLimits,
        source: [f64; 3],
        ends: Ends,
        range: Range<usize>,
    },
    /// A scan the writer takes whole: one without rays, or any scan when the writer has
    /// a chunk limit and so inserts ray by ray.
    Whole {
        header: Header,
        source: [f64; 3],
        ends: Ends,
    },
}

#[allow(clippy::large_enum_variant)]
enum Counted<const SIDE: usize> {
    Slice {
        header: Header,
        scan: ScanAccumulator<SIDE>,
        stats: BatchStats,
        error: Option<LiveError>,
        count_ns: u64,
    },
    Whole {
        header: Header,
        source: [f64; 3],
        ends: Ends,
    },
}

type Shared<T> = Arc<Mutex<T>>;

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(|poison| poison.into_inner())
}

/// The ordered stage. The writer is not its state but shared with the pipeline's owner,
/// behind a lock no one contends for: a stage's state is dropped when a pipeline
/// fails, and the map must outlive that.
struct Merge<M: CountedRayModel, const SIDE: usize> {
    writer: Shared<Option<RaySceneWriter<M, SIDE>>>,
    spare: Shared<Vec<ScanAccumulator<SIDE>>>,
    merged: Arc<AtomicU64>,
    merge_threads: usize,
    publish_every: usize,
}

struct MergeState<const SIDE: usize> {
    // The batch being gathered: one epoch.
    header: Option<Header>,
    slices: Vec<ScanAccumulator<SIDE>>,
    parts: Vec<(BatchStats, Option<LiveError>)>,
    whole: Option<([f64; 3], Ends)>,
    // The scan in work, which is several batches when it is long.
    stats: BatchStats,
    failed: Option<LiveError>,
    count_ns: u64,
    merge_ns: u64,
}

impl<M, const SIDE: usize> Node for Merge<M, SIDE>
where
    M: CountedRayModel + Send + 'static,
    M::Cell: Send + Sync + 'static,
{
    type Input = Counted<SIDE>;
    type Output = ScanReport;
    type Error = String;
    type State = MergeState<SIDE>;

    fn init(&self) -> Result<Self::State, String> {
        Ok(MergeState {
            header: None,
            slices: Vec::new(),
            parts: Vec::new(),
            whole: None,
            stats: BatchStats::default(),
            failed: None,
            count_ns: 0,
            merge_ns: 0,
        })
    }

    // Items of one batch arrive in slice order.
    fn process(
        &self,
        state: &mut Self::State,
        input: Counted<SIDE>,
        _: &mut NodeContext<ScanReport, String>,
    ) -> Result<(), String> {
        match input {
            Counted::Slice {
                header,
                scan,
                stats,
                error,
                count_ns,
            } => {
                state.header = Some(header);
                state.slices.push(scan);
                state.parts.push((stats, error));
                state.count_ns += count_ns;
            }
            Counted::Whole {
                header,
                source,
                ends,
            } => {
                state.header = Some(header);
                state.whole = Some((source, ends));
            }
        }
        Ok(())
    }

    fn end_epoch(
        &self,
        state: &mut Self::State,
        _: u64,
        ctx: &mut NodeContext<ScanReport, String>,
    ) -> Result<(), String> {
        // An epoch without items is the one left open when the pipeline is shut down.
        let Some(header) = state.header.take() else {
            return Ok(());
        };
        let mut guard = lock(&self.writer);
        let writer = guard
            .as_mut()
            .ok_or("the writer was taken while a scan was in work")?;
        let merging = Instant::now();
        if header.first_batch {
            state.stats = BatchStats {
                input: header.rays,
                ..BatchStats::default()
            };
            state.failed = None;
            writer.scan_timing = ScanTiming::default();
        }
        if let Some((source, ends)) = state.whole.take() {
            let result = match header.kind {
                ScanKind::Returns => {
                    writer.insert_scan_from_source_threads(source, &ends, self.merge_threads)
                }
                ScanKind::NoReturns => {
                    writer.insert_free_scan_from_source_threads(source, &ends, self.merge_threads)
                }
            };
            match result {
                Ok(stats) => state.stats = stats,
                Err(error) => state.failed = Some(error),
            }
        } else if state.failed.is_some() {
            // An earlier batch of this scan failed. As in the writer's own call, nothing
            // after it is applied.
            for scan in &mut state.slices {
                scan.discard();
            }
            state.parts.clear();
        } else {
            // The writer merges the accumulators it holds, so it holds these for the call.
            std::mem::swap(&mut writer.scan, &mut state.slices);
            let parts = std::mem::take(&mut state.parts);
            if let Err(error) = writer.merge_counted(parts, self.merge_threads, &mut state.stats) {
                state.failed = Some(error);
            }
            std::mem::swap(&mut writer.scan, &mut state.slices);
        }
        lock(&self.spare).append(&mut state.slices);
        state.merge_ns += merging.elapsed().as_nanos() as u64;
        if !header.last_batch {
            return Ok(());
        }

        let due = self.publish_every > 0 && (header.scan + 1) % self.publish_every as u64 == 0;
        let publishing = Instant::now();
        let published = due.then(|| writer.publish_threads(self.merge_threads));
        let publish_ns = if due {
            publishing.elapsed().as_nanos() as u64
        } else {
            0
        };
        drop(guard);
        let report = ScanReport {
            scan: header.scan,
            result: match state.failed.take() {
                Some(error) => Err(error),
                None => Ok(state.stats),
            },
            published,
            count_ns: std::mem::take(&mut state.count_ns),
            merge_ns: std::mem::take(&mut state.merge_ns),
            publish_ns,
            latency_ns: header.submitted.elapsed().as_nanos() as u64,
        };
        // Counted before the report goes out, so that whoever reads the report finds
        // the scan no longer in flight.
        self.merged.fetch_add(1, Ordering::Release);
        ctx.emit(report);
        Ok(())
    }
}

type Pipeline<const SIDE: usize> = Pipefitter<Work<SIDE>, ScanReport, String>;

/// A writer fed through a pipeline. See the module's description. Dropping it without
/// `finish` stops the stages and drops the writer with them.
pub struct ScanPipeline<M: CountedRayModel, const SIDE: usize = 16> {
    writer: Shared<Option<RaySceneWriter<M, SIDE>>>,
    pipeline: Option<Pipeline<SIDE>>,
    sender: EpochSender<Work<SIDE>>,
    receiver: EpochReceiver<ScanReport>,
    spare: Shared<Vec<ScanAccumulator<SIDE>>>,
    merged: Arc<AtomicU64>,
    limits: [RayLimits; 2],
    // The writer has a chunk limit: it inserts ray by ray, so every scan goes in whole.
    whole: bool,
    options: ScanPipelineOptions,
    submitted: u64,
    received: u64,
    refused: u64,
    // Reports taken from the pipeline while `submit` waited for room.
    pending: VecDeque<ScanReport>,
    stopped: bool,
}

impl<M, const SIDE: usize> ScanPipeline<M, SIDE>
where
    M: CountedRayModel + Send + 'static,
    M::Cell: Send + Sync + 'static,
{
    /// Starts the stages around `writer`. Thread counts of 0 are taken as 1. A pipeline
    /// that cannot start hands the writer back. Pipefitter gives a start 10 s by the
    /// clock, so a process frozen that long in the middle of one gets that error
    /// although nothing is wrong; starting again then works.
    pub fn start(
        writer: RaySceneWriter<M, SIDE>,
        options: ScanPipelineOptions,
    ) -> Result<Self, Box<StartFailed<M, SIDE>>> {
        if super::scan_pool::start_refused() {
            return Err(Box::new(StartFailed {
                writer,
                reason: "refused by a test".to_string(),
            }));
        }
        let options = ScanPipelineOptions {
            count_threads: options.count_threads.max(1),
            merge_threads: options.merge_threads.max(1),
            ..options
        };
        let limits = [writer.ray_limits(false), writer.ray_limits(true)];
        let whole = writer.max_chunks.is_some();
        let writer = Arc::new(Mutex::new(Some(writer)));
        let spare = Arc::new(Mutex::new(Vec::new()));
        let merged = Arc::new(AtomicU64::new(0));

        let mut builder = PipelineGraphBuilder::<Work<SIDE>, String>::new();
        builder.fixed_mode();
        builder.enable_epochs();
        // A batch is an epoch. A scan is one batch unless it has more than
        // `SCAN_BATCH_RAYS` rays, so this leaves room for every scan in flight.
        builder.epoch_window(64.max(options.max_in_flight.saturating_mul(4)));
        let input = builder.input();
        let count = inline_node(
            "count",
            || Ok(()),
            |_: &mut (), work: Work<SIDE>, ctx: &mut NodeContext<Counted<SIDE>, String>| {
                ctx.emit(match work {
                    Work::Slice {
                        header,
                        mut scan,
                        limits,
                        source,
                        ends,
                        range,
                    } => {
                        let counting = Instant::now();
                        let (stats, error) = scan.accumulate(&limits, source, &ends[range]);
                        Counted::Slice {
                            header,
                            scan,
                            stats,
                            error,
                            count_ns: counting.elapsed().as_nanos() as u64,
                        }
                    }
                    Work::Whole {
                        header,
                        source,
                        ends,
                    } => Counted::Whole {
                        header,
                        source,
                        ends,
                    },
                });
                Ok(())
            },
        )
        .fixed_threads(options.count_threads);
        let counted = builder.add_node(input, count);
        let merge = ordered_node(
            "merge",
            Merge {
                writer: Arc::clone(&writer),
                spare: Arc::clone(&spare),
                merged: Arc::clone(&merged),
                merge_threads: options.merge_threads,
                publish_every: options.publish_every,
            },
        )
        .fixed_threads(1);
        let reports = builder.add_node(counted, merge);
        // The writer was moved in for the `merge` stage; a failed start takes it out again.
        let failed = |reason: String| {
            Box::new(StartFailed {
                writer: lock(&writer)
                    .take()
                    .expect("the writer is in the pipeline until it has started"),
                reason,
            })
        };
        let pipeline = match Pipeline::start(PipefitterConfig::default(), builder.finish(reports)) {
            Ok(pipeline) => pipeline,
            Err(error) => return Err(failed(error.to_string())),
        };
        let sender = match pipeline.epoch_sender() {
            Ok(sender) => sender,
            Err(error) => {
                pipeline.shutdown();
                let _ = pipeline.join();
                return Err(failed(error.to_string()));
            }
        };
        Ok(Self {
            receiver: pipeline.epoch_receiver(),
            sender,
            pipeline: Some(pipeline),
            writer,
            spare,
            merged,
            limits,
            whole,
            options,
            submitted: 0,
            received: 0,
            refused: 0,
            pending: VecDeque::new(),
            stopped: false,
        })
    }

    /// Scans handed over and not yet merged.
    pub fn in_flight(&self) -> usize {
        (self.submitted - self.merged.load(Ordering::Acquire)) as usize
    }

    /// Scans `try_submit` handed back because the pipeline was full.
    pub fn refused(&self) -> u64 {
        self.refused
    }

    /// Hands a scan over if the pipeline holds fewer than `max_in_flight`, and returns
    /// the scan's number. It does not wait for room. (A scan of more than
    /// `SCAN_BATCH_RAYS` rays goes in as several batches; with more of them than the
    /// pipeline takes at once, 64 or more, the call waits for the scan's own first
    /// batches.)
    pub fn try_submit(&mut self, scan: Scan) -> Result<u64, SubmitError> {
        if self.stopped {
            return Err(SubmitError::Stopped(scan));
        }
        if self.in_flight() >= self.options.max_in_flight {
            self.refused += 1;
            return Err(SubmitError::Full(scan));
        }
        self.send(scan)
    }

    /// Hands a scan over, waiting for room first. Reports that arrive meanwhile are
    /// kept for `report`.
    pub fn submit(&mut self, scan: Scan) -> Result<u64, SubmitError> {
        while !self.stopped && self.in_flight() >= self.options.max_in_flight.max(1) {
            if let Some(report) = self.next_report(None) {
                self.pending.push_back(report);
            }
        }
        if self.stopped {
            return Err(SubmitError::Stopped(scan));
        }
        self.send(scan)
    }

    /// The next report, if one is ready.
    pub fn try_report(&mut self) -> Option<ScanReport> {
        match self.pending.pop_front() {
            Some(report) => Some(report),
            None => self.next_report(Some(Duration::ZERO)),
        }
    }

    /// Waits for the next report. `None` when every scan handed over has reported, or
    /// the pipeline has stopped by itself.
    pub fn report(&mut self) -> Option<ScanReport> {
        match self.pending.pop_front() {
            Some(report) => Some(report),
            None => self.next_report(None),
        }
    }

    /// Lets the scans in flight finish, stops the stages and gives the writer back.
    pub fn finish(mut self) -> FinishedScans<M, SIDE> {
        let mut reports: Vec<_> = std::mem::take(&mut self.pending).into();
        let mut failure = None;
        if let Some(pipeline) = self.pipeline.take() {
            // A graceful shutdown: what is queued is still worked through.
            pipeline.shutdown();
            while let Some(report) = self.next_report(None) {
                reports.push(report);
            }
            if let Err(error) = pipeline.join() {
                failure = Some(error.to_string());
            }
        }
        let writer = lock(&self.writer)
            .take()
            .expect("the writer stays in the pipeline until it is finished");
        FinishedScans {
            writer,
            reports,
            failure,
        }
    }

    // One report from the pipeline, waiting for `wait` (None: until it comes).
    fn next_report(&mut self, wait: Option<Duration>) -> Option<ScanReport> {
        while self.received < self.submitted && !self.stopped {
            let event = match wait {
                Some(wait) => self.receiver.recv_timeout(wait),
                None => self.receiver.recv(),
            };
            match event {
                Ok(EpochEvent::Item { value, .. }) => {
                    self.received += 1;
                    return Some(value);
                }
                Ok(_) => {}
                Err(RecvOutputError::Timeout) => return None,
                Err(_) => self.stopped = true,
            }
        }
        None
    }

    fn send(&mut self, scan: Scan) -> Result<u64, SubmitError> {
        let number = self.submitted;
        let rays = scan.ends.len();
        let header = Header {
            scan: number,
            rays: rays as u64,
            kind: scan.kind,
            first_batch: true,
            last_batch: true,
            submitted: Instant::now(),
        };
        let sent = if self.whole || rays == 0 {
            self.send_batch(std::iter::once(Work::Whole {
                header,
                source: scan.source,
                ends: Arc::clone(&scan.ends),
            }))
        } else {
            let limits = self.limits[usize::from(scan.kind == ScanKind::NoReturns)];
            let threads = self.options.count_threads;
            // Batches and slices as `scan_inner` cuts them.
            (0..rays).step_by(SCAN_BATCH_RAYS).try_for_each(|start| {
                let end = (start + SCAN_BATCH_RAYS).min(rays);
                let per_slice = (end - start).div_ceil(threads).max(1);
                let header = Header {
                    first_batch: start == 0,
                    last_batch: end == rays,
                    ..header
                };
                let slices: Vec<_> = (start..end)
                    .step_by(per_slice)
                    .map(|at| Work::Slice {
                        header,
                        scan: lock(&self.spare).pop().unwrap_or_else(ScanAccumulator::new),
                        limits,
                        source: scan.source,
                        ends: Arc::clone(&scan.ends),
                        range: at..(at + per_slice).min(end),
                    })
                    .collect();
                self.send_batch(slices.into_iter())
            })
        };
        match sent {
            Ok(()) => {
                self.submitted += 1;
                Ok(number)
            }
            Err(()) => {
                self.stopped = true;
                Err(SubmitError::Stopped(scan))
            }
        }
    }

    // One batch is one epoch.
    fn send_batch(&mut self, items: impl Iterator<Item = Work<SIDE>>) -> Result<(), ()> {
        for item in items {
            self.sender.send(item).map_err(|_| ())?;
        }
        let epoch = self.sender.current_epoch();
        self.sender.close_epoch(epoch).map_err(|_| ())
    }
}

impl<M: CountedRayModel, const SIDE: usize> Drop for ScanPipeline<M, SIDE> {
    fn drop(&mut self) {
        if let Some(pipeline) = self.pipeline.take() {
            pipeline.shutdown();
            let _ = pipeline.join();
        }
    }
}
