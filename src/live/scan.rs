use std::collections::HashMap;

use super::chunk::WorkingChunk;
use super::dda::{GridRay, RayCellContext, RayCellRole, walk};
use super::error::LiveError;
use super::geometry::{ChunkKey, VoxelGeometry, VoxelKey};
use super::model::RayUpdateModel;
use super::ray::{RaySceneWriter, attach_stats, segment_length};
use super::stats::BatchStats;
use super::store::{ChunkStore, DirtySet};
use super::{RangeClass, RangeFilter};

/// Rays counted before the counts are added to the map. A larger call is split into
/// batches of this many, which keeps every count in one `apply_counts` at or below 2^20.
pub const SCAN_BATCH_RAYS: usize = 1 << 20;

// Above this many chunk slots, a scan's box is too large for the lookup table and its
// chunks are found through a hash map instead.
const MAX_TABLE_SLOTS: i64 = 1 << 22;

/// What carries the counting threads of `insert_scan_from_source_threads`. Every engine
/// gives the same map and statistics.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[non_exhaustive]
pub enum ScanEngine {
    /// Scoped threads, made for each call and lent the hits and the accumulators.
    #[default]
    Scoped,
    /// A standing Pipefitter pool kept by the writer, started at the first call that
    /// counts on more than one thread. Its workers cannot be lent anything, so a call
    /// that takes its hits as a slice copies them once; `insert_scan_shared` does not.
    /// A call whose pool cannot start is counted on scoped threads (`scan_pool_failures`).
    #[cfg(feature = "pipefitter")]
    Pool,
}

/// Where the last `insert_scan_from_source` call spent its time, summed over its batches.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ScanTiming {
    /// Counting the rays' events: wall time, all threads together.
    pub count_ns: u64,
    /// Adding the counts to the map, on the calling thread.
    pub merge_ns: u64,
    /// Chunk blocks counted into, once per thread that touched each.
    pub blocks: u64,
    /// Voxels written to the map, once per thread that counted each.
    pub voxels: u64,
}

/// A ray model whose result depends only on how many hit and free events a cell gets,
/// not on their order, so a scan's events can be counted first and applied once. It is
/// shared by the merging threads, so `apply_counts` takes `&self`.
pub trait CountedRayModel: RayUpdateModel + Sync {
    /// Applies `hits` hit events and `misses` free events to `cell` at once.
    fn apply_counts(&self, cell: &mut Self::Cell, hits: u32, misses: u32);
}

impl<M: CountedRayModel, const SIDE: usize> RaySceneWriter<M, SIDE> {
    /// Same result and statistics as `insert_rays_from_source`, but each voxel the scan
    /// touches is written to the map once: the rays' events are first counted in a
    /// scan-local accumulator, then each voxel's hit and free counts are applied together.
    /// With `max_chunks` set it falls back to `insert_rays_from_source`.
    pub fn insert_scan_from_source(
        &mut self,
        source: [f64; 3],
        hits: &[[f64; 3]],
    ) -> Result<BatchStats, LiveError> {
        self.insert_scan_from_source_threads(source, hits, 1)
    }

    /// `insert_scan_from_source` with the rays split into `threads` contiguous slices,
    /// each counted on its own thread, and the counts added to the map on up to `threads`
    /// threads, each chunk by one thread in slice order. The result does not depend on the
    /// thread count.
    pub fn insert_scan_from_source_threads(
        &mut self,
        source: [f64; 3],
        hits: &[[f64; 3]],
        threads: usize,
    ) -> Result<BatchStats, LiveError> {
        if self.max_chunks.is_some() {
            self.scan_timing = ScanTiming::default();
            return self.insert_rays_from_source(source, hits);
        }
        self.scan_inner(source, hits, threads, false, None)
    }

    /// `insert_scan_from_source_threads` for hits the caller already holds in an `Arc`.
    /// The same map and statistics; with `ScanEngine::Pool` the hits are shared with the
    /// workers instead of copied.
    #[cfg(feature = "pipefitter")]
    pub fn insert_scan_shared(
        &mut self,
        source: [f64; 3],
        hits: &std::sync::Arc<[[f64; 3]]>,
        threads: usize,
    ) -> Result<BatchStats, LiveError> {
        if self.max_chunks.is_some() {
            self.scan_timing = ScanTiming::default();
            return self.insert_rays_from_source(source, hits);
        }
        self.scan_inner(source, hits, threads, false, Some(hits))
    }

    /// Chooses what carries the counting threads from the next call on.
    pub fn set_scan_engine(&mut self, engine: ScanEngine) {
        self.scan_engine = engine;
        #[cfg(feature = "pipefitter")]
        if engine != ScanEngine::Pool {
            self.scan_pool = None;
        }
    }

    pub fn scan_engine(&self) -> ScanEngine {
        self.scan_engine
    }

    /// How often `ScanEngine::Pool` could not start its workers, and why the last time.
    /// Each such call was counted on scoped threads instead.
    #[cfg(feature = "pipefitter")]
    pub fn scan_pool_failures(&self) -> (u64, Option<&str>) {
        (
            self.scan_pool_failure.0,
            self.scan_pool_failure.1.as_deref(),
        )
    }

    /// Rays from `source` to each of `ends` that met nothing: every voxel a ray crosses, its end's
    /// included, counts one free event and none a hit (a beam with no return, cleared to a set range).
    /// With a free range a longer ray is walked only that far. Scan path only: with `max_chunks` set
    /// nothing is inserted and every ray is counted invalid.
    pub fn insert_free_scan_from_source_threads(
        &mut self,
        source: [f64; 3],
        ends: &[[f64; 3]],
        threads: usize,
    ) -> Result<BatchStats, LiveError> {
        if self.max_chunks.is_some() {
            self.scan_timing = ScanTiming::default();
            return Ok(BatchStats { input: ends.len() as u64, invalid: ends.len() as u64, ..BatchStats::default() });
        }
        self.scan_inner(source, ends, threads, true, None)
    }

    // `shared` is `hits` in an `Arc`, when the caller has one; only the pool uses it.
    #[cfg_attr(not(feature = "pipefitter"), allow(unused_variables))]
    fn scan_inner(
        &mut self,
        source: [f64; 3],
        hits: &[[f64; 3]],
        threads: usize,
        free_only: bool,
        shared: Option<&std::sync::Arc<[[f64; 3]]>>,
    ) -> Result<BatchStats, LiveError> {
        self.scan_timing = ScanTiming::default();
        let mut stats = BatchStats {
            input: hits.len() as u64,
            ..BatchStats::default()
        };
        let threads = threads.max(1);
        while self.scan.len() < threads {
            self.scan.push(ScanAccumulator::new());
        }
        let ray = self.ray_limits(free_only);
        #[cfg(feature = "pipefitter")]
        if threads > 1
            && self.scan_engine == ScanEngine::Pool
            && self
                .scan_pool
                .as_ref()
                .is_none_or(|pool| pool.workers() != threads)
        {
            // A pool that cannot start leaves this call to the scoped threads, which give
            // the same map. The next call tries again.
            self.scan_pool = match super::scan_pool::ScanPool::start(threads) {
                Ok(pool) => Some(pool),
                Err(reason) => {
                    self.scan_pool_failure = (self.scan_pool_failure.0 + 1, Some(reason));
                    None
                }
            };
        }
        // The pool's workers share the hits, copied once here when the caller lent a slice.
        #[cfg(feature = "pipefitter")]
        let pooled = (threads > 1 && self.scan_pool.is_some()).then(|| {
            shared
                .cloned()
                .unwrap_or_else(|| std::sync::Arc::from(hits))
        });
        // Where the batch starts in `hits`, for the pool, which is given a range of them.
        #[cfg(feature = "pipefitter")]
        let mut batch_start = 0;
        for batch in hits.chunks(SCAN_BATCH_RAYS) {
            let per_slice = batch.len().div_ceil(threads).max(1);
            let mut parts = Vec::with_capacity(threads);
            let counting = std::time::Instant::now();
            #[cfg(feature = "pipefitter")]
            let on_pool = match (&pooled, &mut self.scan_pool) {
                (Some(hits), Some(pool)) => {
                    let range = batch_start..batch_start + batch.len();
                    batch_start = range.end;
                    parts = pool.count(
                        &mut self.scan[..threads],
                        &ray,
                        source,
                        hits,
                        range,
                        per_slice,
                    );
                    true
                }
                _ => false,
            };
            #[cfg(not(feature = "pipefitter"))]
            let on_pool = false;
            if on_pool {
            } else if threads == 1 {
                parts.push(self.scan[0].accumulate(&ray, source, batch));
            } else {
                // With the `rayon` feature the slices are counted on rayon's global pool, so
                // no thread is made per batch. The slices and their order are the same.
                #[cfg(feature = "rayon")]
                {
                    use rayon::prelude::*;
                    let ray = &ray;
                    let slices: Vec<&[[f64; 3]]> = batch.chunks(per_slice).collect();
                    let count = slices.len().min(self.scan.len());
                    parts.extend(
                        self.scan[..count]
                            .par_iter_mut()
                            .zip(slices[..count].par_iter())
                            .map(|(scan, slice)| scan.accumulate(ray, source, slice))
                            .collect::<Vec<_>>(),
                    );
                }
                #[cfg(not(feature = "rayon"))]
                std::thread::scope(|scope| {
                    let handles: Vec<_> = self
                        .scan
                        .iter_mut()
                        .zip(batch.chunks(per_slice))
                        .map(|(scan, slice)| {
                            let ray = &ray;
                            scope.spawn(move || scan.accumulate(ray, source, slice))
                        })
                        .collect();
                    for handle in handles {
                        match handle.join() {
                            Ok(part) => parts.push(part),
                            Err(panic) => std::panic::resume_unwind(panic),
                        }
                    }
                });
            }
            self.scan_timing.count_ns += counting.elapsed().as_nanos() as u64;
            self.merge_counted(parts, threads, &mut stats)?;
        }
        Ok(stats)
    }

    /// What `accumulate` checks for this writer's rays.
    pub(super) fn ray_limits(&self, free_only: bool) -> RayLimits {
        RayLimits {
            geometry: self.geometry,
            range: self.range,
            cell_cap: self.cell_cap,
            metric_length: self.model.needs_metric_length(),
            free_range: self.free_range,
            free_only,
        }
    }

    /// Adds the counted slices `self.scan[..parts.len()]` to the map, with what each
    /// slice's `accumulate` returned in `parts`, and the counters to `stats`. An error
    /// carries `stats` as far as it got.
    pub(super) fn merge_counted(
        &mut self,
        parts: Vec<(BatchStats, Option<LiveError>)>,
        threads: usize,
        stats: &mut BatchStats,
    ) -> Result<(), LiveError> {
        let merging = std::time::Instant::now();
        // Slices go into the map in ray order. After a failed ray, as in the per-ray
        // path, nothing later is applied.
        let counted = parts.len();
        let mut failure = None;
        let mut merged = 0;
        for (part, error) in parts {
            add_ray_counts(stats, part);
            merged += 1;
            if error.is_some() {
                failure = error;
                break;
            }
        }
        let (scans, skipped) = self.scan.split_at_mut(merged);
        for scan in &mut skipped[..counted - merged] {
            scan.discard();
        }
        self.scan_timing.blocks += scans.iter().map(|s| s.keys.len() as u64).sum::<u64>();
        let (over_capacity, voxels) = merge_scans(
            scans,
            &mut self.store,
            &mut self.dirty,
            &self.model,
            threads,
            stats,
        );
        self.scan_timing.voxels += voxels;
        self.scan_timing.merge_ns += merging.elapsed().as_nanos() as u64;
        if over_capacity {
            return Err(LiveError::PartialUpdate { stats: *stats });
        }
        if let Some(err) = failure {
            return Err(attach_stats(err, *stats));
        }
        Ok(())
    }

    /// Timing of the last `insert_scan_from_source` call; zero after a fallback call.
    pub fn scan_timing(&self) -> ScanTiming {
        self.scan_timing
    }
}

fn add_ray_counts(total: &mut BatchStats, part: BatchStats) {
    total.accepted += part.accepted;
    total.filtered_by_range += part.filtered_by_range;
    total.invalid += part.invalid;
    total.distance_overflow += part.distance_overflow;
    total.capacity_rejected += part.capacity_rejected;
}

// What the per-ray path checks before it walks a ray.
#[derive(Clone, Copy)]
pub(super) struct RayLimits {
    geometry: VoxelGeometry,
    range: Option<RangeFilter>,
    cell_cap: u64,
    metric_length: bool,
    free_range: Option<f64>,
    // Every cell free, the end's too, and no hit: rays with no return.
    free_only: bool,
}

/// Counts of one scan's events per voxel, in blocks aligned with the map's chunks.
/// Blocks are kept between scans and come back zeroed from each merge.
pub(crate) struct ScanAccumulator<const SIDE: usize> {
    // Hit and free event counts, one block of SIDE³ cells per chunk in use, back to back.
    // A merge reads every cell of each block in use: a scan fills its chunks well (about
    // a third of their cells in the warehouse), so that costs less than marking each
    // touched cell as it is counted.
    counts: Vec<[u32; 2]>,
    // Chunk of each block in use, in first-touch order.
    keys: Vec<ChunkKey>,
    // Block index plus one for each chunk in the scan's box, 0 for none.
    table: Vec<u32>,
    spill: HashMap<ChunkKey, u32>,
    low: [i64; 3],
    dims: [i64; 3],
}

impl<const SIDE: usize> ScanAccumulator<SIDE> {
    const CELLS: usize = {
        assert!(SIDE.is_power_of_two());
        SIDE * SIDE * SIDE
    };

    pub(crate) fn new() -> Self {
        Self {
            counts: Vec::new(),
            keys: Vec::new(),
            table: Vec::new(),
            spill: HashMap::new(),
            low: [0; 3],
            dims: [0; 3],
        }
    }

    // Every cell of a ray lies in the box of its two end voxels, so the box of the source
    // and the hits holds the whole scan.
    fn reset_box(&mut self, geometry: &VoxelGeometry, source: [f64; 3], hits: &[[f64; 3]]) {
        let side = SIDE as i64;
        let (mut low, mut high) = ([i64::MAX; 3], [i64::MIN; 3]);
        for point in std::iter::once(&source).chain(hits) {
            let Ok(key) = geometry.voxel_key(*point) else {
                continue;
            };
            for (axis, value) in [key.x, key.y, key.z].into_iter().enumerate() {
                let chunk = value.div_euclid(side);
                low[axis] = low[axis].min(chunk);
                high[axis] = high[axis].max(chunk);
            }
        }
        self.table.clear();
        self.dims = [0; 3];
        let extent = |axis: usize| high[axis].checked_sub(low[axis])?.checked_add(1);
        let slots = (|| extent(0)?.checked_mul(extent(1)?)?.checked_mul(extent(2)?))();
        if let Some(slots) = slots
            && slots > 0
            && slots <= MAX_TABLE_SLOTS
        {
            self.low = low;
            self.dims = [extent(0).unwrap(), extent(1).unwrap(), extent(2).unwrap()];
            self.table.resize(slots as usize, 0);
        }
    }

    /// Counts the events of the rays from `source` to each of `hits`, with the per-ray
    /// path's checks and counters. Stops at a ray whose traversal fails, keeping that
    /// ray's events so far, as the per-ray path does.
    pub(super) fn accumulate(
        &mut self,
        limits: &RayLimits,
        source: [f64; 3],
        hits: &[[f64; 3]],
    ) -> (BatchStats, Option<LiveError>) {
        self.reset_box(&limits.geometry, source, hits);
        // Separate borrows and copies, so the per-cell code below keeps them in registers
        // instead of reloading them through `self` for every cell.
        let Self {
            counts,
            keys,
            table,
            spill,
            low,
            dims,
        } = self;
        let (low, dims) = (*low, dims.map(|d| d as u64));
        let mut stats = BatchStats::default();
        let side = SIDE as i64;
        // SIDE is a power of two, so a shift gives the chunk (floor division, also below
        // zero) and a mask the cell within it.
        let shift = SIDE.trailing_zeros();
        let mask = side - 1;
        // The last chunk counted into and its block: most cells of a ray share a chunk
        // with the cell before.
        let mut last: Option<(ChunkKey, usize)> = None;
        for hit in hits {
            if let Some(filter) = limits.range {
                match filter.classify(source, *hit) {
                    RangeClass::Accept => {}
                    RangeClass::Filtered => {
                        stats.filtered_by_range += 1;
                        continue;
                    }
                    RangeClass::Invalid => {
                        stats.invalid += 1;
                        continue;
                    }
                    RangeClass::Overflow => {
                        stats.distance_overflow += 1;
                        continue;
                    }
                }
            }
            // With a free range, a longer ray walks only its first `free_range` metres, all free, and its end
            // cell counts one hit on its own.
            let cut = limits.free_range.and_then(|r| {
                let d = [hit[0] - source[0], hit[1] - source[1], hit[2] - source[2]];
                let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
                (len > r).then(|| [source[0] + d[0] * r / len, source[1] + d[1] * r / len, source[2] + d[2] * r / len])
            });
            let end = cut.unwrap_or(*hit);
            let Ok(grid) = GridRay::new(&limits.geometry, source, end) else {
                stats.invalid += 1;
                continue;
            };
            let upper = grid.cell_upper_bound();
            if upper > u128::from(limits.cell_cap) {
                stats.capacity_rejected += 1;
                continue;
            }
            if limits.metric_length {
                match segment_length(source, *hit) {
                    Ok(_) => {}
                    Err(LiveError::DistanceOverflow) => {
                        stats.distance_overflow += 1;
                        continue;
                    }
                    Err(_) => {
                        stats.invalid += 1;
                        continue;
                    }
                }
            }
            let step_limit = u64::try_from(upper.saturating_add(8)).unwrap_or(u64::MAX);
            let mut count = |key: VoxelKey, free: bool| {
                let chunk = ChunkKey {
                    x: key.x >> shift,
                    y: key.y >> shift,
                    z: key.z >> shift,
                };
                let index = match last {
                    Some((key, index)) if key == chunk => index,
                    _ => {
                        let slot = slot_in(chunk, low, dims);
                        let stored = match slot {
                            Some(slot) => table[slot],
                            None => spill.get(&chunk).copied().unwrap_or(0),
                        };
                        let index = match stored {
                            0 => new_block::<SIDE>(counts, keys, table, spill, chunk, slot),
                            stored => stored as usize - 1,
                        };
                        last = Some((chunk, index));
                        index
                    }
                };
                let local =
                    ((key.x & mask) + side * ((key.y & mask) + side * (key.z & mask))) as usize;
                counts[index * Self::CELLS + local][free as usize] += 1;
            };
            let walked = walk(&grid, None, step_limit, |event: RayCellContext| {
                count(event.key, limits.free_only || cut.is_some() || event.role == RayCellRole::Free)
            });
            if walked.is_ok() && cut.is_some() && !limits.free_only {
                match limits.geometry.voxel_key(*hit) {
                    Ok(key) => count(key, false),
                    Err(err) => return (stats, Some(err)),
                }
            }
            match walked {
                Ok(_) => stats.accepted += 1,
                Err(err) => return (stats, Some(err)),
            }
        }
        (stats, None)
    }

    /// Drops the counts without applying them.
    pub(super) fn discard(&mut self) {
        for index in 0..self.keys.len() {
            self.counts[index * Self::CELLS..(index + 1) * Self::CELLS].fill([0; 2]);
        }
        self.keys.clear();
        self.spill.clear();
    }
}

// One map chunk and the accumulator blocks that go into it.
type MergeGroup<'a, Cell, const SIDE: usize> =
    (&'a mut WorkingChunk<Cell, SIDE>, Vec<&'a mut [[u32; 2]]>);

// Adds every accumulator's counts to the map. Store slots are found or created on this
// thread in first-touch order; then each touched chunk goes to one of up to `threads`
// threads, which applies the accumulators' counts for it in accumulator order. Each voxel
// therefore gets its counts in the same order as a one-thread merge, and the map is the
// same. Leaves the accumulators empty. Returns whether the store ran out of chunk slots
// (at u32::MAX chunks) and the number of voxel writes.
fn merge_scans<M: CountedRayModel, const SIDE: usize>(
    scans: &mut [ScanAccumulator<SIDE>],
    store: &mut ChunkStore<M::Cell, SIDE>,
    dirty: &mut DirtySet,
    model: &M,
    threads: usize,
    stats: &mut BatchStats,
) -> (bool, u64) {
    let cells = ScanAccumulator::<SIDE>::CELLS;
    // (store slot, accumulator, block), sorted so each chunk's blocks are together and in
    // accumulator order.
    let mut work: Vec<(u32, usize, usize)> = Vec::new();
    let mut over_capacity = false;
    'chunks: for (index, scan) in scans.iter().enumerate() {
        for (block, &chunk) in scan.keys.iter().enumerate() {
            let Some(slot) = store.slot_of(chunk) else {
                over_capacity = true;
                break 'chunks;
            };
            if dirty.mark(chunk) {
                stats.dirty_chunks += 1;
            }
            work.push((slot, index, block));
        }
    }
    work.sort_unstable();
    let mut slots: Vec<u32> = work.iter().map(|w| w.0).collect();
    slots.dedup();
    let init = model.initial_cell();
    // newly observed, voxel writes, hits, misses
    let mut totals = [0u64; 4];
    {
        // Each block's counts as its own slice, moved to the thread that merges its chunk.
        let mut blocks: Vec<Vec<Option<&mut [[u32; 2]]>>> = scans
            .iter_mut()
            .map(|scan| {
                let used = scan.keys.len() * cells;
                scan.counts[..used].chunks_mut(cells).map(Some).collect()
            })
            .collect();
        let mut groups = Vec::with_capacity(slots.len());
        let mut entries = work.iter().peekable();
        for chunk in store.chunks_mut(&slots) {
            let slot = entries.peek().map(|w| w.0);
            let mut list = Vec::new();
            while let Some(&&(s, index, block)) = entries.peek()
                && Some(s) == slot
            {
                list.extend(blocks[index][block].take());
                entries.next();
            }
            groups.push((chunk, list));
        }
        // Blocks left behind when the store ran out of slots are dropped.
        for block in blocks.iter_mut().flatten().flatten() {
            block.fill([0; 2]);
        }
        let merge = |groups: &mut [MergeGroup<'_, M::Cell, SIDE>]| {
            let mut totals = [0u64; 4];
            for (chunk, list) in groups {
                for block in list.iter_mut() {
                    for (local, counts) in block.iter_mut().enumerate() {
                        if *counts == [0; 2] {
                            continue;
                        }
                        let [hits, misses] = std::mem::take(counts);
                        chunk.with_local(local as u16, init, |cell, newly| {
                            model.apply_counts(cell, hits, misses);
                            totals[0] += u64::from(newly);
                        });
                        totals[1] += 1;
                        totals[2] += u64::from(hits);
                        totals[3] += u64::from(misses);
                    }
                }
            }
            totals
        };
        let parts = threads.clamp(1, groups.len().max(1));
        if parts == 1 {
            totals = merge(&mut groups);
        } else {
            let per_part = groups.len().div_ceil(parts);
            let merge = &merge;
            // With the `rayon` feature the parts are merged on rayon's global pool. Each
            // part's chunks are its own, as on the scoped threads.
            #[cfg(feature = "rayon")]
            {
                use rayon::prelude::*;
                let merged: Vec<[u64; 4]> = groups.par_chunks_mut(per_part).map(merge).collect();
                for part in merged {
                    (0..4).for_each(|i| totals[i] += part[i]);
                }
            }
            #[cfg(not(feature = "rayon"))]
            std::thread::scope(|scope| {
                let handles: Vec<_> = groups
                    .chunks_mut(per_part)
                    .map(|part| scope.spawn(move || merge(part)))
                    .collect();
                for handle in handles {
                    match handle.join() {
                        Ok(part) => (0..4).for_each(|i| totals[i] += part[i]),
                        Err(panic) => std::panic::resume_unwind(panic),
                    }
                }
            });
        }
    }
    stats.newly_observed_cells += totals[0];
    stats.hits_applied += totals[2];
    stats.free_cell_updates += totals[3];
    store.add_observed(totals[0]);
    for scan in scans {
        scan.keys.clear();
        scan.spill.clear();
    }
    (over_capacity, totals[1])
}

// Index of `chunk` in the box's table. Wrapped differences compared unsigned: a chunk
// below `low` wraps to a huge value.
#[inline]
fn slot_in(chunk: ChunkKey, low: [i64; 3], dims: [u64; 3]) -> Option<usize> {
    let x = chunk.x.wrapping_sub(low[0]) as u64;
    let y = chunk.y.wrapping_sub(low[1]) as u64;
    let z = chunk.z.wrapping_sub(low[2]) as u64;
    if x >= dims[0] || y >= dims[1] || z >= dims[2] {
        return None;
    }
    Some((x + dims[0] * (y + dims[1] * z)) as usize)
}

// Starts a zeroed block for `chunk`, the first time the scan touches it.
#[cold]
#[inline(never)]
fn new_block<const SIDE: usize>(
    counts: &mut Vec<[u32; 2]>,
    keys: &mut Vec<ChunkKey>,
    table: &mut [u32],
    spill: &mut HashMap<ChunkKey, u32>,
    chunk: ChunkKey,
    slot: Option<usize>,
) -> usize {
    let cells = ScanAccumulator::<SIDE>::CELLS;
    let index = keys.len();
    if (index + 1) * cells > counts.len() {
        counts.resize((index + 1) * cells, [0; 2]);
    }
    keys.push(chunk);
    let stored = index as u32 + 1;
    match slot {
        Some(slot) => table[slot] = stored,
        None => {
            spill.insert(chunk, stored);
        }
    }
    index
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::live::{
        RaySceneConfig, SceneReader, VoteDecay, VoteModel, Votes, VoxelKey, open_ray_scene,
    };
    #[cfg(feature = "pipefitter")]
    use crate::live::{Scan, ScanPipeline, ScanPipelineOptions, SubmitError};

    struct Lcg(u64);

    impl Lcg {
        fn unit(&mut self) -> f64 {
            self.0 = self
                .0
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1);
            f64::from((self.0 >> 33) as u32) / f64::from(u32::MAX)
        }

        fn range(&mut self, lo: f64, hi: f64) -> f64 {
            lo + (hi - lo) * self.unit()
        }
    }

    // A few scans from different sources: rays of mixed length in every direction, a
    // zero-length ray, an invalid hit, and one scan with a far diagonal ray whose box is
    // too large for the lookup table.
    fn scans() -> Vec<([f64; 3], Vec<[f64; 3]>)> {
        let mut lcg = Lcg(0x5ca1_ab1e);
        (0..5)
            .map(|index| {
                let source = [
                    lcg.range(-3.0, 3.0),
                    lcg.range(-3.0, 3.0),
                    lcg.range(-1.0, 1.0),
                ];
                let mut hits: Vec<[f64; 3]> = (0..2500)
                    .map(|_| {
                        let z = lcg.range(-1.0, 1.0);
                        let angle = lcg.range(0.0, std::f64::consts::TAU);
                        let radius = (1.0 - z * z).sqrt();
                        let length = lcg.range(0.0, 14.0);
                        [
                            source[0] + length * radius * angle.cos(),
                            source[1] + length * radius * angle.sin(),
                            source[2] + length * z,
                        ]
                    })
                    .collect();
                hits.push(source);
                hits.push([f64::NAN, 0.0, 0.0]);
                hits.push([source[0] + 60.0, source[1], source[2]]);
                if index == 2 {
                    hits.push([source[0] + 900.0, source[1] + 900.0, source[2] + 900.0]);
                }
                (source, hits)
            })
            .collect()
    }

    fn cells(reader: &SceneReader<Votes>) -> Vec<(VoxelKey, Votes)> {
        let mut cells: Vec<_> = reader.snapshot_all().iter().collect();
        cells.sort_by_key(|(key, _)| (key.x, key.y, key.z));
        cells
    }

    // How a run puts its scans in.
    #[derive(Clone, Copy, Debug)]
    enum Path {
        // One ray at a time.
        PerRay,
        // The scan path, its counting on scoped threads.
        Scoped(usize),
        // The scan path, its counting on the standing pool; the hits lent as a slice.
        #[cfg(feature = "pipefitter")]
        Pool(usize),
        // The same, the hits handed over in an `Arc`.
        #[cfg(feature = "pipefitter")]
        PoolShared(usize),
        // The scans handed to a `ScanPipeline`, which also publishes.
        #[cfg(feature = "pipefitter")]
        Pipeline(usize),
    }

    // The scan path on every engine this build has.
    fn scan_paths(threads: usize) -> Vec<Path> {
        let paths = [
            Path::Scoped(threads),
            #[cfg(feature = "pipefitter")]
            Path::Pool(threads),
            #[cfg(feature = "pipefitter")]
            Path::PoolShared(threads),
            #[cfg(feature = "pipefitter")]
            Path::Pipeline(threads),
        ];
        paths.to_vec()
    }

    // Each scan inserted then published.
    fn run_scene(
        config: &RaySceneConfig,
        model: VoteModel,
        path: Path,
    ) -> (SceneReader<Votes>, Vec<BatchStats>) {
        let geometry = VoxelGeometry::new([0.1, -0.2, 0.05], 0.25).unwrap();
        let (mut writer, reader) = open_ray_scene(geometry, config, model).unwrap();
        #[cfg(feature = "pipefitter")]
        if matches!(path, Path::Pool(_) | Path::PoolShared(_)) {
            writer.set_scan_engine(ScanEngine::Pool);
        }
        #[cfg(feature = "pipefitter")]
        if let Path::Pipeline(threads) = path {
            let mut pipeline =
                ScanPipeline::start(writer, ScanPipelineOptions::threads(threads)).unwrap();
            for (source, hits) in scans() {
                pipeline.submit(Scan::returns(source, hits)).unwrap();
            }
            let finished = pipeline.finish();
            assert_eq!(finished.failure, None);
            let stats = finished
                .reports
                .into_iter()
                .map(|report| report.result.unwrap());
            return (reader, stats.collect());
        }
        let mut stats = Vec::new();
        for (source, hits) in scans() {
            let (scan, threads) = match path {
                Path::PerRay => (writer.insert_rays_from_source(source, &hits), None),
                Path::Scoped(threads) => (
                    writer.insert_scan_from_source_threads(source, &hits, threads),
                    Some(threads),
                ),
                #[cfg(feature = "pipefitter")]
                Path::Pool(threads) => (
                    writer.insert_scan_from_source_threads(source, &hits, threads),
                    Some(threads),
                ),
                #[cfg(feature = "pipefitter")]
                Path::PoolShared(threads) => (
                    writer.insert_scan_shared(source, &std::sync::Arc::from(hits), threads),
                    Some(threads),
                ),
                #[cfg(feature = "pipefitter")]
                Path::Pipeline(_) => unreachable!("returned above"),
            };
            stats.push(scan.unwrap());
            match threads {
                None => writer.publish().unwrap(),
                Some(threads) => writer.publish_threads(threads).unwrap(),
            };
        }
        (reader, stats)
    }

    fn run(
        config: &RaySceneConfig,
        model: VoteModel,
        path: Path,
    ) -> (Vec<(VoxelKey, Votes)>, Vec<BatchStats>) {
        let (reader, stats) = run_scene(config, model, path);
        (cells(&reader), stats)
    }

    #[test]
    fn free_range_votes_free_only_near_the_source_and_keeps_the_hit() {
        let geometry = VoxelGeometry::new([0.0; 3], 0.2).unwrap();
        let config = RaySceneConfig { free_range: Some(2.0), ..RaySceneConfig::default() };
        let (mut writer, reader) = open_ray_scene(geometry, &config, VoteModel::default()).unwrap();
        let source = [0.1, 0.1, 0.1];
        writer.insert_scan_from_source_threads(source, &[[10.1, 0.1, 0.1], [1.1, 0.1, 0.1]], 1).unwrap();
        writer.publish().unwrap();
        let map: HashMap<_, _> = cells(&reader).into_iter().collect();
        let at = |x: i64| map.get(&VoxelKey { x, y: 0, z: 0 }).copied().unwrap_or_default();
        // The long ray: free over its first 2 m (cells 0..=10), nothing between, its end a hit.
        assert!(at(0).misses > 0 && at(9).misses > 0);
        assert_eq!(at(20), Votes::default());
        assert_eq!(at(49), Votes::default());
        assert!(at(50).hits > 0 && at(50).misses == 0);
        // The short ray is walked whole, as without a free range.
        assert!(at(5).hits > 0);
        // A free range must be positive and finite.
        assert!(RaySceneConfig { free_range: Some(0.0), ..RaySceneConfig::default() }.validate().is_err());
    }

    #[test]
    fn free_scan_votes_free_to_the_end_and_never_a_hit() {
        let geometry = VoxelGeometry::new([0.0; 3], 0.2).unwrap();
        let (mut writer, reader) = open_ray_scene(geometry, &RaySceneConfig::default(), VoteModel::default()).unwrap();
        let source = [0.1, 0.1, 0.1];
        // A hit at 1 m, then a ray with no return through it to 4 m.
        writer.insert_scan_from_source_threads(source, &[[1.1, 0.1, 0.1]], 1).unwrap();
        let stats = writer.insert_free_scan_from_source_threads(source, &[[4.1, 0.1, 0.1]], 1).unwrap();
        writer.publish().unwrap();
        assert_eq!(stats.hits_applied, 0);
        let map: HashMap<_, _> = cells(&reader).into_iter().collect();
        let at = |x: i64| map.get(&VoxelKey { x, y: 0, z: 0 }).copied().unwrap_or_default();
        // Free along the whole ray, its end included; beyond it, unknown.
        assert!(at(2).misses > 0 && at(2).hits == 0);
        assert!(at(20).misses > 0 && at(20).hits == 0);
        assert_eq!(at(21), Votes::default());
        // The voxel hit before keeps its hit, with a free vote beside it.
        assert!(at(5).hits > 0 && at(5).misses > 0, "{:?}", at(5));
        assert!(crate::live::BlockedRule::any_hit().is_blocked(at(5)));
    }

    #[test]
    fn scan_insertion_matches_per_ray_insertion() {
        let configs = [
            RaySceneConfig::default(),
            RaySceneConfig {
                range: Some(RangeFilter::new(0.5, 30.0).unwrap()),
                ..RaySceneConfig::default()
            },
            RaySceneConfig {
                max_cells_per_ray: Some(40),
                promotion_threshold: 1,
                ..RaySceneConfig::default()
            },
            RaySceneConfig {
                max_chunks: Some(1_000_000),
                ..RaySceneConfig::default()
            },
        ];
        let models = [
            VoteModel::default(),
            VoteModel::new(VoteDecay::Exponential { keep: 0.7 }).unwrap(),
            VoteModel::new(VoteDecay::CapHalving { cap_votes: 40 }).unwrap(),
        ];
        for config in &configs {
            for model in models {
                let reference = run(config, model, Path::PerRay);
                assert!(reference.0.len() > 10_000);
                for threads in [1, 3, 8] {
                    for path in scan_paths(threads) {
                        assert_eq!(run(config, model, path), reference, "{path:?}");
                    }
                }
            }
        }
    }

    // The file `live::persist` writes from each engine's map is the same bytes, but for
    // the time of saving in its header.
    #[test]
    fn every_scan_engine_saves_the_same_map() {
        use crate::live::persist::{HEADER_LEN, MapHeader, SaveOptions, read_header, save};
        let saved = |path: Path| {
            let (reader, _) = run_scene(&RaySceneConfig::default(), VoteModel::default(), path);
            let scratch = crate::test_support::Scratch::new("vmap");
            let written = save(&scratch.0, &reader, &SaveOptions::default()).unwrap();
            assert_eq!(written.voxels, cells(&reader).len() as u64);
            let header = MapHeader {
                saved_unix_ms: 0,
                ..read_header(&scratch.0).unwrap()
            };
            let bytes = std::fs::read(&scratch.0).unwrap();
            assert_eq!(bytes.len() as u64, written.bytes);
            (format!("{header:?}"), bytes[HEADER_LEN..].to_vec())
        };
        let reference = saved(Path::PerRay);
        assert!(reference.1.len() > 10_000, "{} bytes", reference.1.len());
        for threads in [1, 3, 8] {
            for path in scan_paths(threads) {
                assert!(saved(path) == reference, "{path:?}");
            }
        }
    }

    // One writer whose engine and thread count change between scans: the pool is
    // started, started again at another size, left for the scoped threads and taken up
    // again.
    #[cfg(feature = "pipefitter")]
    #[test]
    fn a_writer_can_change_its_scan_engine_between_scans() {
        let config = RaySceneConfig::default();
        let reference = run(&config, VoteModel::default(), Path::PerRay);
        let geometry = VoxelGeometry::new([0.1, -0.2, 0.05], 0.25).unwrap();
        let (mut writer, reader) = open_ray_scene(geometry, &config, VoteModel::default()).unwrap();
        let steps = [
            (ScanEngine::Pool, 3),
            (ScanEngine::Pool, 8),
            (ScanEngine::Scoped, 3),
            (ScanEngine::Pool, 1),
            (ScanEngine::Pool, 2),
        ];
        let mut stats = Vec::new();
        for ((source, hits), (engine, threads)) in scans().into_iter().zip(steps) {
            writer.set_scan_engine(engine);
            assert_eq!(writer.scan_engine(), engine);
            stats.push(
                writer
                    .insert_scan_from_source_threads(source, &hits, threads)
                    .unwrap(),
            );
            writer.publish_threads(threads).unwrap();
        }
        assert_eq!((cells(&reader), stats), reference);
    }

    // A scan longer than one batch: the pool counts the second batch from where the
    // first one ended.
    #[cfg(feature = "pipefitter")]
    #[test]
    fn the_pool_counts_a_scan_of_more_than_one_batch() {
        let mut lcg = Lcg(0xba7c4);
        let source = [0.3, -0.4, 0.2];
        let hits: Vec<[f64; 3]> = (0..SCAN_BATCH_RAYS + 4_001)
            .map(|_| {
                [
                    source[0] + lcg.range(-1.5, 1.5),
                    source[1] + lcg.range(-1.5, 1.5),
                    source[2] + lcg.range(-1.5, 1.5),
                ]
            })
            .collect();
        let scene = |engine: ScanEngine| {
            let geometry = VoxelGeometry::new([0.0; 3], 0.25).unwrap();
            let (mut writer, reader) =
                open_ray_scene(geometry, &RaySceneConfig::default(), VoteModel::default()).unwrap();
            writer.set_scan_engine(engine);
            let stats = writer
                .insert_scan_from_source_threads(source, &hits, 3)
                .unwrap();
            writer.publish_threads(3).unwrap();
            (cells(&reader), stats)
        };
        let scoped = scene(ScanEngine::Scoped);
        assert_eq!(scoped.1.accepted, hits.len() as u64);
        assert_eq!(scene(ScanEngine::Pool), scoped);

        // The pipeline sends the scan as two batches, and reports it once.
        let geometry = VoxelGeometry::new([0.0; 3], 0.25).unwrap();
        let (writer, reader) =
            open_ray_scene(geometry, &RaySceneConfig::default(), VoteModel::default()).unwrap();
        let mut pipeline = ScanPipeline::start(writer, ScanPipelineOptions::threads(3)).unwrap();
        assert_eq!(pipeline.submit(Scan::returns(source, hits)).unwrap(), 0);
        let report = pipeline.report().unwrap();
        assert_eq!(pipeline.report(), None);
        let finished = pipeline.finish();
        assert_eq!((finished.failure, finished.reports.len()), (None, 0));
        assert_eq!((cells(&reader), report.result.unwrap()), scoped);
    }

    // What a pipeline is told to do beyond scans of returns: rays without a return, a
    // scan without rays, and a publication only after every second scan.
    #[cfg(feature = "pipefitter")]
    #[test]
    fn the_pipeline_matches_the_writers_own_calls_for_every_kind_of_scan() {
        let geometry = VoxelGeometry::new([0.1, -0.2, 0.05], 0.25).unwrap();
        let config = RaySceneConfig {
            free_range: Some(6.0),
            ..RaySceneConfig::default()
        };
        // Each scan's first 400 rays are taken as rays without a return.
        let own = {
            let (mut writer, reader) =
                open_ray_scene(geometry, &config, VoteModel::default()).unwrap();
            let mut stats = Vec::new();
            for (index, (source, hits)) in scans().into_iter().enumerate() {
                let (free, hits) = hits.split_at(400);
                stats.push(writer.insert_scan_from_source_threads(source, hits, 3));
                stats.push(writer.insert_free_scan_from_source_threads(source, free, 3));
                stats.push(writer.insert_scan_from_source_threads(source, &[], 3));
                if index % 2 == 1 {
                    writer.publish_threads(3).unwrap();
                }
            }
            (cells(&reader), stats, reader.generation())
        };
        let (writer, reader) = open_ray_scene(geometry, &config, VoteModel::default()).unwrap();
        let options = ScanPipelineOptions {
            publish_every: 6,
            ..ScanPipelineOptions::threads(3)
        };
        let mut pipeline = ScanPipeline::start(writer, options).unwrap();
        let mut reports = Vec::new();
        let mut handed_over = 0;
        for (source, hits) in scans() {
            let (free, hits) = hits.split_at(400);
            for scan in [
                Scan::returns(source, hits),
                Scan::no_returns(source, free),
                Scan::returns(source, Vec::new()),
            ] {
                // Without waiting: a scan handed back is offered again after a report.
                let mut offered = scan;
                loop {
                    match pipeline.try_submit(offered) {
                        Ok(number) => {
                            assert_eq!(number, handed_over);
                            handed_over += 1;
                            break;
                        }
                        Err(SubmitError::Full(scan)) => {
                            reports.extend(pipeline.report());
                            offered = scan;
                        }
                        Err(SubmitError::Stopped(_)) => panic!("the pipeline stopped"),
                    }
                }
            }
        }
        let finished = pipeline.finish();
        assert_eq!(finished.failure, None);
        reports.extend(finished.reports);
        assert_eq!(reports.len(), 15);
        for (index, report) in reports.iter().enumerate() {
            assert_eq!(report.scan, index as u64);
            // A publication after every sixth scan: after each second source.
            assert_eq!(report.published.is_some(), index % 6 == 5, "scan {index}");
        }
        let stats: Vec<_> = reports.into_iter().map(|report| report.result).collect();
        assert_eq!((cells(&reader), stats, reader.generation()), own);
        // The writer comes back and works on.
        let mut writer = finished.writer;
        writer
            .insert_scan_from_source_threads([0.0; 3], &[[1.0, 1.0, 1.0]], 1)
            .unwrap();
        writer.publish().unwrap();
        assert!(reader.generation() > own.2);
    }

    // A vote model that panics when told to, to make a stage of the pipeline fail.
    #[cfg(feature = "pipefitter")]
    struct Fragile {
        votes: VoteModel,
        fail: std::sync::Arc<std::sync::atomic::AtomicBool>,
    }

    #[cfg(feature = "pipefitter")]
    impl RayUpdateModel for Fragile {
        type Cell = Votes;

        fn update(&mut self, cell: &mut Votes, event: RayCellContext) {
            self.votes.update(cell, event)
        }
    }

    #[cfg(feature = "pipefitter")]
    impl CountedRayModel for Fragile {
        fn apply_counts(&self, cell: &mut Votes, hits: u32, misses: u32) {
            assert!(
                !self.fail.load(std::sync::atomic::Ordering::Relaxed),
                "the model failed on purpose"
            );
            self.votes.apply_counts(cell, hits, misses)
        }
    }

    // A stage that panics stops the pipeline. The writer still comes back, with the
    // scans merged before it, and the published map is the one from before the failure.
    #[cfg(feature = "pipefitter")]
    #[test]
    fn a_pipeline_that_fails_still_hands_the_writer_back() {
        let geometry = VoxelGeometry::new([0.1, -0.2, 0.05], 0.25).unwrap();
        let config = RaySceneConfig::default();
        let all = scans();
        // The map after the first scan alone.
        let first = {
            let (mut writer, reader) =
                open_ray_scene(geometry, &config, VoteModel::default()).unwrap();
            let (source, hits) = &all[0];
            writer.insert_rays_from_source(*source, hits).unwrap();
            writer.publish().unwrap();
            cells(&reader)
        };
        let fail = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let model = Fragile {
            votes: VoteModel::default(),
            fail: std::sync::Arc::clone(&fail),
        };
        let (writer, reader) = open_ray_scene(geometry, &config, model).unwrap();
        let mut pipeline = ScanPipeline::start(writer, ScanPipelineOptions::threads(3)).unwrap();
        let mut scans = all
            .into_iter()
            .map(|(source, hits)| Scan::returns(source, hits));
        pipeline.submit(scans.next().unwrap()).unwrap();
        assert!(pipeline.report().unwrap().result.is_ok());

        fail.store(true, std::sync::atomic::Ordering::Relaxed);
        pipeline.submit(scans.next().unwrap()).unwrap();
        assert_eq!(pipeline.report(), None);
        let refused = scans.next().unwrap();
        let ends = std::sync::Arc::clone(&refused.ends);
        match pipeline.submit(refused) {
            Err(SubmitError::Stopped(back)) => assert!(std::sync::Arc::ptr_eq(&back.ends, &ends)),
            other => panic!("{other:?}"),
        }
        let finished = pipeline.finish();
        let failure = finished.failure.expect("the pipeline failed");
        assert!(failure.contains("merge"), "{failure}");
        assert!(finished.reports.is_empty());
        assert!(finished.writer.observed_cells() >= first.len() as u64);
        assert_eq!(cells(&reader), first);
    }

    // A pool that cannot start does not stop the scan: scoped threads count it, the
    // failure is counted, and the next scan starts the pool.
    #[cfg(feature = "pipefitter")]
    #[test]
    fn a_pool_that_cannot_start_leaves_the_scan_to_scoped_threads() {
        use crate::live::scan_pool::REFUSE_NEXT_START;
        let config = RaySceneConfig::default();
        let reference = run(&config, VoteModel::default(), Path::PerRay);
        let geometry = VoxelGeometry::new([0.1, -0.2, 0.05], 0.25).unwrap();
        let (mut writer, reader) = open_ray_scene(geometry, &config, VoteModel::default()).unwrap();
        writer.set_scan_engine(ScanEngine::Pool);
        let mut stats = Vec::new();
        for (index, (source, hits)) in scans().into_iter().enumerate() {
            // The first and the fourth scan find the pool unable to start.
            let refused = index == 0 || index == 3;
            // From the fourth scan the thread count changes, so the pool starts again.
            REFUSE_NEXT_START.set(refused);
            let threads = if index < 3 { 3 } else { 4 };
            stats.push(
                writer
                    .insert_scan_from_source_threads(source, &hits, threads)
                    .unwrap(),
            );
            writer.publish_threads(threads).unwrap();
            assert!(
                !REFUSE_NEXT_START.get(),
                "scan {index} did not try to start the pool"
            );
            assert_eq!(writer.scan_pool.is_some(), !refused, "scan {index}");
        }
        assert_eq!(writer.scan_pool_failures(), (2, Some("refused by a test")));
        assert_eq!((cells(&reader), stats), reference);
    }

    // A pipeline that cannot start hands the writer back, untouched and usable.
    #[cfg(feature = "pipefitter")]
    #[test]
    fn a_pipeline_that_cannot_start_hands_the_writer_back() {
        use crate::live::scan_pool::REFUSE_NEXT_START;
        let config = RaySceneConfig::default();
        let reference = run(&config, VoteModel::default(), Path::PerRay);
        let geometry = VoxelGeometry::new([0.1, -0.2, 0.05], 0.25).unwrap();
        let (writer, reader) = open_ray_scene(geometry, &config, VoteModel::default()).unwrap();
        REFUSE_NEXT_START.set(true);
        let Err(failed) = ScanPipeline::start(writer, ScanPipelineOptions::threads(3)) else {
            panic!("the pipeline started although it was refused");
        };
        assert_eq!(failed.reason, "refused by a test");
        // Starting again works, and the map is the one every other path gives.
        let mut pipeline =
            ScanPipeline::start(failed.writer, ScanPipelineOptions::threads(3)).unwrap();
        for (source, hits) in scans() {
            pipeline.submit(Scan::returns(source, hits)).unwrap();
        }
        let finished = pipeline.finish();
        assert_eq!(finished.failure, None);
        let stats: Vec<_> = finished
            .reports
            .into_iter()
            .map(|report| report.result.unwrap())
            .collect();
        assert_eq!((cells(&reader), stats), reference);
    }

    // A pipeline that may hold no scan hands every scan back, the same one.
    #[cfg(feature = "pipefitter")]
    #[test]
    fn a_full_pipeline_hands_the_scan_back() {
        let geometry = VoxelGeometry::new([0.0; 3], 0.25).unwrap();
        let (writer, reader) =
            open_ray_scene(geometry, &RaySceneConfig::default(), VoteModel::default()).unwrap();
        let options = ScanPipelineOptions {
            max_in_flight: 0,
            ..ScanPipelineOptions::threads(2)
        };
        let mut pipeline = ScanPipeline::start(writer, options).unwrap();
        let scan = Scan::returns([0.0; 3], vec![[1.0, 2.0, 3.0]]);
        let ends = std::sync::Arc::clone(&scan.ends);
        match pipeline.try_submit(scan) {
            Err(SubmitError::Full(back)) => assert!(std::sync::Arc::ptr_eq(&back.ends, &ends)),
            other => panic!("{other:?}"),
        }
        assert_eq!((pipeline.refused(), pipeline.in_flight()), (1, 0));
        assert_eq!(pipeline.try_report(), None);
        let finished = pipeline.finish();
        assert_eq!((finished.failure, finished.reports.len()), (None, 0));
        assert_eq!(finished.writer.observed_cells(), 0);
        assert!(cells(&reader).is_empty());
    }

    #[test]
    fn far_ray_uses_the_spill_map() {
        let geometry = VoxelGeometry::new([0.0; 3], 0.25).unwrap();
        let mut scan = ScanAccumulator::<16>::new();
        scan.reset_box(&geometry, [0.0; 3], &[[900.0, 900.0, 900.0]]);
        assert!(scan.table.is_empty());
        scan.reset_box(&geometry, [0.0; 3], &[[20.0, -20.0, 5.0]]);
        assert!(!scan.table.is_empty());
    }

    #[test]
    fn counted_votes_equal_single_updates_below_the_halving_point() {
        let mut lcg = Lcg(0xc0ffee);
        let decayed = VoteModel::new(VoteDecay::Exponential { keep: 0.5 }).unwrap();
        for mut model in [VoteModel::default(), decayed] {
            for case in 0..2000 {
                let hits = (lcg.unit() * 3000.0) as u32;
                let misses = (lcg.unit() * 3000.0) as u32;
                // Every fifth start is past the halving point, which the first update halves.
                let top = if case % 5 == 0 {
                    1u32 << 30
                } else {
                    (1 << 30) - 3001 * Votes::UNIT
                };
                let start = Votes {
                    hits: (lcg.unit() * f64::from(top)) as u32
                        + if case % 5 == 0 { top } else { 0 },
                    misses: (lcg.unit() * f64::from(top)) as u32,
                };
                let mut counted = start;
                model.apply_counts(&mut counted, hits, misses);
                let mut single = start;
                let event = |role| RayCellContext {
                    key: VoxelKey { x: 0, y: 0, z: 0 },
                    role,
                    ray_length_m: None,
                    t_enter: 0.0,
                    t_exit: 1.0,
                };
                for _ in 0..misses {
                    model.update(&mut single, event(RayCellRole::Free));
                }
                for _ in 0..hits {
                    model.update(&mut single, event(RayCellRole::Hit));
                }
                if hits + misses > 0 {
                    assert_eq!(counted, single, "case {case}");
                }
            }
        }
    }
}
