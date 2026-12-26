//! The file run on a Pipefitter pipeline (feature `pipefitter`).
//!
//! A thread of ours reads the file in blocks of raw records. A `decode` stage turns each
//! block into the coordinates that pass the classification filter, on as many workers as
//! Pipefitter gives it. The blocks come back in file order to the calling thread, which
//! puts the points into the grid. The grid therefore sees the points in the same order as
//! with the hand-made threads, and is the same grid.

use std::path::Path;
use std::time::{Duration, Instant};

use las::{PointData, PointDataBuilder};
use pipefitter::{Feed, PipefitterError, describe};

use crate::cancel::CancellationToken;
use crate::classification::ClassificationFilter;
use crate::pipeline::is_cancelled;
use crate::voxel_grid::VoxelGrid;
use crate::{Result, VoxelizeError};

/// Points read from the file per block. A block is one item of work for the pipeline, so
/// it has to be worth the hand-over: at 8,192 points a block is some hundreds of
/// microseconds of decoding.
const BLOCK_POINTS: usize = 8_192;

/// The most the blocks inside the pipeline may weigh together: their raw records plus the
/// coordinates decoded from them. This is what holds the reader to the pipeline's pace.
const IN_FLIGHT_BYTES: u64 = 16 << 20;

/// Where the threads of one file run spent their time, for the report printed when the
/// environment variable `VOXELIZE_REPORT` is set.
#[derive(Default)]
struct ReaderTimes {
    blocks: u64,
    points: u64,
    reading: Duration,
    sending: Duration,
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn build_grid(
    input: &Path,
    origin: [f64; 3],
    dimensions: [f64; 3],
    voxel_size: f64,
    classification_filter: ClassificationFilter,
    counts_as_intensity: bool,
    cancel: &Option<CancellationToken>,
) -> Result<VoxelGrid> {
    let mut grid = VoxelGrid::new(origin, dimensions, voxel_size, counts_as_intensity)?;
    let (feed, outputs, run) = describe::<PointData, VoxelizeError>()
        .map("decode", move |block: PointData| {
            decode(&block, classification_filter)
        })
        .ordered()
        .in_flight_bytes(IN_FLIGHT_BYTES, |block: &PointData| {
            (block.raw_bytes().len() + block.len() * size_of::<[f64; 3]>()) as u64
        })
        .start()
        .map_err(pipeline_error)?;

    let reader = {
        let input = input.to_path_buf();
        let cancel = cancel.clone();
        std::thread::Builder::new()
            .name("voxelize-read".to_string())
            .spawn(move || read_blocks(&input, feed, &cancel))
            .map_err(|error| VoxelizeError::Pipeline(format!("reader thread: {error}")))?
    };

    let report = std::env::var_os("VOXELIZE_REPORT").is_some();
    let started = Instant::now();
    let mut inserting = Duration::ZERO;
    let mut most_workers = 0;
    let mut blocks = 0u64;
    for coordinates in outputs {
        if is_cancelled(cancel) {
            run.abort();
            break;
        }
        let began = Instant::now();
        for [x, y, z] in coordinates {
            grid.insert(x, y, z);
        }
        inserting += began.elapsed();
        blocks += 1;
        if report && blocks.is_multiple_of(64) {
            let workers = run
                .telemetry()
                .node("decode")
                .map_or(0, |n| n.active_threads);
            most_workers = most_workers.max(workers);
        }
    }
    let waiting = started.elapsed().saturating_sub(inserting);

    let read = reader.join().map_err(|_| VoxelizeError::ProducerPanicked)?;
    let decode_time = report
        .then(|| run.telemetry().node("decode").map(|node| node.time.clone()))
        .flatten();
    let finished = run.finish();
    if is_cancelled(cancel) {
        return Err(VoxelizeError::Cancelled);
    }
    let times = read?;
    finished.map_err(pipeline_error)?;

    if report {
        eprintln!(
            "pipefitter file run: {} points in {} blocks, {:.2} s",
            times.points,
            times.blocks,
            started.elapsed().as_secs_f64()
        );
        eprintln!(
            "  reader thread: reading {:.2} s, held back by the pipeline {:.2} s",
            times.reading.as_secs_f64(),
            times.sending.as_secs_f64()
        );
        if let Some(time) = decode_time {
            eprintln!(
                "  decode stage: computing {:.2} s, waiting for input {:.2} s, blocked on output {:.2} s, at most {} workers seen",
                time.computing.as_secs_f64(),
                time.waiting_for_input.as_secs_f64(),
                time.blocked_on_output.as_secs_f64(),
                most_workers
            );
        }
        eprintln!(
            "  grid thread: inserting {:.2} s, waiting for blocks {:.2} s",
            inserting.as_secs_f64(),
            waiting.as_secs_f64()
        );
    }
    Ok(grid)
}

/// The reader thread: hands the file to the pipeline block by block, in file order.
/// `send` waits while the pipeline is full. It ends when the file does, when the run has
/// stopped (a failed send), or when the run is cancelled.
fn read_blocks(
    input: &Path,
    mut feed: Feed<PointData>,
    cancel: &Option<CancellationToken>,
) -> Result<ReaderTimes> {
    let mut times = ReaderTimes::default();
    let mut reader = las::Reader::from_path(input)?;
    loop {
        if is_cancelled(cancel) {
            return Err(VoxelizeError::Cancelled);
        }
        let began = Instant::now();
        let mut block = PointDataBuilder::new().for_header(reader.header()).build();
        reader.fill_points(BLOCK_POINTS as u64, &mut block)?;
        let read = Instant::now();
        times.reading += read - began;
        let points = block.len();
        if points == 0 {
            break;
        }
        if feed.send(block).is_err() {
            break;
        }
        times.sending += read.elapsed();
        times.blocks += 1;
        times.points += points as u64;
        if points < BLOCK_POINTS {
            break;
        }
    }
    Ok(times)
}

/// One block of raw records to the coordinates of its points that pass the filter, in
/// record order. Every record is decoded, as the hand-made producer does, so a record
/// that cannot be decoded fails the run whatever its class.
fn decode(block: &PointData, classification_filter: ClassificationFilter) -> Result<Vec<[f64; 3]>> {
    let mut coordinates = Vec::with_capacity(block.len());
    for point in block.points() {
        let point = point?;
        if classification_filter.allows(point.classification) {
            coordinates.push([point.x, point.y, point.z]);
        }
    }
    Ok(coordinates)
}

/// A stage's own error comes back as it was; anything Pipefitter itself reports (an
/// invalid graph, a panic in a stage) becomes `VoxelizeError::Pipeline`.
fn pipeline_error(error: PipefitterError<VoxelizeError>) -> VoxelizeError {
    match error.into_user_error() {
        Ok(error) => error,
        Err(other) => VoxelizeError::Pipeline(other.to_string()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pipeline::build_grid_threads;
    use crate::test_support::write_cloud;

    /// Both engines' grids for one file and one setting, each read out in sorted block order.
    fn grids(
        input: &Path,
        voxel_size: f64,
        filter: ClassificationFilter,
        counts: bool,
    ) -> [Vec<(u64, u64, u64, u16)>; 2] {
        let header = las::Reader::from_path(input).unwrap().header().clone();
        let bounds = header.bounds();
        let origin = [bounds.min.x, bounds.min.y, bounds.min.z];
        let dimensions = [
            bounds.max.x - bounds.min.x,
            bounds.max.y - bounds.min.y,
            bounds.max.z - bounds.min.z,
        ];
        let threads =
            build_grid_threads(input, origin, dimensions, voxel_size, filter, counts).unwrap();
        let pipefitter =
            build_grid(input, origin, dimensions, voxel_size, filter, counts, &None).unwrap();
        [threads.drain_sorted(), pipefitter.drain_sorted()]
    }

    fn assert_same_grid(
        input: &Path,
        voxel_size: f64,
        filter: ClassificationFilter,
        counts: bool,
    ) -> usize {
        let [threads, pipefitter] = grids(input, voxel_size, filter, counts);
        assert_eq!(threads.len(), pipefitter.len(), "voxel count");
        if let Some(index) = (0..threads.len()).find(|&i| threads[i] != pipefitter[i]) {
            panic!(
                "voxel {index} of {} differs: threads {:?}, pipefitter {:?}",
                threads.len(),
                threads[index],
                pipefitter[index]
            );
        }
        threads.len()
    }

    // The point counts sit on both sides of the block sizes of both engines (64 and
    // 8,192), and one file is empty.
    #[test]
    fn both_engines_build_the_same_grid() {
        let ground = ClassificationFilter::from_codes(&[2, 6]).unwrap();
        for (extension, format, points) in [
            ("las", 0, 0),
            ("las", 0, 63),
            ("las", 1, 8_192),
            ("las", 3, 8_193),
            ("las", 6, 100_000),
            ("laz", 1, 70_001),
            ("laz", 6, 120_000),
        ] {
            let cloud = write_cloud(extension, format, points, 0x5eed + points as u64);
            for voxel_size in [0.05, 0.25, 2.0] {
                for counts in [false, true] {
                    for filter in [ClassificationFilter::all(), ground] {
                        let voxels = assert_same_grid(&cloud.0, voxel_size, filter, counts);
                        assert!(voxels <= points);
                        assert_eq!(voxels == 0, points == 0, "{extension} {format} {points}");
                    }
                }
            }
        }
    }

    // A real file, when one is named: `VOXELAZ_TEST_CLOUD=/path/to/cloud.laz`, and
    // optionally `VOXELAZ_TEST_VOXEL=0.05`.
    #[test]
    fn both_engines_build_the_same_grid_from_a_named_file() {
        let Some(path) = std::env::var_os("VOXELAZ_TEST_CLOUD") else {
            return;
        };
        let voxel_size = std::env::var("VOXELAZ_TEST_VOXEL")
            .ok()
            .and_then(|text| text.parse().ok())
            .unwrap_or(0.05);
        for counts in [false, true] {
            let voxels = assert_same_grid(
                Path::new(&path),
                voxel_size,
                ClassificationFilter::all(),
                counts,
            );
            println!("{voxels} voxels identical, counts {counts}");
        }
    }

    #[test]
    fn a_cancelled_run_stops_and_reports_it() {
        let cloud = write_cloud("las", 1, 50_000, 7);
        let cancel = CancellationToken::new();
        cancel.cancel();
        let result = build_grid(
            &cloud.0,
            [1000.0, -250.0, 12.0],
            [60.0, 45.0, 20.0],
            0.25,
            ClassificationFilter::all(),
            false,
            &Some(cancel),
        );
        assert!(matches!(result, Err(VoxelizeError::Cancelled)));
    }

    #[test]
    fn a_missing_file_is_the_readers_error() {
        let result = build_grid(
            Path::new("/nonexistent/voxelaz/cloud.las"),
            [0.0; 3],
            [1.0; 3],
            0.25,
            ClassificationFilter::all(),
            false,
            &None,
        );
        assert!(matches!(result, Err(VoxelizeError::Las(_))));
    }
}
