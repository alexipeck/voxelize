use std::path::{Path, PathBuf};
use std::sync::mpsc::{self, Receiver, SyncSender};
use std::thread::JoinHandle;

use las::{Header, Point, Writer};

use crate::cancel::CancellationToken;
use crate::classification::ClassificationFilter;
use crate::voxel_grid::{BOUNDED_QUEUE_CAPACITY, CHUNK_SIZE, VoxelGrid};
use crate::voxel_point_to_las_point;
use crate::{Result, VoxelizeError};

const DRAIN_CANCEL_CHECK_INTERVAL: usize = 4096;

struct PipelineChannels {
    a_tx: SyncSender<Vec<Point>>,
    a_rx: Receiver<Vec<Point>>,
    b_tx: mpsc::Sender<Vec<Point>>,
    b_rx: Receiver<Vec<Point>>,
}

fn create_channels() -> PipelineChannels {
    let (a_tx, a_rx) = mpsc::sync_channel(BOUNDED_QUEUE_CAPACITY);
    let (b_tx, b_rx) = mpsc::channel();
    PipelineChannels {
        a_tx,
        a_rx,
        b_tx,
        b_rx,
    }
}

pub(crate) fn is_cancelled(cancel: &Option<CancellationToken>) -> bool {
    cancel.as_ref().is_some_and(|t| t.is_cancelled())
}

#[allow(clippy::too_many_arguments)]
pub fn run_pipeline(
    input: &Path,
    output: PathBuf,
    header: Header,
    origin: [f64; 3],
    dimensions: [f64; 3],
    voxel_size: f64,
    classification_filter: ClassificationFilter,
    counts_as_intensity: bool,
    cancel: Option<CancellationToken>,
) -> (JoinHandle<Result<()>>, JoinHandle<Result<()>>) {
    let input = input.to_path_buf();
    let channels = create_channels();

    let producer_cancel = cancel.clone();
    let producer = std::thread::spawn(move || {
        run_producer(&input, channels.a_tx, channels.b_rx, producer_cancel)
    });

    let consumer_cancel = cancel;
    let consumer = std::thread::spawn(move || {
        run_consumer(
            channels.a_rx,
            channels.b_tx,
            output,
            header,
            origin,
            dimensions,
            voxel_size,
            classification_filter,
            counts_as_intensity,
            consumer_cancel,
        )
    });

    (producer, consumer)
}

fn run_producer(
    input: &Path,
    a_tx: SyncSender<Vec<Point>>,
    b_rx: Receiver<Vec<Point>>,
    cancel: Option<CancellationToken>,
) -> Result<()> {
    let mut reader = las::Reader::from_path(input)?;
    let mut chunk = las::PointDataBuilder::new()
        .for_header(reader.header())
        .build();

    loop {
        if is_cancelled(&cancel) {
            drop(a_tx);
            while b_rx.recv().is_ok() {}
            return Err(VoxelizeError::Cancelled);
        }

        let mut buffer = match b_rx.try_recv() {
            Ok(mut buf) => {
                buf.clear();
                buf
            }
            Err(std::sync::mpsc::TryRecvError::Empty) => Vec::with_capacity(CHUNK_SIZE),
            Err(std::sync::mpsc::TryRecvError::Disconnected) => Vec::with_capacity(CHUNK_SIZE),
        };

        reader.fill_points(CHUNK_SIZE as u64, &mut chunk)?;
        for point in chunk.points() {
            buffer.push(point?);
        }

        if buffer.is_empty() {
            break;
        }

        let done = buffer.len() < CHUNK_SIZE;
        a_tx.send(buffer)
            .map_err(|_| VoxelizeError::ConsumerDropped)?;
        if done {
            break;
        }
    }

    drop(a_tx);
    while b_rx.recv().is_ok() {}

    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn run_consumer(
    a_rx: Receiver<Vec<Point>>,
    b_tx: mpsc::Sender<Vec<Point>>,
    output: PathBuf,
    header: Header,
    origin: [f64; 3],
    dimensions: [f64; 3],
    voxel_size: f64,
    classification_filter: ClassificationFilter,
    counts_as_intensity: bool,
    cancel: Option<CancellationToken>,
) -> Result<()> {
    let grid = fill_grid(
        a_rx,
        b_tx,
        origin,
        dimensions,
        voxel_size,
        classification_filter,
        counts_as_intensity,
        &cancel,
    )?;
    write_grid(grid, &output, header, counts_as_intensity, &cancel)
}

/// The consumer's first half: every point the producer sends goes into the grid, in the
/// order sent, and its buffer goes back to the producer.
#[allow(clippy::too_many_arguments)]
fn fill_grid(
    a_rx: Receiver<Vec<Point>>,
    b_tx: mpsc::Sender<Vec<Point>>,
    origin: [f64; 3],
    dimensions: [f64; 3],
    voxel_size: f64,
    classification_filter: ClassificationFilter,
    counts_as_intensity: bool,
    cancel: &Option<CancellationToken>,
) -> Result<VoxelGrid> {
    let mut grid = VoxelGrid::new(origin, dimensions, voxel_size, counts_as_intensity)?;

    while let Ok(buffer) = a_rx.recv() {
        if is_cancelled(cancel) {
            drop(b_tx);
            return Err(VoxelizeError::Cancelled);
        }

        for point in &buffer {
            if classification_filter.allows(point.classification) {
                grid.insert(point.x, point.y, point.z);
            }
        }
        b_tx.send(buffer)
            .map_err(|_| VoxelizeError::BufferPoolSendFailed)?;
    }

    drop(b_tx);
    Ok(grid)
}

/// The second half of the file run, the same for every engine: walks the grid and writes
/// one point per voxel. A cancelled run leaves no output file.
pub(crate) fn write_grid(
    grid: VoxelGrid,
    output: &Path,
    header: Header,
    counts_as_intensity: bool,
    cancel: &Option<CancellationToken>,
) -> Result<()> {
    if is_cancelled(cancel) {
        return Err(VoxelizeError::Cancelled);
    }

    let point_format = *header.point_format();
    let mut writer = Writer::from_path(output, header)?;
    let mut emitted = 0usize;
    let drain_result = grid.drain(|voxel_point| {
        emitted += 1;
        if emitted.is_multiple_of(DRAIN_CANCEL_CHECK_INTERVAL) && is_cancelled(cancel) {
            return Err(VoxelizeError::Cancelled);
        }
        let point = voxel_point_to_las_point(&voxel_point, &point_format, counts_as_intensity);
        writer.write_point(point).map_err(VoxelizeError::from)
    });

    if matches!(drain_result, Err(VoxelizeError::Cancelled)) {
        drop(writer);
        let _ = std::fs::remove_file(output);
        return Err(VoxelizeError::Cancelled);
    }

    drain_result?;
    writer.close()?;
    Ok(())
}

/// The grid the hand-made threads build for `input`, without writing it: the producer on
/// a thread of its own as in `run_pipeline`, the consumer's first half on this one. For
/// tests that compare engines.
#[cfg(test)]
pub(crate) fn build_grid_threads(
    input: &Path,
    origin: [f64; 3],
    dimensions: [f64; 3],
    voxel_size: f64,
    classification_filter: ClassificationFilter,
    counts_as_intensity: bool,
) -> Result<VoxelGrid> {
    let input = input.to_path_buf();
    let channels = create_channels();
    let producer =
        std::thread::spawn(move || run_producer(&input, channels.a_tx, channels.b_rx, None));
    let grid = fill_grid(
        channels.a_rx,
        channels.b_tx,
        origin,
        dimensions,
        voxel_size,
        classification_filter,
        counts_as_intensity,
        &None,
    );
    crate::error::join_producer(producer)?;
    grid
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::write_cloud;

    // The output file's order differs between runs, but only in the order of the grid's
    // top-level blocks: read out in sorted block order, two runs give the same list.
    #[test]
    fn two_runs_of_the_hand_made_engine_build_the_same_grid() {
        let cloud = write_cloud("laz", 1, 90_000, 11);
        let header = las::Reader::from_path(&cloud.0).unwrap().header().clone();
        let bounds = header.bounds();
        let origin = [bounds.min.x, bounds.min.y, bounds.min.z];
        let dimensions = [
            bounds.max.x - bounds.min.x,
            bounds.max.y - bounds.min.y,
            bounds.max.z - bounds.min.z,
        ];
        for counts in [false, true] {
            let build = || {
                build_grid_threads(
                    &cloud.0,
                    origin,
                    dimensions,
                    0.1,
                    ClassificationFilter::all(),
                    counts,
                )
                .unwrap()
                .drain_sorted()
            };
            let first = build();
            assert!(first.len() > 1_000);
            assert!(first == build(), "counts {counts}");
        }
    }
}
