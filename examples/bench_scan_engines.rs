//! Times the live scene's scan path on one engine: the time per scan and its spread.
//!
//!     cargo run --release --features pipefitter --example bench_scan_engines -- \
//!         --engine pool --threads 4 --scans 300 --csv scans.csv
//!
//! The scans are the synthetic warehouse of `bench_scan`, cast before the clock starts
//! from a sensor that stands still at each pose, so that a scan has one source. Each
//! scan is inserted with `insert_scan_from_source_threads` (`insert_scan_shared` for
//! `pool-shared`) and then published, as a flight does it.
//!
//! `--rays N` keeps N rays of each scan, spread evenly. With as few rays as threads a
//! scan is nearly all hand-over, so the count time is what the engine itself costs:
//! making the threads for `scoped`, a round trip through the standing pool for `pool`.
//!
//! `--engine pipeline` hands each scan to a `ScanPipeline` instead, which counts, merges
//! and publishes on its own threads while the caller makes the next scan. For it the
//! count time is summed over the workers, and there is no insert time.
//!
//! Two figures compare all engines. *In the map after* is the time from the moment a
//! scan is ready (made, and with `--pace-hz` also due) until it is merged and
//! published. *End to end* is the wall time of the whole run a scan, the making of the
//! scans included. With `--pace-hz` scans are handed over at that rate and no faster.
//!
//! One process times one engine, so that its peak memory is that engine's.
//! `scripts/bench_live.py` runs the engines in turn. The digest printed at the end is of
//! the final map and must be the same for every engine.

#[path = "bench_scan/scene.rs"]
mod scene;

use std::io::Write;
use std::sync::Arc;
use std::time::Instant;

use clap::{Parser, ValueEnum};
use voxelaz::live::{
    RaySceneConfig, RaySceneWriter, SceneReader, VoteModel, Votes, VoxelGeometry, open_ray_scene,
};
#[cfg(feature = "pipefitter")]
use voxelaz::live::{Scan, ScanEngine, ScanPipeline, ScanPipelineOptions};

#[derive(Clone, Copy, Debug, PartialEq, Eq, ValueEnum)]
enum Engine {
    /// Scoped threads made for each scan: the code as it was.
    Scoped,
    /// The standing Pipefitter pool, the hits lent as a slice and copied once.
    Pool,
    /// The standing Pipefitter pool, the hits handed over in an `Arc`.
    PoolShared,
    /// A `ScanPipeline`: count, merge and publish off the calling thread.
    Pipeline,
}

#[derive(Parser, Debug)]
#[command(about = "Time per scan of the live scene's scan path on one engine")]
struct Args {
    #[arg(long, value_enum, default_value_t = Engine::Scoped)]
    engine: Engine,
    /// Threads for counting, merging and publishing.
    #[arg(long, default_value_t = 4)]
    threads: usize,
    /// Scans to insert.
    #[arg(long, default_value_t = 300)]
    scans: usize,
    /// Scans at the start left out of the figures: the pool starts and the map's first
    /// chunks are made in them.
    #[arg(long, default_value_t = 20)]
    warm_up: usize,
    /// Voxel edge length in metres.
    #[arg(long, default_value_t = 0.2)]
    voxel: f64,
    /// Returns per second the synthetic sensor delivers.
    #[arg(long, default_value_t = 2.3e6)]
    rate: f64,
    #[arg(long, default_value_t = 10.0)]
    scan_hz: f64,
    /// Sensor range in metres.
    #[arg(long, default_value_t = 40.0)]
    max_range: f64,
    /// Sensor speed along the corridor in m/s.
    #[arg(long, default_value_t = 4.0)]
    speed: f64,
    /// Keep this many rays of each scan, spread evenly; 0 keeps all.
    #[arg(long, default_value_t = 0)]
    rays: usize,
    /// Hand scans over at this rate and no faster; 0 hands each over as soon as it is made.
    #[arg(long, default_value_t = 0.0)]
    pace_hz: f64,
    /// For `--engine pipeline`: scans it holds before the caller waits.
    #[arg(long, default_value_t = 2)]
    in_flight: usize,
    /// Write one row per scan here.
    #[arg(long)]
    csv: Option<std::path::PathBuf>,
    #[arg(long, default_value_t = 7)]
    seed: u64,
}

/// One scan's hits, held the way its engine takes them.
enum Hits {
    Lent(Vec<[f64; 3]>),
    Shared(Arc<[[f64; 3]]>),
}

impl Hits {
    fn len(&self) -> usize {
        match self {
            Hits::Lent(hits) => hits.len(),
            Hits::Shared(hits) => hits.len(),
        }
    }
}

#[derive(Clone, Copy, Default)]
struct Row {
    rays: usize,
    make_ns: u64,
    count_ns: u64,
    merge_ns: u64,
    insert_ns: u64,
    publish_ns: u64,
    // From the scan being ready until it is merged and published.
    ready_to_map_ns: u64,
    late: bool,
}

/// What the scans go into.
enum Sink {
    Writer(Box<RaySceneWriter<VoteModel>>),
    #[cfg(feature = "pipefitter")]
    Pipeline(Box<ScanPipeline<VoteModel>>),
}

fn nanos(from: Instant, to: Instant) -> u64 {
    to.saturating_duration_since(from).as_nanos() as u64
}

fn main() {
    let args = Args::parse();
    if args.threads == 0 || args.scans <= args.warm_up {
        eprintln!("--threads must be at least 1 and --scans more than --warm-up");
        std::process::exit(2);
    }
    if cfg!(not(feature = "pipefitter")) && args.engine != Engine::Scoped {
        eprintln!("this build has only --engine scoped: build with --features pipefitter");
        std::process::exit(2);
    }

    // One stretch of corridor, cast once and replayed shifted along x.
    let world = scene::Warehouse::new(args.seed);
    let lidar = scene::Lidar::for_rate(args.rate, args.scan_hz, args.max_range);
    let step_m = (args.speed / args.scan_hz).max(1e-3);
    let per_period = ((scene::PERIOD_M / step_m).round() as usize).max(1);
    let period = scene::cast_period(
        &world,
        &lidar,
        per_period,
        [0.0; 3],
        1.0 / args.scan_hz,
        args.seed,
    );

    let geometry = VoxelGeometry::new([0.0; 3], args.voxel).expect("voxel size");
    #[cfg_attr(not(feature = "pipefitter"), allow(unused_mut))]
    let (mut writer, reader) =
        open_ray_scene(geometry, &RaySceneConfig::default(), VoteModel::default()).expect("scene");
    let mut sink = match args.engine {
        #[cfg(feature = "pipefitter")]
        Engine::Pipeline => {
            let options = ScanPipelineOptions {
                max_in_flight: args.in_flight,
                ..ScanPipelineOptions::threads(args.threads)
            };
            Sink::Pipeline(Box::new(
                ScanPipeline::start(writer, options).expect("pipeline"),
            ))
        }
        #[cfg(feature = "pipefitter")]
        Engine::Pool | Engine::PoolShared => {
            writer.set_scan_engine(ScanEngine::Pool);
            Sink::Writer(Box::new(writer))
        }
        _ => Sink::Writer(Box::new(writer)),
    };

    let mut rows = vec![Row::default(); args.scans];
    let started = Instant::now();
    for (index, row) in rows.iter_mut().enumerate() {
        // Making the scan is the caller's work on every engine.
        let making = Instant::now();
        let scan = &period[index % per_period];
        let shift = (index / per_period) as f64 * scene::PERIOD_M;
        let source = [scan.pose[0] + shift, scan.pose[1], scan.pose[2]];
        let keep = match args.rays {
            0 => scan.offsets.len(),
            rays => rays.min(scan.offsets.len()),
        };
        let stride = (scan.offsets.len() / keep.max(1)).max(1);
        let points = scan
            .offsets
            .iter()
            .step_by(stride)
            .take(keep)
            .map(|offset| {
                [
                    source[0] + f64::from(offset[0]),
                    source[1] + f64::from(offset[1]),
                    source[2] + f64::from(offset[2]),
                ]
            });
        let hits = match args.engine {
            Engine::PoolShared | Engine::Pipeline => Hits::Shared(points.collect()),
            _ => Hits::Lent(points.collect()),
        };
        row.rays = hits.len();
        let mut ready = Instant::now();
        row.make_ns = nanos(making, ready);
        if args.pace_hz > 0.0 {
            let due = started + std::time::Duration::from_secs_f64(index as f64 / args.pace_hz);
            row.late = ready > due + std::time::Duration::from_millis(1);
            std::thread::sleep(due.saturating_duration_since(ready));
            ready = ready.max(due);
        }

        match &mut sink {
            Sink::Writer(writer) => {
                let inserting = Instant::now();
                let stats = match &hits {
                    Hits::Lent(hits) => {
                        writer.insert_scan_from_source_threads(source, hits, args.threads)
                    }
                    #[cfg(feature = "pipefitter")]
                    Hits::Shared(hits) => writer.insert_scan_shared(source, hits, args.threads),
                    #[cfg(not(feature = "pipefitter"))]
                    Hits::Shared(_) => unreachable!("no pool in this build"),
                }
                .expect("scan");
                let publishing = Instant::now();
                writer.publish_threads(args.threads).expect("publish");
                let done = Instant::now();
                assert_eq!(stats.input, hits.len() as u64);
                let timing = writer.scan_timing();
                row.count_ns = timing.count_ns;
                row.merge_ns = timing.merge_ns;
                row.insert_ns = nanos(inserting, publishing);
                row.publish_ns = nanos(publishing, done);
                row.ready_to_map_ns = nanos(ready, done);
            }
            #[cfg(feature = "pipefitter")]
            Sink::Pipeline(pipeline) => {
                let Hits::Shared(hits) = hits else {
                    unreachable!("the pipeline takes shared hits")
                };
                // Waits while the pipeline holds `--in-flight` scans. The wait counts.
                pipeline.submit(Scan::returns(source, hits)).expect("scan");
                row.ready_to_map_ns = nanos(ready, Instant::now());
            }
        }
    }
    // The pipeline works the scans it still holds, then hands its writer back.
    #[cfg_attr(
        not(feature = "pipefitter"),
        allow(clippy::infallible_destructuring_match)
    )]
    let writer = match sink {
        Sink::Writer(writer) => writer,
        #[cfg(feature = "pipefitter")]
        Sink::Pipeline(pipeline) => {
            let finished = pipeline.finish();
            assert_eq!(finished.failure, None);
            assert_eq!(finished.reports.len(), rows.len());
            for (row, report) in rows.iter_mut().zip(finished.reports) {
                assert_eq!(report.result.expect("scan").input, row.rays as u64);
                row.count_ns = report.count_ns;
                row.merge_ns = report.merge_ns;
                row.publish_ns = report.publish_ns;
                row.ready_to_map_ns += report.latency_ns;
            }
            Box::new(finished.writer)
        }
    };
    let wall_s = started.elapsed().as_secs_f64();

    if let Some(path) = &args.csv {
        let mut file = std::io::BufWriter::new(std::fs::File::create(path).expect("csv file"));
        writeln!(
            file,
            "scan,rays,make_ns,count_ns,merge_ns,insert_ns,publish_ns,ready_to_map_ns,late"
        )
        .unwrap();
        for (index, row) in rows.iter().enumerate() {
            writeln!(
                file,
                "{index},{},{},{},{},{},{},{},{}",
                row.rays,
                row.make_ns,
                row.count_ns,
                row.merge_ns,
                row.insert_ns,
                row.publish_ns,
                row.ready_to_map_ns,
                u8::from(row.late)
            )
            .unwrap();
        }
        file.flush().unwrap();
    }

    let timed = &rows[args.warm_up..];
    let rays: usize = timed.iter().map(|row| row.rays).sum();
    println!(
        "engine {:?}, {} threads, {} scans timed after {} to warm up, {} rays a scan, voxel {} m, {}",
        args.engine,
        args.threads,
        timed.len(),
        args.warm_up,
        rays / timed.len(),
        args.voxel,
        if args.pace_hz > 0.0 {
            format!("handed over at {} Hz", args.pace_hz)
        } else {
            "handed over as fast as they are made".to_string()
        }
    );
    println!("part                 median      p95      p99     most   (ms a scan)");
    let line = |name: &str, value: fn(&Row) -> u64| {
        let mut values: Vec<u64> = timed.iter().map(value).collect();
        values.sort_unstable();
        let at = |share: f64| values[((values.len() - 1) as f64 * share).round() as usize];
        let ms = |ns: u64| ns as f64 / 1e6;
        println!(
            "{name:17} {:9.3} {:8.3} {:8.3} {:8.3}",
            ms(at(0.5)),
            ms(at(0.95)),
            ms(at(0.99)),
            ms(values[values.len() - 1])
        );
    };
    line("make", |row| row.make_ns);
    line("count", |row| row.count_ns);
    line("merge", |row| row.merge_ns);
    if args.engine != Engine::Pipeline {
        line("insert", |row| row.insert_ns);
    }
    line("publish", |row| row.publish_ns);
    line("in the map after", |row| row.ready_to_map_ns);
    println!(
        "end to end: {:.3} ms a scan over all {} scans ({wall_s:.2} s), {} handed over late",
        wall_s * 1e3 / rows.len() as f64,
        rows.len(),
        rows.iter().filter(|row| row.late).count()
    );

    let (cells, digest) = map_digest(&reader);
    println!(
        "map: {cells} voxels in {} chunks, digest {digest:016x}",
        writer.chunk_count()
    );
}

/// The number of voxels in the published map and an FNV-1a hash of them in key order.
fn map_digest(reader: &SceneReader<Votes>) -> (usize, u64) {
    let mut cells: Vec<_> = reader.snapshot_all().iter().collect();
    cells.sort_unstable_by_key(|(key, _)| (key.x, key.y, key.z));
    let mut hash = 0xcbf2_9ce4_8422_2325u64;
    let mut feed = |bytes: &[u8]| {
        for byte in bytes {
            hash = (hash ^ u64::from(*byte)).wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    for (key, votes) in &cells {
        feed(&key.x.to_le_bytes());
        feed(&key.y.to_le_bytes());
        feed(&key.z.to_le_bytes());
        feed(&votes.hits.to_le_bytes());
        feed(&votes.misses.to_le_bytes());
    }
    (cells.len(), hash)
}
