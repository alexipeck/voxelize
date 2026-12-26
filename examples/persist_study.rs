//! Size and speed of `live::persist` on a synthetic forest map of about 10^7 voxels.
//!
//!     cargo run --release --example persist_study -- [target_voxels] [voxel_m]
//!
//! A sensor 3 m above flat ground flies lanes through an 80 × 80 m stand of vertical stems
//! (one per 16 m², 0.1–0.3 m radius). Each pose casts 360 × 64 beams to 30 m; beams that meet
//! nothing vote free along their first 20 m. Poses continue until the map holds the target
//! number of observed voxels. Then it saves, loads, checks the round trip voxel for voxel,
//! streams the file with `visit`, and exports the free prior at factors 1, 2 and 4.

use std::time::Instant;

use voxelaz::live::persist::{self, FreePriorOptions, SaveOptions};
use voxelaz::live::{RaySceneConfig, VoteModel, VoxelGeometry, open_ray_scene};

struct Stem {
    x: f64,
    y: f64,
    r: f64,
    h: f64,
}

struct Lcg(u64);

impl Lcg {
    fn unit(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
}

const SIDE_M: f64 = 80.0;
const RANGE: f64 = 30.0;
const FREE_RANGE: f64 = 20.0;

fn cast(stems: &[&Stem], o: [f64; 3], d: [f64; 3]) -> Option<f64> {
    let mut best = if d[2] < 0.0 {
        -o[2] / d[2]
    } else {
        f64::INFINITY
    };
    let a = d[0] * d[0] + d[1] * d[1];
    if a > 1e-12 {
        for stem in stems {
            let (px, py) = (o[0] - stem.x, o[1] - stem.y);
            let b = 2.0 * (d[0] * px + d[1] * py);
            let c = px * px + py * py - stem.r * stem.r;
            let disc = b * b - 4.0 * a * c;
            if disc < 0.0 {
                continue;
            }
            let t = (-b - disc.sqrt()) / (2.0 * a);
            if t > 0.0 && t < best {
                let z = o[2] + t * d[2];
                if (0.0..=stem.h).contains(&z) {
                    best = t;
                }
            }
        }
    }
    (best <= RANGE).then_some(best)
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let target: u64 = args.get(1).map_or(10_000_000, |a| a.parse().unwrap());
    let voxel: f64 = args.get(2).map_or(0.2, |a| a.parse().unwrap());
    let threads = std::thread::available_parallelism().map_or(1, usize::from);

    let mut rng = Lcg(17);
    let stems: Vec<Stem> = (0..(SIDE_M * SIDE_M / 16.0) as usize)
        .map(|_| Stem {
            x: rng.unit() * SIDE_M,
            y: rng.unit() * SIDE_M,
            r: 0.1 + 0.2 * rng.unit(),
            h: 15.0 + 10.0 * rng.unit(),
        })
        .collect();
    let dirs: Vec<[f64; 3]> = (0..64)
        .flat_map(|e| {
            let elev = (-60.0 + 90.0 * e as f64 / 63.0f64).to_radians();
            (0..360).map(move |a| {
                let az = (a as f64 + 0.5 * (e % 2) as f64).to_radians();
                [elev.cos() * az.cos(), elev.cos() * az.sin(), elev.sin()]
            })
        })
        .collect();

    let geometry = VoxelGeometry::new([0.0, 0.0, 0.0], voxel).unwrap();
    let (mut writer, reader) =
        open_ray_scene(geometry, &RaySceneConfig::default(), VoteModel::default()).unwrap();
    let started = Instant::now();
    let mut poses = 0;
    'fly: for lane in 0.. {
        let y = 2.0 + 4.0 * lane as f64;
        if y > SIDE_M {
            break;
        }
        for step in 0..40 {
            let x = 2.0 * step as f64;
            let x = if lane % 2 == 0 { x } else { SIDE_M - x };
            let o = [x, y, 3.0];
            let near: Vec<&Stem> = stems
                .iter()
                .filter(|s| (s.x - x).hypot(s.y - y) < RANGE + 1.0)
                .filter(|s| (s.x - x).hypot(s.y - y) > s.r + 0.3)
                .collect();
            let (mut hits, mut misses) = (Vec::new(), Vec::new());
            for d in &dirs {
                match cast(&near, o, *d) {
                    Some(t) => hits.push([o[0] + t * d[0], o[1] + t * d[1], o[2] + t * d[2]]),
                    None => misses.push([
                        o[0] + FREE_RANGE * d[0],
                        o[1] + FREE_RANGE * d[1],
                        o[2] + FREE_RANGE * d[2],
                    ]),
                }
            }
            writer
                .insert_scan_from_source_threads(o, &hits, threads)
                .unwrap();
            writer
                .insert_free_scan_from_source_threads(o, &misses, threads)
                .unwrap();
            writer.publish_threads(threads).unwrap();
            poses += 1;
            if writer.observed_cells() >= target {
                break 'fly;
            }
        }
    }
    let observed = writer.observed_cells();
    println!(
        "map: {observed} voxels in {} chunks, {voxel} m voxels, {poses} poses, built in {:.1} s",
        writer.chunk_count(),
        started.elapsed().as_secs_f64()
    );
    let memory = writer.memory_stats();
    println!(
        "in memory: working {:.1} MiB, published {:.1} MiB, raw 8 B a voxel {:.1} MiB",
        memory.estimated_working_bytes as f64 / 1048576.0,
        memory.estimated_published_bytes as f64 / 1048576.0,
        observed as f64 * 8.0 / 1048576.0
    );

    let dir = std::env::temp_dir().join(format!("voxelaz-persist-study-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("map.vmap");
    let t = Instant::now();
    let saved = persist::save(&path, &reader, &SaveOptions::default()).unwrap();
    let save_s = t.elapsed().as_secs_f64();
    println!(
        "save: {} B ({:.2} MiB, {:.2} B a voxel, so {:.2} MB per 10^6 voxels) in {:.3} s",
        saved.bytes,
        saved.bytes as f64 / 1048576.0,
        saved.bytes as f64 / observed as f64,
        saved.bytes as f64 / observed as f64,
        save_s
    );
    let t = Instant::now();
    let loaded = persist::load(&path, &RaySceneConfig::default()).unwrap();
    let load_s = t.elapsed().as_secs_f64();
    println!("load: {} voxels in {:.3} s", loaded.voxels, load_s);
    let t = Instant::now();
    let mut visited = 0u64;
    persist::visit(&path, |_, _| visited += 1).unwrap();
    println!(
        "visit: {visited} voxels in {:.3} s",
        t.elapsed().as_secs_f64()
    );

    let mut a: Vec<_> = reader.snapshot_all().iter().collect();
    let mut b: Vec<_> = loaded.reader.snapshot_all().iter().collect();
    a.sort_unstable_by_key(|(k, _)| *k);
    b.sort_unstable_by_key(|(k, _)| *k);
    assert_eq!(a, b);
    println!("round trip: equal voxel for voxel ({} voxels)", a.len());
    drop((a, b, loaded));

    let free_seen = reader
        .snapshot_all()
        .iter()
        .filter(|(_, v)| v.hits == 0)
        .count();
    for factor in [1u32, 2, 4] {
        let prior_path = dir.join(format!("prior-{factor}.vfree"));
        let t = Instant::now();
        let stats = persist::export_free_prior(
            &prior_path,
            &reader,
            &FreePriorOptions {
                factor,
                ..FreePriorOptions::default()
            },
        )
        .unwrap();
        let export_s = t.elapsed().as_secs_f64();
        let t = Instant::now();
        let prior = persist::load_free_prior(&prior_path).unwrap();
        println!(
            "free prior x{factor} ({:.1} m): {} free voxels of {free_seen} seen free, file {} B ({:.2} MiB), \
             export {:.3} s, load {:.3} s, bitset in memory {:.2} MiB",
            voxel * factor as f64,
            stats.voxels,
            stats.bytes,
            stats.bytes as f64 / 1048576.0,
            export_s,
            t.elapsed().as_secs_f64(),
            prior.chunk_count() as f64 * 512.0 / 1048576.0
        );
    }
    std::fs::remove_dir_all(&dir).unwrap();
}
