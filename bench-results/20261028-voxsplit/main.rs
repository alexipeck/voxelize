//! Where does a ray's time go in voxelize? Same synthetic warehouse scans as bench_scan
//! (2.3 M returns/s, 10 Hz, 40 m, 4 m/s), one thread, timed stage by stage.
//!   voxsplit [scans=10] [voxel_m=0.2] [band|hemisphere]
#[path = "/Users/me/projects/voxelize/examples/bench_scan/scene.rs"]
#[allow(dead_code)]
mod scene;

use std::collections::HashMap;
use std::time::Instant;

use scene::{Lidar, PERIOD_M, Warehouse};
use voxelaz::live::{
    RayCellRole, RaySceneConfig, VoteModel, VoxelGeometry, VoxelKey, open_ray_scene, visit_ray,
};

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let count: usize = args.get(1).map_or(10, |s| s.parse().unwrap());
    let voxel: f64 = args.get(2).map_or(0.2, |s| s.parse().unwrap());
    let hemisphere = args.get(3).is_some_and(|s| s == "hemisphere");
    let (rate, hz, range, speed) = (2.3e6, 10.0, 40.0, 4.0);

    let world = Warehouse::new(7);
    let per_period = ((PERIOD_M * hz / speed).round() as usize).max(2);
    let velocity = [PERIOD_M / per_period as f64 * hz, 0.0, 0.0];
    let mut lidar = Lidar::for_rate(rate, hz, range);
    if hemisphere {
        lidar.elevation_deg = (0.0, 90.0);
    }
    let probe = scene::cast_scan(&world, &lidar, scene::pose(0, 2), velocity, 1.0 / hz, 1);
    let kept = probe.offsets.len() as f64 / lidar.fired_per_scan() as f64;
    lidar.azimuth_steps = ((rate / hz / kept) / lidar.channels as f64).round().max(1.0) as usize;
    let cast = scene::cast_period(&world, &lidar, per_period, velocity, 1.0 / hz, 7);
    let scans: Vec<([f64; 3], Vec<[f64; 3]>)> = cast
        .iter()
        .take(count)
        .map(|s| {
            let p = s.pose;
            let hits = s.offsets.iter().map(|o| [p[0] + o[0] as f64, p[1] + o[1] as f64, p[2] + o[2] as f64]);
            (p, hits.collect())
        })
        .collect();
    let rays: usize = scans.iter().map(|s| s.1.len()).sum();
    let g = VoxelGeometry::new([0.0; 3], voxel).unwrap();

    // 1. Traversal only.
    let t = Instant::now();
    let mut cells = 0u64;
    for (src, hits) in &scans {
        for hit in hits {
            visit_ray(&g, *src, *hit, None, u64::MAX, |_| cells += 1).unwrap();
        }
    }
    let walk_s = t.elapsed().as_secs_f64();
    println!(
        "scans={} voxel={} {} rays={} rays/scan={:.0} cell events={} cells/ray={:.1}",
        scans.len(), voxel, if hemisphere { "hemisphere" } else { "band" },
        rays, rays as f64 / scans.len() as f64, cells, cells as f64 / rays as f64
    );
    let report = |name: &str, s: f64| {
        println!(
            "{name:<34} {:>7.3} s  {:>6.1} M cell events/s  {:>5.1} ns/event  {:>5.3} M rays/s",
            s, cells as f64 / s / 1e6, s * 1e9 / cells as f64, rays as f64 / s / 1e6
        )
    };
    report("1 traversal only", walk_s);

    // Box around every endpoint; a ray's cells stay inside its endpoints' box.
    let (mut lo, mut hi) = ([i64::MAX; 3], [i64::MIN; 3]);
    for (src, hits) in &scans {
        for p in std::iter::once(src).chain(hits) {
            let k = g.voxel_key(*p).unwrap();
            for (i, v) in [k.x, k.y, k.z].into_iter().enumerate() {
                lo[i] = lo[i].min(v);
                hi[i] = hi[i].max(v);
            }
        }
    }
    let n = [hi[0] - lo[0] + 1, hi[1] - lo[1] + 1, hi[2] - lo[2] + 1];
    let index = |k: VoxelKey| ((k.x - lo[0]) + n[0] * ((k.y - lo[1]) + n[1] * (k.z - lo[2]))) as usize;
    let volume = (n[0] * n[1] * n[2]) as usize;
    println!("dense box {}x{}x{} = {:.1} M voxels", n[0], n[1], n[2], volume as f64 / 1e6);

    // 2. Traversal plus a flat array of hit and miss counts: the cheapest possible store.
    let mut dense = vec![[0u32; 2]; volume];
    let t = Instant::now();
    for (src, hits) in &scans {
        for hit in hits {
            visit_ray(&g, *src, *hit, None, u64::MAX, |e| {
                dense[index(e.key)][(e.role == RayCellRole::Free) as usize] += 1
            })
            .unwrap();
        }
    }
    report("2 traversal + flat array", t.elapsed().as_secs_f64());

    // 2b. Traversal plus 16^3 blocks found by shift through a chunk table, like the scan
    // accumulator, without any of its other work.
    {
        let (clo, cn) = ([lo[0] >> 4, lo[1] >> 4, lo[2] >> 4], [(hi[0] >> 4) - (lo[0] >> 4) + 1, (hi[1] >> 4) - (lo[1] >> 4) + 1, (hi[2] >> 4) - (lo[2] >> 4) + 1]);
        let mut table = vec![0u32; (cn[0] * cn[1] * cn[2]) as usize];
        let mut arena: Vec<[u32; 2]> = Vec::new();
        let mut blocks = 0usize;
        let t = Instant::now();
        for (src, hits) in &scans {
            for hit in hits {
                visit_ray(&g, *src, *hit, None, u64::MAX, |e| {
                    let k = e.key;
                    let (cx, cy, cz) = (k.x >> 4, k.y >> 4, k.z >> 4);
                    let slot = ((cx - clo[0]) + cn[0] * ((cy - clo[1]) + cn[1] * (cz - clo[2]))) as usize;
                    let mut stored = table[slot];
                    if stored == 0 {
                        blocks += 1;
                        stored = blocks as u32;
                        table[slot] = stored;
                        arena.resize(blocks * 4096, [0; 2]);
                    }
                    let local = ((k.x & 15) + 16 * ((k.y & 15) + 16 * (k.z & 15))) as usize;
                    arena[(stored as usize - 1) * 4096 + local][(e.role == RayCellRole::Free) as usize] += 1;
                })
                .unwrap();
            }
        }
        report("2b traversal + chunk blocks", t.elapsed().as_secs_f64());
        println!("{:<34} {blocks} blocks over all scans", "");
    }

    // 3. Traversal plus std HashMap (SipHash) keyed by voxel.
    let mut map: HashMap<VoxelKey, [u32; 2]> = HashMap::new();
    let t = Instant::now();
    for (src, hits) in &scans {
        for hit in hits {
            visit_ray(&g, *src, *hit, None, u64::MAX, |e| {
                map.entry(e.key).or_default()[(e.role == RayCellRole::Free) as usize] += 1
            })
            .unwrap();
        }
    }
    report("3 traversal + HashMap per voxel", t.elapsed().as_secs_f64());

    // 4. The real writer: VoteModel, insert from the scan origin, publish each scan.
    let (mut writer, reader) =
        open_ray_scene(g, &RaySceneConfig::default(), VoteModel::default()).unwrap();
    let t = Instant::now();
    for (src, hits) in &scans {
        writer.insert_rays_from_source(*src, hits).unwrap();
        writer.publish().unwrap();
    }
    report("4 voxelize writer + publish", t.elapsed().as_secs_f64());
    drop((map, writer));
    let sorted = |reader: &voxelaz::live::SceneReader<voxelaz::live::Votes>| {
        let mut cells: Vec<_> = reader.snapshot_all().iter().collect();
        cells.sort_by_key(|(k, _)| (k.x, k.y, k.z));
        cells
    };
    let reference = sorted(&reader);
    drop(reader);

    // 5. Scan accumulator: count each scan's events, then write each voxel once.
    for threads in [1, 2, 3, 4] {
        let (mut writer, reader) =
            open_ray_scene(g, &RaySceneConfig::default(), VoteModel::default()).unwrap();
        let t = Instant::now();
        for (src, hits) in &scans {
            writer.insert_scan_from_source_threads(*src, hits, threads).unwrap();
            writer.publish().unwrap();
        }
        let s = t.elapsed().as_secs_f64();
        let same = sorted(&reader) == reference;
        report(&format!("5 scan accumulator, {threads} thread{}", if threads == 1 { "" } else { "s" }), s);
        println!("{:<34} map identical to 4: {same}", "");
        assert!(same);
    }

    // 5. Repeats: distinct voxels each scan touches, by distance from the sensor.
    let bands = [2.0, 5.0, 10.0, 20.0, f64::INFINITY];
    let mut events = [0u64; 5];
    let mut distinct = [0u64; 5];
    let mut stamp = vec![0u32; volume];
    for (s, (src, hits)) in scans.iter().enumerate() {
        let id = s as u32 + 1;
        for hit in hits {
            visit_ray(&g, *src, *hit, None, u64::MAX, |e| {
                let c = g.voxel_center(e.key);
                let d = ((c[0] - src[0]).powi(2) + (c[1] - src[1]).powi(2) + (c[2] - src[2]).powi(2)).sqrt();
                let b = bands.iter().position(|&edge| d < edge).unwrap();
                events[b] += 1;
                let i = index(e.key);
                if stamp[i] != id {
                    stamp[i] = id;
                    distinct[b] += 1;
                }
            })
            .unwrap();
        }
    }
    let (te, td): (u64, u64) = (events.iter().sum(), distinct.iter().sum());
    println!(
        "per scan: {:.2} M cell events, {:.3} M distinct voxels, {:.1} events per distinct voxel",
        te as f64 / scans.len() as f64 / 1e6, td as f64 / scans.len() as f64 / 1e6, te as f64 / td as f64
    );
    let names = ["0-2 m", "2-5 m", "5-10 m", "10-20 m", "20-40 m"];
    for b in 0..5 {
        println!(
            "  {:<8} events {:>5.1}%  distinct {:>5.1}%  {:>6.1} events per distinct voxel",
            names[b], 100.0 * events[b] as f64 / te as f64, 100.0 * distinct[b] as f64 / td as f64,
            events[b] as f64 / distinct[b].max(1) as f64
        );
    }
}
