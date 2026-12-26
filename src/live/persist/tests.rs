use std::collections::HashMap;

use super::*;
use crate::live::store::CellTouch;
use crate::live::{RayObservation, open_ray_scene};

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }

    fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }
}

fn temp_file(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("voxelaz-persist-{}", std::process::id()));
    fs::create_dir_all(&dir).unwrap();
    dir.join(name)
}

fn open(decay: VoteDecay) -> (RaySceneWriter<VoteModel>, SceneReader<Votes>) {
    let geometry = VoxelGeometry::new([1.5, -2.25, 0.125], 0.2).unwrap();
    open_ray_scene(
        geometry,
        &RaySceneConfig::default(),
        VoteModel::new(decay).unwrap(),
    )
    .unwrap()
}

fn put(writer: &mut RaySceneWriter<VoteModel>, key: VoxelKey, votes: Votes) {
    match writer
        .store
        .with_voxel(key, None, Votes::default(), |cell| *cell = votes)
    {
        CellTouch::Updated { chunk_key, .. } => {
            writer.dirty.mark(chunk_key);
        }
        CellTouch::OverCapacity => panic!("over capacity"),
    }
}

fn random_votes(rng: &mut Rng, top_bit: bool) -> Votes {
    let mask = if top_bit { u32::MAX } else { u32::MAX >> 1 };
    match rng.below(5) {
        0 => Votes::from_votes(rng.below(6) as u32, rng.below(100) as u32),
        1 => Votes::from_votes(0, 1 + rng.below(40) as u32),
        2 => Votes {
            hits: rng.next() as u32 & mask,
            misses: (rng.next() >> 32) as u32 & mask,
        },
        3 => Votes {
            hits: 0,
            misses: mask,
        },
        _ => Votes::default(),
    }
}

/// Random voxels across chunk edges and negative keys, a full dense chunk with runs of equal
/// values, and a far chunk.
fn fill_random(writer: &mut RaySceneWriter<VoteModel>, seed: u64, top_bit: bool) {
    let mut rng = Rng(seed);
    for _ in 0..20_000 {
        let key = VoxelKey {
            x: rng.below(80) as i64 - 40,
            y: rng.below(80) as i64 - 40,
            z: rng.below(80) as i64 - 40,
        };
        let votes = random_votes(&mut rng, top_bit);
        put(writer, key, votes);
    }
    let edges = [-17i64, -16, -15, -1, 0, 1, 15, 16, 17, 31, 32];
    for x in edges {
        for y in edges {
            for z in edges {
                let votes = random_votes(&mut rng, top_bit);
                put(writer, VoxelKey { x, y, z }, votes);
            }
        }
    }
    let mut votes = random_votes(&mut rng, top_bit);
    for local in 0..4096u16 {
        if rng.below(12) == 0 {
            votes = random_votes(&mut rng, top_bit);
        }
        put(
            writer,
            voxel_from_chunk(ChunkKey { x: 3, y: -2, z: 1 }, local, 16),
            votes,
        );
    }
    let far = 1i64 << 40;
    put(
        writer,
        VoxelKey {
            x: far,
            y: -far,
            z: 7,
        },
        random_votes(&mut rng, top_bit),
    );
    put(
        writer,
        VoxelKey {
            x: -far,
            y: far,
            z: -7,
        },
        random_votes(&mut rng, top_bit),
    );
    writer.publish().unwrap();
}

fn cells(reader: &SceneReader<Votes>) -> Vec<(VoxelKey, Votes)> {
    let mut cells: Vec<_> = reader.snapshot_all().iter().collect();
    cells.sort_unstable_by_key(|(key, _)| *key);
    cells
}

#[test]
fn crc_matches_the_standard_check_value() {
    assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    assert_eq!(crc32(b""), 0);
}

#[test]
fn varints_and_zigzag_round_trip() {
    let mut buf = Vec::new();
    let values = [0u64, 1, 127, 128, 300, u64::from(u32::MAX), u64::MAX];
    for value in values {
        put_varint(&mut buf, value);
    }
    let mut cursor = Cursor { data: &buf, at: 0 };
    for value in values {
        assert_eq!(cursor.varint().unwrap(), value);
    }
    for value in [0i64, 1, -1, i64::MAX, i64::MIN, 1 << 40] {
        assert_eq!(unzigzag(zigzag(value)), value);
    }
}

#[test]
fn round_trip_is_exact_voxel_for_voxel() {
    for (decay, top_bit) in [
        (VoteDecay::None, true),
        (VoteDecay::Exponential { keep: 0.8 }, false),
        (VoteDecay::CapHalving { cap_votes: 50 }, false),
    ] {
        let (mut writer, reader) = open(decay);
        fill_random(&mut writer, 0x9e37_79b9_7f4a_7c15, top_bit);
        let path = temp_file("round-trip.vmap");
        let blocked = BlockedRule::new(0.5, 0.1).unwrap();
        let options = SaveOptions {
            blocked,
            decay,
            block_bytes: 4096,
        };
        let stats = save(&path, &reader, &options).unwrap();
        assert_eq!(stats.voxels, writer.observed_cells());
        assert_eq!(stats.chunks, writer.chunk_count());
        assert_eq!(stats.bytes, fs::metadata(&path).unwrap().len());
        assert!(!temp_path(&path).exists());

        let loaded = load(&path, &RaySceneConfig::default()).unwrap();
        let expected = cells(&reader);
        assert_eq!(cells(&loaded.reader), expected, "{decay:?}");
        assert_eq!(loaded.voxels, expected.len() as u64);
        assert_eq!(loaded.writer.observed_cells(), writer.observed_cells());
        assert_eq!(loaded.writer.chunk_count(), writer.chunk_count());
        assert_eq!(loaded.header.decay, decay);
        assert_eq!(loaded.header.blocked, blocked);
        assert_eq!(loaded.header.generation, reader.generation());
        assert_eq!(loaded.header.geometry.origin(), reader.geometry().origin());
        assert_eq!(
            loaded.header.geometry.voxel_size(),
            reader.geometry().voxel_size()
        );
        assert_eq!(read_header(&path).unwrap().kind, MapKind::Votes);

        let mut visited = Vec::new();
        visit(&path, |key, votes| visited.push((key, votes))).unwrap();
        visited.sort_unstable_by_key(|(key, _)| *key);
        assert_eq!(visited, expected);

        // The loaded writer carries on exactly as the original.
        let rays: Vec<RayObservation> = (0..300)
            .map(|i| {
                let t = i as f64 * 0.07;
                RayObservation {
                    source: [1.0, 0.5, 2.0],
                    hit: [-4.0 + t.sin() * 3.0, 3.0 * t.cos(), -2.0 + t * 0.1],
                }
            })
            .collect();
        let mut original = writer;
        let mut reloaded = loaded.writer;
        original.insert_rays(&rays).unwrap();
        reloaded.insert_rays(&rays).unwrap();
        original.publish().unwrap();
        reloaded.publish().unwrap();
        assert_eq!(
            cells(&loaded.reader),
            cells(&reader),
            "{decay:?} after more rays"
        );
        fs::remove_file(&path).unwrap();
    }
}

#[test]
fn empty_map_round_trips() {
    let (_writer, reader) = open(VoteDecay::None);
    let path = temp_file("empty.vmap");
    let stats = save(&path, &reader, &SaveOptions::default()).unwrap();
    assert_eq!((stats.chunks, stats.voxels), (0, 0));
    let loaded = load(&path, &RaySceneConfig::default()).unwrap();
    assert!(cells(&loaded.reader).is_empty());
    fs::remove_file(&path).unwrap();
}

#[test]
fn other_versions_are_refused() {
    let (mut writer, reader) = open(VoteDecay::None);
    fill_random(&mut writer, 7, true);
    let path = temp_file("version.vmap");
    save(&path, &reader, &SaveOptions::default()).unwrap();
    let mut bytes = fs::read(&path).unwrap();
    bytes[8..10].copy_from_slice(&2u16.to_le_bytes());
    fs::write(&path, &bytes).unwrap();
    for err in [
        load(&path, &RaySceneConfig::default()).err().unwrap(),
        read_header(&path).unwrap_err(),
    ] {
        assert!(
            matches!(
                err,
                PersistError::UnsupportedVersion {
                    found: 2,
                    supported: 1
                }
            ),
            "{err:?}"
        );
    }
    bytes[..4].copy_from_slice(b"LASF");
    fs::write(&path, &bytes).unwrap();
    assert!(matches!(read_header(&path), Err(PersistError::BadMagic)));
    fs::remove_file(&path).unwrap();
}

#[test]
fn corruption_is_detected() {
    let (mut writer, reader) = open(VoteDecay::None);
    fill_random(&mut writer, 11, true);
    let path = temp_file("corrupt.vmap");
    save(
        &path,
        &reader,
        &SaveOptions {
            block_bytes: 2048,
            ..SaveOptions::default()
        },
    )
    .unwrap();
    let good = fs::read(&path).unwrap();
    let try_load = |bytes: &[u8]| {
        fs::write(&path, bytes).unwrap();
        load(&path, &RaySceneConfig::default()).err().unwrap()
    };
    // A flipped bit anywhere in a block's payload.
    let mut rng = Rng(3);
    for _ in 0..50 {
        let mut bytes = good.clone();
        let at = HEADER_LEN + 12 + rng.below(1500) as usize;
        bytes[at] ^= 1 << rng.below(8);
        let err = try_load(&bytes);
        assert!(matches!(err, PersistError::Checksum("block")), "{err:?}");
    }
    let mut bytes = good.clone();
    bytes[20] ^= 0x10;
    assert!(matches!(try_load(&bytes), PersistError::Checksum("header")));
    let mut bytes = good.clone();
    let last = bytes.len() - 6;
    bytes[last] ^= 1;
    assert!(matches!(
        try_load(&bytes),
        PersistError::Checksum("trailer")
    ));
    assert!(matches!(
        try_load(&good[..good.len() - 10]),
        PersistError::Truncated
    ));
    assert!(matches!(
        try_load(&good[..good.len() / 2]),
        PersistError::Truncated
    ));
    let mut bytes = good.clone();
    bytes.push(0);
    assert!(matches!(try_load(&bytes), PersistError::Corrupt(_)));
    fs::remove_file(&path).unwrap();
}

#[test]
fn free_prior_holds_exactly_the_free_voxels() {
    let (mut writer, reader) = open(VoteDecay::None);
    let mut rng = Rng(0x1234_5678);
    for _ in 0..30_000 {
        let key = VoxelKey {
            x: rng.below(60) as i64 - 30,
            y: rng.below(60) as i64 - 30,
            z: rng.below(40) as i64 - 20,
        };
        let votes = if rng.below(10) < 3 {
            Votes::from_votes(1 + rng.below(3) as u32, rng.below(5) as u32)
        } else {
            Votes::from_votes(0, 1 + rng.below(9) as u32)
        };
        put(&mut writer, key, votes);
    }
    writer.publish().unwrap();
    let source = cells(&reader);
    for (factor, min_free) in [(1u32, 1u32), (2, 1), (2, 3), (3, 1), (3, 5)] {
        let mut groups: HashMap<VoxelKey, (u32, bool)> = HashMap::new();
        for (key, votes) in &source {
            let f = i64::from(factor);
            let coarse = VoxelKey {
                x: key.x.div_euclid(f),
                y: key.y.div_euclid(f),
                z: key.z.div_euclid(f),
            };
            let group = groups.entry(coarse).or_default();
            if votes.hits == 0 {
                group.0 += 1;
            } else {
                group.1 = true;
            }
        }
        let mut expected: Vec<VoxelKey> = groups
            .iter()
            .filter(|(_, (free, hit))| *free >= min_free && !hit)
            .map(|(key, _)| *key)
            .collect();
        expected.sort_unstable();
        assert!(!expected.is_empty());

        let path = temp_file("prior.vfree");
        let options = FreePriorOptions {
            factor,
            min_free_voxels: min_free,
            block_bytes: 1024,
        };
        let stats = export_free_prior(&path, &reader, &options).unwrap();
        assert_eq!(stats.voxels, expected.len() as u64);
        let prior = load_free_prior(&path).unwrap();
        assert_eq!(prior.factor(), factor);
        assert_eq!(prior.geometry().voxel_size(), 0.2 * factor as f64);
        assert_eq!(prior.free_voxels(), expected.len() as u64);
        let mut got = Vec::new();
        prior.for_each_free(|key| got.push(key));
        got.sort_unstable();
        assert_eq!(got, expected, "factor {factor} min {min_free}");
        for (key, (free, hit)) in &groups {
            assert_eq!(prior.is_free(*key), *free >= min_free && !hit);
            let center = prior.geometry().voxel_center(*key);
            assert_eq!(prior.is_free_world(center).unwrap(), prior.is_free(*key));
        }
        assert!(!prior.is_free(VoxelKey {
            x: 1000,
            y: 0,
            z: 0
        }));
        assert!(matches!(
            load(&path, &RaySceneConfig::default()),
            Err(PersistError::WrongKind { .. })
        ));
        fs::remove_file(&path).unwrap();
    }
    let path = temp_file("bad-prior.vfree");
    for options in [
        FreePriorOptions {
            factor: 0,
            ..FreePriorOptions::default()
        },
        FreePriorOptions {
            factor: 17,
            ..FreePriorOptions::default()
        },
        FreePriorOptions {
            factor: 2,
            min_free_voxels: 9,
            ..FreePriorOptions::default()
        },
        FreePriorOptions {
            factor: 2,
            min_free_voxels: 0,
            ..FreePriorOptions::default()
        },
    ] {
        assert!(matches!(
            export_free_prior(&path, &reader, &options),
            Err(PersistError::Unsupported(_))
        ));
    }
}

/// Bytes per million voxels for a block of a million observed voxels: mostly free with whole
/// miss votes, 3% hit, as a ray map has them.
#[test]
fn size_per_million_voxels() {
    let (mut writer, reader) = open(VoteDecay::None);
    let mut rng = Rng(42);
    for z in 0..100i64 {
        for y in 0..100i64 {
            for x in 0..100i64 {
                let votes = if rng.below(100) < 3 {
                    Votes::from_votes(1 + rng.below(4) as u32, rng.below(20) as u32)
                } else {
                    Votes::from_votes(0, 1 + rng.below(30) as u32)
                };
                put(&mut writer, VoxelKey { x, y, z }, votes);
            }
        }
    }
    writer.publish().unwrap();
    let path = temp_file("million.vmap");
    let stats = save(&path, &reader, &SaveOptions::default()).unwrap();
    assert_eq!(stats.voxels, 1_000_000);
    let prior_path = temp_file("million.vfree");
    let prior = export_free_prior(&prior_path, &reader, &FreePriorOptions::default()).unwrap();
    let prior2 = export_free_prior(
        &prior_path,
        &reader,
        &FreePriorOptions {
            factor: 2,
            ..FreePriorOptions::default()
        },
    )
    .unwrap();
    eprintln!(
        "per million voxels: map {} B ({:.2} B/voxel, raw 8), free prior {} B, prior at 2x {} B",
        stats.bytes,
        stats.bytes as f64 / 1.0e6,
        prior.bytes,
        prior2.bytes
    );
    assert!(stats.bytes < 3_000_000, "{} bytes", stats.bytes);
    assert!(prior.bytes < 1_000_000);
    let loaded = load(&path, &RaySceneConfig::default()).unwrap();
    assert_eq!(cells(&loaded.reader), cells(&reader));
    fs::remove_file(&path).unwrap();
    fs::remove_file(&prior_path).unwrap();
}
