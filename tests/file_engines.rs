//! The file run end to end on every engine this build has. The output's point order
//! varies from run to run (the grid's top level is a hash map), so files are compared as
//! a point count plus the sorted list of their raw point records.

use std::path::{Path, PathBuf};

use las::point::{Classification, Format};
use las::{Builder, Point, Reader, Transform, Vector, Writer};
use voxelaz::{ClassificationFilter, FileEngine, VoxelizeConfig, voxelize_with_engine};

struct Scratch(PathBuf);

impl Scratch {
    fn new(name: &str) -> Self {
        Self(std::env::temp_dir().join(format!("voxelaz-file-{}-{name}", std::process::id())))
    }
}

impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

fn write_cloud(path: &Path, points: usize) {
    let mut builder = Builder::from((1, 4));
    builder.point_format = Format::new(1).unwrap();
    let axis = |offset| Transform {
        scale: 0.001,
        offset,
    };
    builder.transforms = Vector {
        x: axis(500.0),
        y: axis(-80.0),
        z: axis(3.0),
    };
    let mut writer = Writer::from_path(path, builder.into_header().unwrap()).unwrap();
    let mut state = 0x9e37_79b9_7f4a_7c15_u64;
    let mut unit = move || {
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1);
        f64::from((state >> 33) as u32) / f64::from(u32::MAX)
    };
    for index in 0..points {
        let spread = if index % 3 == 0 { 40.0 } else { 2.0 };
        writer
            .write_point(Point {
                x: 500.0 + unit() * spread,
                y: -80.0 + unit() * spread,
                z: 3.0 + unit() * spread / 4.0,
                classification: Classification::new([1, 2, 5][index % 3]).unwrap(),
                gps_time: Some(0.5),
                ..Point::default()
            })
            .unwrap();
    }
    writer.close().unwrap();
}

/// What the output has to hold, worked out here from the input alone: how many voxels
/// the points of the kept classes fall in, and how many such points there are.
fn expected(input: &Path, voxel_size: f64, codes: Option<&[u8]>) -> (u64, u64) {
    let mut reader = Reader::from_path(input).unwrap();
    let min = reader.header().bounds().min;
    let inverse = 1.0 / voxel_size;
    let mut voxels = std::collections::HashSet::new();
    let mut kept = 0;
    for point in reader.read_all().unwrap().points() {
        let point = point.unwrap();
        if codes.is_some_and(|codes| !codes.contains(&u8::from(point.classification))) {
            continue;
        }
        kept += 1;
        voxels.insert((
            ((point.x - min.x) * inverse).floor() as i64,
            ((point.y - min.y) * inverse).floor() as i64,
            ((point.z - min.z) * inverse).floor() as i64,
        ));
    }
    (voxels.len() as u64, kept)
}

/// The sum of the intensities of a file's points: with counts kept, the points voxelised.
fn intensity_sum(path: &Path) -> u64 {
    let mut reader = Reader::from_path(path).unwrap();
    reader
        .read_all()
        .unwrap()
        .points()
        .map(|point| u64::from(point.unwrap().intensity))
        .sum()
}

/// The file's point count and its raw point records, sorted.
fn records(path: &Path) -> (u64, Vec<Vec<u8>>) {
    let mut reader = Reader::from_path(path).unwrap();
    let count = reader.header().number_of_points();
    let points = reader.read_all().unwrap();
    let mut records: Vec<Vec<u8>> = points
        .raw_bytes()
        .chunks(points.record_len())
        .map(<[u8]>::to_vec)
        .collect();
    records.sort_unstable();
    (count, records)
}

fn engines() -> Vec<FileEngine> {
    vec![
        FileEngine::Threads,
        #[cfg(feature = "pipefitter")]
        FileEngine::Pipefitter,
    ]
}

#[test]
fn every_engine_writes_the_same_points() {
    let input = Scratch::new("in.las");
    write_cloud(&input.0, 60_000);
    for (case, counts, codes) in [
        ("presence", false, None),
        ("counts", true, None),
        ("ground", true, Some([2u8, 5])),
    ] {
        let mut config = VoxelizeConfig::new(0.1);
        config.counts_as_intensity = counts;
        if let Some(codes) = codes {
            config.classification_filter = ClassificationFilter::from_codes(&codes).unwrap();
        }
        let (voxels, kept) = expected(&input.0, 0.1, codes.as_ref().map(|codes| codes.as_slice()));
        assert!(
            voxels > 100 && kept > voxels,
            "{case}: {voxels} voxels, {kept} points"
        );
        let mut reference: Option<(u64, Vec<Vec<u8>>)> = None;
        // The hand-made engine runs twice, so that the comparison also holds between two
        // runs of one engine.
        for (run, engine) in [FileEngine::Threads]
            .into_iter()
            .chain(engines())
            .enumerate()
        {
            let extension = if run % 2 == 0 { "las" } else { "laz" };
            let output = Scratch::new(&format!("{case}-{run}.{extension}"));
            voxelize_with_engine(&input.0, &output.0, &config, engine).unwrap();
            let got = records(&output.0);
            assert_eq!(got.0, got.1.len() as u64, "{case} {engine:?}: header count");
            assert_eq!(got.0, voxels, "{case} {engine:?}: voxels");
            if counts {
                assert_eq!(
                    intensity_sum(&output.0),
                    kept,
                    "{case} {engine:?}: points counted"
                );
            }
            match &reference {
                None => reference = Some(got),
                Some(reference) => {
                    assert_eq!(got.0, reference.0, "{case} {engine:?}: voxel count");
                    assert!(
                        got.1 == reference.1,
                        "{case} {engine:?}: point records differ"
                    );
                }
            }
        }
    }
}

#[test]
fn a_cancelled_run_leaves_no_output_on_any_engine() {
    let input = Scratch::new("cancel-in.las");
    write_cloud(&input.0, 20_000);
    for (run, engine) in engines().into_iter().enumerate() {
        let output = Scratch::new(&format!("cancel-{run}.las"));
        let mut config = VoxelizeConfig::new(0.1);
        let cancel = voxelaz::CancellationToken::new();
        cancel.cancel();
        config.cancel = Some(cancel);
        let result = voxelize_with_engine(&input.0, &output.0, &config, engine);
        assert!(
            matches!(result, Err(voxelaz::VoxelizeError::Cancelled)),
            "{engine:?}"
        );
        assert!(!output.0.exists(), "{engine:?}");
    }
}
