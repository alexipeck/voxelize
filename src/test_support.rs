//! Point clouds written to scratch files, for the tests that run the file pipeline.

use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};

use las::point::{Classification, Format};
use las::{Builder, Point, Transform, Vector, Writer};

struct Lcg(u64);

impl Lcg {
    fn unit(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1);
        f64::from((self.0 >> 33) as u32) / f64::from(u32::MAX)
    }
}

/// A file removed when the test ends, also when it fails.
pub(crate) struct Scratch(pub(crate) PathBuf);

impl Scratch {
    pub(crate) fn new(extension: &str) -> Self {
        static NEXT: AtomicU32 = AtomicU32::new(0);
        let name = format!(
            "voxelaz-engines-{}-{}.{extension}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        );
        Self(std::env::temp_dir().join(name))
    }
}

impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

/// Writes `points` points of mixed classes: most in tight clusters, so that many
/// share a voxel and blocks of the grid turn dense, the rest spread over a box 60 m
/// wide, so that the grid has several top-level blocks.
pub(crate) fn write_cloud(extension: &str, format: u8, points: usize, seed: u64) -> Scratch {
    let scratch = Scratch::new(extension);
    let mut builder = Builder::from((1, 4));
    builder.point_format = Format::new(format).unwrap();
    let axis = |offset| Transform {
        scale: 0.001,
        offset,
    };
    builder.transforms = Vector {
        x: axis(1000.0),
        y: axis(-250.0),
        z: axis(12.0),
    };
    let mut writer = Writer::from_path(&scratch.0, builder.into_header().unwrap()).unwrap();
    let mut lcg = Lcg(seed);
    for index in 0..points {
        let (x, y, z) = if index % 4 == 3 {
            (lcg.unit() * 60.0, lcg.unit() * 45.0, lcg.unit() * 20.0)
        } else {
            let cluster = (index / 997 % 7) as f64;
            (
                cluster * 8.0 + lcg.unit() * 1.5,
                cluster * 5.0 + lcg.unit() * 1.5,
                lcg.unit() * 1.5,
            )
        };
        writer
            .write_point(Point {
                x: 1000.0 + x,
                y: -250.0 + y,
                z: 12.0 + z,
                classification: Classification::new([1, 2, 5, 6][index % 4]).unwrap(),
                gps_time: Format::new(format).unwrap().has_gps_time.then_some(1.0),
                color: Format::new(format)
                    .unwrap()
                    .has_color
                    .then(Default::default),
                ..Point::default()
            })
            .unwrap();
    }
    writer.close().unwrap();
    scratch
}
