//! Compares two LAS or LAZ files as the file run's outputs have to be compared: the
//! header's figures, and the point records as a set. The order of the records is not
//! compared, because the file run writes its blocks in a different order on every run.
//!
//! ```text
//! cargo run --release --example compare_las -- a.laz b.laz
//! ```
//!
//! Exits with 0 when the two hold the same records, 1 when they differ.

use std::path::Path;

use las::Reader;

struct Cloud {
    count: u64,
    format: u8,
    scale: [f64; 3],
    offset: [f64; 3],
    bounds: [f64; 6],
    record_len: usize,
    // Raw point records, back to back, and the order that sorts them.
    bytes: Vec<u8>,
    order: Vec<u32>,
}

fn load(path: &Path) -> anyhow::Result<Cloud> {
    let mut reader = Reader::from_path(path)?;
    let header = reader.header().clone();
    let points = reader.read_all()?;
    let record_len = points.record_len();
    let bytes = points.raw_bytes().to_vec();
    let record = |index: u32| {
        let start = index as usize * record_len;
        &bytes[start..start + record_len]
    };
    let mut order: Vec<u32> = (0..points.len() as u32).collect();
    order.sort_unstable_by(|&a, &b| record(a).cmp(record(b)));
    let transforms = header.transforms();
    let bounds = header.bounds();
    Ok(Cloud {
        count: header.number_of_points(),
        format: header.point_format().to_u8()?,
        scale: [transforms.x.scale, transforms.y.scale, transforms.z.scale],
        offset: [
            transforms.x.offset,
            transforms.y.offset,
            transforms.z.offset,
        ],
        bounds: [
            bounds.min.x,
            bounds.min.y,
            bounds.min.z,
            bounds.max.x,
            bounds.max.y,
            bounds.max.z,
        ],
        record_len,
        bytes,
        order,
    })
}

impl Cloud {
    fn record(&self, rank: usize) -> &[u8] {
        let start = self.order[rank] as usize * self.record_len;
        &self.bytes[start..start + self.record_len]
    }
}

fn main() -> anyhow::Result<()> {
    let paths: Vec<String> = std::env::args().skip(1).collect();
    let [a, b] = paths.as_slice() else {
        anyhow::bail!("usage: compare_las <a.las|a.laz> <b.las|b.laz>");
    };
    let (first, second) = (load(Path::new(a))?, load(Path::new(b))?);
    let mut differences = Vec::new();
    if first.count != second.count {
        differences.push(format!(
            "point count {} against {}",
            first.count, second.count
        ));
    }
    if first.format != second.format || first.record_len != second.record_len {
        differences.push(format!(
            "point format {} ({} bytes) against {} ({} bytes)",
            first.format, first.record_len, second.format, second.record_len
        ));
    }
    if first.scale != second.scale || first.offset != second.offset {
        differences.push("scale or offset".to_string());
    }
    if first.bounds != second.bounds {
        differences.push(format!(
            "bounds {:?} against {:?}",
            first.bounds, second.bounds
        ));
    }
    let same_order = first.bytes == second.bytes;
    if differences.is_empty() {
        let unequal =
            (0..first.order.len()).find(|&rank| first.record(rank) != second.record(rank));
        if let Some(rank) = unequal {
            differences.push(format!(
                "point records differ, first at sorted position {rank}"
            ));
        }
    }
    if differences.is_empty() {
        println!(
            "same: {} points, format {}, same header figures, same set of records{}",
            first.count,
            first.format,
            if same_order {
                ", same order"
            } else {
                ", different order"
            }
        );
        Ok(())
    } else {
        for difference in &differences {
            println!("differ: {difference}");
        }
        std::process::exit(1);
    }
}
