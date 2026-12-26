//! Save and load of a live vote map, and a free-space route prior.
//!
//! [`save`] writes a reader's latest publication; [`load`] rebuilds a `RaySceneWriter<VoteModel>`
//! and its reader holding exactly the same voxels. [`export_free_prior`] writes only the voxels
//! seen free with no hits, optionally on a coarser grid, and [`load_free_prior`] reads that back
//! as a bitset for route costs. [`visit`] streams a saved map's voxels without building a map.
//!
//! # Format, version 1
//!
//! All integers are little-endian.
//!
//! - **Header**, 104 bytes: magic `VOXLMAP\0`; `u16` version; `u8` kind (1 votes, 2 free prior);
//!   `u8` chunk side; `u32` vote unit; `f64` voxel size; `3 × f64` origin; `f64` minimum hits and
//!   `f64` minimum hit share of the blocked rule; `u8` decay kind (0 none, 1 exponential,
//!   2 cap halving), 3 zero bytes, `u64` decay parameter (`keep` as f64 bits, or the cap in votes);
//!   `u64` source generation; `u64` save time (Unix ms); `u32` coarsening factor; `u32` minimum
//!   free voxels per coarse voxel; `u32` CRC-32 of the 100 bytes before it.
//! - **Blocks**: `u32` payload length, `u32` chunk records, `u32` CRC-32 of the payload, then the
//!   payload. A block of length 0 (and 0 records, CRC 0) ends the blocks.
//! - **Trailer**: `u64` chunks, `u64` voxels, `u32` CRC-32 of those 16 bytes. Nothing follows.
//!
//! A chunk record is the chunk key as zigzag LEB128 deltas from the previous record's key (keys
//! strictly ascending; the first is relative to 0, 0, 0); the voxel count; presence as
//! alternating runs (absent, present) in local index order, x fastest. A vote map then has one
//! flag byte (bit 0: every count in the chunk is a whole vote and is stored divided by the unit)
//! and value tokens: `hits << 1 | repeat`, `misses`, and with `repeat` the count of the cells
//! sharing that value minus 2. A free prior has no values: presence is the free set.
//!
//! The file is written to a temporary sibling, synced, then renamed over `path`, so a reader sees
//! the old file or the new one, never a part.

use std::collections::HashMap;
use std::fs::{self, File};
use std::io::{self, BufReader, BufWriter, Read, Write};
use std::path::{Path, PathBuf};

use thiserror::Error;

use super::bits;
use super::config::RaySceneConfig;
use super::error::LiveError;
use super::geometry::{ChunkKey, VoxelGeometry, VoxelKey, chunk_and_local, voxel_from_chunk};
use super::published::{SceneReader, unix_ms};
use super::ray::RaySceneWriter;
use super::votes::{BlockedRule, VoteDecay, VoteModel, Votes, was_updated};

/// The format version this build writes and reads.
pub const FORMAT_VERSION: u16 = 1;
const MAGIC: [u8; 8] = *b"VOXLMAP\0";
pub(crate) const HEADER_LEN: usize = 104;
const HEADER_BODY: usize = HEADER_LEN - 4;
/// Chunk side of a loaded vote map and of every free prior.
const SIDE: usize = 16;
const MAX_BLOCK_BYTES: u32 = 1 << 28;
const MAX_SIDE: u8 = 40;

#[derive(Debug, Error)]
pub enum PersistError {
    #[error("i/o: {0}")]
    Io(#[from] io::Error),
    #[error("not a voxelize map file")]
    BadMagic,
    #[error("map file version {found}; this build reads version {supported}")]
    UnsupportedVersion { found: u16, supported: u16 },
    #[error("checksum mismatch in the {0}")]
    Checksum(&'static str),
    #[error("corrupt map file: {0}")]
    Corrupt(&'static str),
    #[error("map file is truncated")]
    Truncated,
    #[error("file holds a {found:?} map, expected {expected:?}")]
    WrongKind { found: MapKind, expected: MapKind },
    #[error("unsupported: {0}")]
    Unsupported(&'static str),
    #[error("map has more chunks than the configured max_chunks ({max})")]
    TooManyChunks { max: u64 },
    #[error(transparent)]
    Live(#[from] LiveError),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MapKind {
    /// Every observed voxel with its `Votes`.
    Votes,
    /// The voxels seen free with no hits, as a set.
    FreePrior,
}

/// What a file says about the map it holds.
#[derive(Clone, Copy, Debug)]
pub struct MapHeader {
    pub version: u16,
    pub kind: MapKind,
    pub chunk_side: u8,
    /// Grid of the stored voxels: a free prior's is the coarse grid.
    pub geometry: VoxelGeometry,
    pub vote_unit: u32,
    /// The rule the flight used to read the map; stored for inspection, not applied.
    pub blocked: BlockedRule,
    /// The vote model's decay; `load` rebuilds the model with it.
    pub decay: VoteDecay,
    /// Publication generation the file was taken from.
    pub generation: u64,
    pub saved_unix_ms: u64,
    /// Free prior: source voxels per prior voxel edge. 1 for a vote map.
    pub factor: u32,
    /// Free prior: free source voxels a prior voxel needs. 0 for a vote map.
    pub min_free_voxels: u32,
}

#[derive(Clone, Copy, Debug)]
pub struct SaveOptions {
    pub blocked: BlockedRule,
    pub decay: VoteDecay,
    /// Target payload bytes per checksummed block.
    pub block_bytes: usize,
}

impl Default for SaveOptions {
    fn default() -> Self {
        Self {
            blocked: BlockedRule::any_hit(),
            decay: VoteDecay::None,
            block_bytes: 1 << 20,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct FreePriorOptions {
    /// Source voxels per prior voxel edge, 1 to 16.
    pub factor: u32,
    /// A prior voxel is free when none of its source voxels has a hit and at least this many
    /// were seen free (1 to factor³).
    pub min_free_voxels: u32,
    pub block_bytes: usize,
}

impl Default for FreePriorOptions {
    fn default() -> Self {
        Self {
            factor: 1,
            min_free_voxels: 1,
            block_bytes: 1 << 20,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SaveStats {
    pub chunks: u64,
    /// Voxels written: observed voxels for a vote map, free prior voxels for a prior.
    pub voxels: u64,
    pub bytes: u64,
    pub generation: u64,
}

/// Writes the reader's latest publication to `path`. Changes not yet published are not saved.
/// Chunks are encoded one at a time from the snapshot's shared handles, so the map is not copied.
pub fn save(
    path: impl AsRef<Path>,
    reader: &SceneReader<Votes>,
    options: &SaveOptions,
) -> Result<SaveStats, PersistError> {
    let side = reader.chunk_side();
    let snapshot = reader.snapshot_all();
    let header = MapHeader {
        version: FORMAT_VERSION,
        kind: MapKind::Votes,
        chunk_side: side as u8,
        geometry: reader.geometry(),
        vote_unit: Votes::UNIT,
        blocked: options.blocked,
        decay: options.decay,
        generation: snapshot.generation(),
        saved_unix_ms: unix_ms(),
        factor: 1,
        min_free_voxels: 0,
    };
    let volume = (side * side * side) as usize;
    let (chunks, voxels, bytes) = write_atomic(path.as_ref(), |out| {
        out.write_all(&header.encode())?;
        let mut blocks = BlockWriter::new(out, options.block_bytes);
        let mut prev = ChunkKey { x: 0, y: 0, z: 0 };
        let mut locals = Vec::with_capacity(volume);
        let mut values = Vec::with_capacity(volume);
        for (key, chunk) in snapshot.chunks() {
            locals.clear();
            values.clear();
            for (voxel, votes) in chunk.cells(*key) {
                locals.push(chunk_and_local(voxel, side).1);
                values.push(votes);
            }
            if locals.is_empty() {
                continue;
            }
            put_key(&mut blocks.buf, *key, &mut prev);
            put_presence(&mut blocks.buf, &locals);
            put_votes(&mut blocks.buf, &values);
            blocks.end_record(locals.len() as u64)?;
        }
        blocks.finish()
    })?;
    Ok(SaveStats {
        chunks,
        voxels,
        bytes: bytes + HEADER_LEN as u64,
        generation: header.generation,
    })
}

/// A map read back by [`load`]: a writer ready for more rays and a reader on its first publish.
pub struct LoadedMap {
    pub writer: RaySceneWriter<VoteModel>,
    pub reader: SceneReader<Votes>,
    pub header: MapHeader,
    pub chunks: u64,
    pub voxels: u64,
}

/// Reads a vote map saved by [`save`]. `config` sets the new writer's runtime limits (range filter,
/// caps, promotion, journal); geometry and decay come from the file. The voxels are published
/// once before returning.
pub fn load(path: impl AsRef<Path>, config: &RaySceneConfig) -> Result<LoadedMap, PersistError> {
    let mut input = BufReader::with_capacity(1 << 20, File::open(path)?);
    let header = read_header_from(&mut input)?;
    expect_kind(&header, MapKind::Votes)?;
    if header.chunk_side as usize != SIDE {
        return Err(PersistError::Unsupported(
            "loading a map with chunk side other than 16",
        ));
    }
    if header.vote_unit != Votes::UNIT {
        return Err(PersistError::Unsupported(
            "vote unit differs from this build's",
        ));
    }
    let model = VoteModel::new(header.decay)?;
    let decays = header.decay != VoteDecay::None;
    let (mut writer, reader) =
        RaySceneWriter::<VoteModel, SIDE>::open(header.geometry, config, model)?;
    let volume = SIDE * SIDE * SIDE;
    let mut prev = None;
    let mut locals = Vec::with_capacity(volume);
    let mut values = Vec::with_capacity(volume);
    let (chunks, voxels) = read_blocks(&mut input, |cursor| {
        let key = get_key(cursor, &mut prev)?;
        get_presence(cursor, volume, &mut locals)?;
        get_votes(cursor, locals.len(), &mut values)?;
        // A published cell never carries the decay's updated mark; one would be decayed again.
        if decays && values.iter().any(was_updated) {
            return Err(PersistError::Corrupt("vote count out of range"));
        }
        if let Some(max) = config.max_chunks
            && writer.store.chunk_count() >= max
        {
            return Err(PersistError::TooManyChunks { max });
        }
        writer
            .store
            .slot_of(key)
            .ok_or(PersistError::Corrupt("too many chunks"))?;
        let chunk = writer
            .store
            .chunk_mut(key)
            .ok_or(PersistError::Corrupt("chunk missing after insert"))?;
        for (&local, &votes) in locals.iter().zip(&values) {
            chunk.with_local(local, votes, |cell, _| *cell = votes);
        }
        writer.store.add_observed(locals.len() as u64);
        writer.dirty.mark(key);
        Ok(locals.len() as u64)
    })?;
    writer.publish()?;
    Ok(LoadedMap {
        writer,
        reader,
        header,
        chunks,
        voxels,
    })
}

/// Streams every voxel of a saved vote map to `visit`, chunk by chunk in key order, without
/// building a map. For post-flight inspection.
pub fn visit(
    path: impl AsRef<Path>,
    mut visit: impl FnMut(VoxelKey, Votes),
) -> Result<MapHeader, PersistError> {
    let mut input = BufReader::with_capacity(1 << 20, File::open(path)?);
    let header = read_header_from(&mut input)?;
    expect_kind(&header, MapKind::Votes)?;
    let side = i64::from(header.chunk_side);
    let volume = (side * side * side) as usize;
    let mut prev = None;
    let mut locals = Vec::with_capacity(volume);
    let mut values = Vec::with_capacity(volume);
    read_blocks(&mut input, |cursor| {
        let key = get_key(cursor, &mut prev)?;
        get_presence(cursor, volume, &mut locals)?;
        get_votes(cursor, locals.len(), &mut values)?;
        for (&local, &votes) in locals.iter().zip(&values) {
            visit(voxel_from_chunk(key, local, side), votes);
        }
        Ok(locals.len() as u64)
    })?;
    Ok(header)
}

/// Reads and checks a file's header only.
pub fn read_header(path: impl AsRef<Path>) -> Result<MapHeader, PersistError> {
    read_header_from(&mut File::open(path)?)
}

/// Writes the voxels of the reader's latest publication that were seen free with no hits, on a
/// grid `factor` times coarser (same origin). A coarse voxel is free when none of its voxels has
/// a hit and at least `min_free_voxels` were seen free; unseen voxels neither block nor count.
/// This is the multi-flight route prior: free space only, never walls.
pub fn export_free_prior(
    path: impl AsRef<Path>,
    reader: &SceneReader<Votes>,
    options: &FreePriorOptions,
) -> Result<SaveStats, PersistError> {
    let factor = options.factor;
    if !(1..=16).contains(&factor) {
        return Err(PersistError::Unsupported(
            "free prior factor outside 1 to 16",
        ));
    }
    if !(1..=factor.pow(3)).contains(&options.min_free_voxels) {
        return Err(PersistError::Unsupported(
            "min_free_voxels outside 1 to factor³",
        ));
    }
    let side = reader.chunk_side();
    let f = i64::from(factor);
    let span = SIDE as i64 * f;
    if span % side != 0 {
        return Err(PersistError::Unsupported(
            "source chunk side does not divide the prior's",
        ));
    }
    let ratio = span / side;
    let source = reader.geometry();
    let geometry = VoxelGeometry::new(source.origin(), source.voxel_size() * factor as f64)?;
    let snapshot = reader.snapshot_all();
    let chunks = snapshot.chunks();
    let mut order: Vec<(ChunkKey, usize)> = chunks
        .iter()
        .enumerate()
        .map(|(index, (key, _))| {
            let coarse = ChunkKey {
                x: key.x.div_euclid(ratio),
                y: key.y.div_euclid(ratio),
                z: key.z.div_euclid(ratio),
            };
            (coarse, index)
        })
        .collect();
    order.sort_unstable();
    let header = MapHeader {
        version: FORMAT_VERSION,
        kind: MapKind::FreePrior,
        chunk_side: SIDE as u8,
        geometry,
        vote_unit: Votes::UNIT,
        blocked: BlockedRule::any_hit(),
        decay: VoteDecay::None,
        generation: snapshot.generation(),
        saved_unix_ms: unix_ms(),
        factor,
        min_free_voxels: options.min_free_voxels,
    };
    let volume = SIDE * SIDE * SIDE;
    let min_free = options.min_free_voxels;
    let (written, voxels, bytes) = write_atomic(path.as_ref(), |out| {
        out.write_all(&header.encode())?;
        let mut blocks = BlockWriter::new(out, options.block_bytes);
        let mut prev = ChunkKey { x: 0, y: 0, z: 0 };
        let mut free = vec![0u32; volume];
        let mut hit = vec![0u64; volume / 64];
        let mut locals = Vec::with_capacity(volume);
        let mut start = 0;
        while start < order.len() {
            let coarse_key = order[start].0;
            let end = start + order[start..].partition_point(|(key, _)| *key == coarse_key);
            free.fill(0);
            hit.fill(0);
            for &(_, index) in &order[start..end] {
                let (key, chunk) = &chunks[index];
                for (voxel, votes) in chunk.cells(*key) {
                    let coarse = VoxelKey {
                        x: voxel.x.div_euclid(f),
                        y: voxel.y.div_euclid(f),
                        z: voxel.z.div_euclid(f),
                    };
                    let local = chunk_and_local(coarse, SIDE as i64).1 as usize;
                    if votes.hits == 0 {
                        free[local] += 1;
                    } else {
                        bits::set(&mut hit, local);
                    }
                }
            }
            locals.clear();
            locals.extend(
                (0..volume)
                    .filter(|&local| free[local] >= min_free && !bits::test(&hit, local))
                    .map(|local| local as u16),
            );
            if !locals.is_empty() {
                put_key(&mut blocks.buf, coarse_key, &mut prev);
                put_presence(&mut blocks.buf, &locals);
                blocks.end_record(locals.len() as u64)?;
            }
            start = end;
        }
        blocks.finish()
    })?;
    Ok(SaveStats {
        chunks: written,
        voxels,
        bytes: bytes + HEADER_LEN as u64,
        generation: header.generation,
    })
}

/// A free-space route prior read by [`load_free_prior`]: one bit per prior voxel, 512 bytes per
/// 16³ chunk that holds any free voxel.
pub struct FreePrior {
    header: MapHeader,
    chunks: HashMap<ChunkKey, Box<[u64]>>,
    free: u64,
}

pub fn load_free_prior(path: impl AsRef<Path>) -> Result<FreePrior, PersistError> {
    let mut input = BufReader::with_capacity(1 << 20, File::open(path)?);
    let header = read_header_from(&mut input)?;
    expect_kind(&header, MapKind::FreePrior)?;
    if header.chunk_side as usize != SIDE {
        return Err(PersistError::Corrupt("free prior chunk side is not 16"));
    }
    let volume = SIDE * SIDE * SIDE;
    let mut prev = None;
    let mut locals = Vec::with_capacity(volume);
    let mut chunks = HashMap::new();
    let (_, free) = read_blocks(&mut input, |cursor| {
        let key = get_key(cursor, &mut prev)?;
        get_presence(cursor, volume, &mut locals)?;
        let mut words = vec![0u64; volume / 64].into_boxed_slice();
        for &local in &locals {
            bits::set(&mut words, local as usize);
        }
        chunks.insert(key, words);
        Ok(locals.len() as u64)
    })?;
    Ok(FreePrior {
        header,
        chunks,
        free,
    })
}

impl FreePrior {
    pub fn header(&self) -> &MapHeader {
        &self.header
    }

    /// The prior's (coarse) grid.
    pub fn geometry(&self) -> VoxelGeometry {
        self.header.geometry
    }

    pub fn factor(&self) -> u32 {
        self.header.factor
    }

    pub fn free_voxels(&self) -> u64 {
        self.free
    }

    pub fn chunk_count(&self) -> usize {
        self.chunks.len()
    }

    /// Whether the prior voxel `key` (on the prior's grid) was seen free.
    pub fn is_free(&self, key: VoxelKey) -> bool {
        let (chunk, local) = chunk_and_local(key, SIDE as i64);
        self.chunks
            .get(&chunk)
            .is_some_and(|words| bits::test(words, local as usize))
    }

    pub fn is_free_world(&self, world: [f64; 3]) -> Result<bool, LiveError> {
        Ok(self.is_free(self.header.geometry.voxel_key(world)?))
    }

    /// Every free prior voxel, in no particular order.
    pub fn for_each_free(&self, mut visit: impl FnMut(VoxelKey)) {
        for (&chunk, words) in &self.chunks {
            for (word_index, &word) in words.iter().enumerate() {
                let mut remaining = word;
                while remaining != 0 {
                    let local = word_index * 64 + remaining.trailing_zeros() as usize;
                    remaining &= remaining - 1;
                    visit(voxel_from_chunk(chunk, local as u16, SIDE as i64));
                }
            }
        }
    }
}

impl MapHeader {
    fn encode(&self) -> [u8; HEADER_LEN] {
        let mut out = Vec::with_capacity(HEADER_LEN);
        out.extend_from_slice(&MAGIC);
        out.extend_from_slice(&self.version.to_le_bytes());
        out.push(match self.kind {
            MapKind::Votes => 1,
            MapKind::FreePrior => 2,
        });
        out.push(self.chunk_side);
        out.extend_from_slice(&self.vote_unit.to_le_bytes());
        out.extend_from_slice(&self.geometry.voxel_size().to_le_bytes());
        for axis in self.geometry.origin() {
            out.extend_from_slice(&axis.to_le_bytes());
        }
        out.extend_from_slice(&self.blocked.min_hits().to_le_bytes());
        out.extend_from_slice(&self.blocked.min_hit_share().to_le_bytes());
        let (code, parameter) = match self.decay {
            VoteDecay::None => (0u8, 0u64),
            VoteDecay::Exponential { keep } => (1, keep.to_bits()),
            VoteDecay::CapHalving { cap_votes } => (2, u64::from(cap_votes)),
        };
        out.push(code);
        out.extend_from_slice(&[0; 3]);
        out.extend_from_slice(&parameter.to_le_bytes());
        out.extend_from_slice(&self.generation.to_le_bytes());
        out.extend_from_slice(&self.saved_unix_ms.to_le_bytes());
        out.extend_from_slice(&self.factor.to_le_bytes());
        out.extend_from_slice(&self.min_free_voxels.to_le_bytes());
        let crc = crc32(&out);
        out.extend_from_slice(&crc.to_le_bytes());
        out.try_into().expect("header is 104 bytes")
    }

    fn decode(bytes: &[u8; HEADER_LEN]) -> Result<Self, PersistError> {
        if bytes[..8] != MAGIC {
            return Err(PersistError::BadMagic);
        }
        let version = u16::from_le_bytes([bytes[8], bytes[9]]);
        if version != FORMAT_VERSION {
            return Err(PersistError::UnsupportedVersion {
                found: version,
                supported: FORMAT_VERSION,
            });
        }
        if crc32(&bytes[..HEADER_BODY]) != le_u32(bytes, HEADER_BODY) {
            return Err(PersistError::Checksum("header"));
        }
        let kind = match bytes[10] {
            1 => MapKind::Votes,
            2 => MapKind::FreePrior,
            _ => return Err(PersistError::Corrupt("unknown map kind")),
        };
        let chunk_side = bytes[11];
        if chunk_side == 0 || chunk_side > MAX_SIDE {
            return Err(PersistError::Corrupt("chunk side"));
        }
        let origin = [le_f64(bytes, 24), le_f64(bytes, 32), le_f64(bytes, 40)];
        let geometry = VoxelGeometry::new(origin, le_f64(bytes, 16))?;
        let blocked = BlockedRule::new(le_f64(bytes, 48), le_f64(bytes, 56))?;
        let parameter = le_u64(bytes, 68);
        let decay = match bytes[64] {
            0 => VoteDecay::None,
            1 => VoteDecay::Exponential {
                keep: f64::from_bits(parameter),
            },
            2 => VoteDecay::CapHalving {
                cap_votes: u32::try_from(parameter)
                    .map_err(|_| PersistError::Corrupt("decay cap"))?,
            },
            _ => return Err(PersistError::Corrupt("unknown decay")),
        };
        VoteModel::new(decay)?;
        Ok(Self {
            version,
            kind,
            chunk_side,
            geometry,
            vote_unit: le_u32(bytes, 12),
            blocked,
            decay,
            generation: le_u64(bytes, 76),
            saved_unix_ms: le_u64(bytes, 84),
            factor: le_u32(bytes, 92),
            min_free_voxels: le_u32(bytes, 96),
        })
    }
}

fn expect_kind(header: &MapHeader, expected: MapKind) -> Result<(), PersistError> {
    if header.kind == expected {
        Ok(())
    } else {
        Err(PersistError::WrongKind {
            found: header.kind,
            expected,
        })
    }
}

fn read_header_from(input: &mut impl Read) -> Result<MapHeader, PersistError> {
    let mut bytes = [0u8; HEADER_LEN];
    read_exact(input, &mut bytes)?;
    MapHeader::decode(&bytes)
}

fn read_exact(input: &mut impl Read, buf: &mut [u8]) -> Result<(), PersistError> {
    input.read_exact(buf).map_err(|err| match err.kind() {
        io::ErrorKind::UnexpectedEof => PersistError::Truncated,
        _ => PersistError::Io(err),
    })
}

fn le_u32(bytes: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(bytes[at..at + 4].try_into().unwrap())
}

fn le_u64(bytes: &[u8], at: usize) -> u64 {
    u64::from_le_bytes(bytes[at..at + 8].try_into().unwrap())
}

fn le_f64(bytes: &[u8], at: usize) -> f64 {
    f64::from_bits(le_u64(bytes, at))
}

fn temp_path(path: &Path) -> PathBuf {
    let mut name = path.file_name().unwrap_or_default().to_os_string();
    name.push(".tmp");
    path.with_file_name(name)
}

/// Runs `body` on a buffered temporary sibling of `path`, syncs it, and renames it over `path`.
fn write_atomic<T>(
    path: &Path,
    body: impl FnOnce(&mut BufWriter<File>) -> io::Result<T>,
) -> Result<T, PersistError> {
    let temp = temp_path(path);
    let written = (|| {
        let mut out = BufWriter::with_capacity(1 << 20, File::create(&temp)?);
        let value = body(&mut out)?;
        let file = out.into_inner().map_err(|err| err.into_error())?;
        file.sync_all()?;
        Ok::<T, io::Error>(value)
    })();
    match written {
        Ok(value) => {
            fs::rename(&temp, path)?;
            if let Some(parent) = path.parent()
                && let Ok(dir) = File::open(if parent.as_os_str().is_empty() {
                    Path::new(".")
                } else {
                    parent
                })
            {
                let _ = dir.sync_all();
            }
            Ok(value)
        }
        Err(err) => {
            let _ = fs::remove_file(&temp);
            Err(err.into())
        }
    }
}

struct BlockWriter<'a, W: Write> {
    out: &'a mut W,
    buf: Vec<u8>,
    target: usize,
    block_records: u32,
    chunks: u64,
    voxels: u64,
    bytes: u64,
}

impl<'a, W: Write> BlockWriter<'a, W> {
    fn new(out: &'a mut W, target: usize) -> Self {
        let target = target.clamp(1, MAX_BLOCK_BYTES as usize / 2);
        Self {
            out,
            buf: Vec::with_capacity(target + (1 << 16)),
            target,
            block_records: 0,
            chunks: 0,
            voxels: 0,
            bytes: 0,
        }
    }

    fn end_record(&mut self, voxels: u64) -> io::Result<()> {
        self.block_records += 1;
        self.chunks += 1;
        self.voxels += voxels;
        if self.buf.len() >= self.target {
            self.flush_block()?;
        }
        Ok(())
    }

    fn flush_block(&mut self) -> io::Result<()> {
        if self.block_records == 0 {
            return Ok(());
        }
        let mut head = [0u8; 12];
        head[..4].copy_from_slice(&(self.buf.len() as u32).to_le_bytes());
        head[4..8].copy_from_slice(&self.block_records.to_le_bytes());
        head[8..].copy_from_slice(&crc32(&self.buf).to_le_bytes());
        self.out.write_all(&head)?;
        self.out.write_all(&self.buf)?;
        self.bytes += 12 + self.buf.len() as u64;
        self.buf.clear();
        self.block_records = 0;
        Ok(())
    }

    /// Writes the last block, the end mark and the trailer: (chunks, voxels, bytes after the header).
    fn finish(mut self) -> io::Result<(u64, u64, u64)> {
        self.flush_block()?;
        self.out.write_all(&[0u8; 12])?;
        let mut trailer = [0u8; 20];
        trailer[..8].copy_from_slice(&self.chunks.to_le_bytes());
        trailer[8..16].copy_from_slice(&self.voxels.to_le_bytes());
        let crc = crc32(&trailer[..16]);
        trailer[16..].copy_from_slice(&crc.to_le_bytes());
        self.out.write_all(&trailer)?;
        self.out.flush()?;
        Ok((self.chunks, self.voxels, self.bytes + 32))
    }
}

/// Reads blocks until the end mark, calling `record` once per chunk record, then checks the
/// trailer. Returns (chunks, voxels).
fn read_blocks(
    input: &mut impl Read,
    mut record: impl FnMut(&mut Cursor<'_>) -> Result<u64, PersistError>,
) -> Result<(u64, u64), PersistError> {
    let mut payload = Vec::new();
    let mut chunks = 0u64;
    let mut voxels = 0u64;
    loop {
        let mut head = [0u8; 12];
        read_exact(input, &mut head)?;
        let length = le_u32(&head, 0);
        let records = le_u32(&head, 4);
        let crc = le_u32(&head, 8);
        if length == 0 {
            if records != 0 || crc != 0 {
                return Err(PersistError::Corrupt("end mark"));
            }
            break;
        }
        if length > MAX_BLOCK_BYTES || records == 0 {
            return Err(PersistError::Corrupt("block header"));
        }
        payload.resize(length as usize, 0);
        read_exact(input, &mut payload)?;
        if crc32(&payload) != crc {
            return Err(PersistError::Checksum("block"));
        }
        let mut cursor = Cursor {
            data: &payload,
            at: 0,
        };
        for _ in 0..records {
            voxels += record(&mut cursor)?;
            chunks += 1;
        }
        if cursor.at != payload.len() {
            return Err(PersistError::Corrupt("block length"));
        }
    }
    let mut trailer = [0u8; 20];
    read_exact(input, &mut trailer)?;
    if crc32(&trailer[..16]) != le_u32(&trailer, 16) {
        return Err(PersistError::Checksum("trailer"));
    }
    if le_u64(&trailer, 0) != chunks || le_u64(&trailer, 8) != voxels {
        return Err(PersistError::Corrupt("chunk or voxel count"));
    }
    let mut extra = [0u8; 1];
    if input.read(&mut extra)? != 0 {
        return Err(PersistError::Corrupt("data after the trailer"));
    }
    Ok((chunks, voxels))
}

struct Cursor<'a> {
    data: &'a [u8],
    at: usize,
}

impl Cursor<'_> {
    fn byte(&mut self) -> Result<u8, PersistError> {
        let byte = *self
            .data
            .get(self.at)
            .ok_or(PersistError::Corrupt("record runs past its block"))?;
        self.at += 1;
        Ok(byte)
    }

    fn varint(&mut self) -> Result<u64, PersistError> {
        let mut value = 0u64;
        let mut shift = 0;
        loop {
            let byte = self.byte()?;
            if shift == 63 && byte > 1 {
                return Err(PersistError::Corrupt("varint overflow"));
            }
            value |= u64::from(byte & 0x7f) << shift;
            if byte & 0x80 == 0 {
                return Ok(value);
            }
            shift += 7;
            if shift > 63 {
                return Err(PersistError::Corrupt("varint overflow"));
            }
        }
    }
}

fn put_varint(buf: &mut Vec<u8>, mut value: u64) {
    while value >= 0x80 {
        buf.push(value as u8 | 0x80);
        value >>= 7;
    }
    buf.push(value as u8);
}

fn zigzag(value: i64) -> u64 {
    ((value << 1) ^ (value >> 63)) as u64
}

fn unzigzag(value: u64) -> i64 {
    (value >> 1) as i64 ^ -((value & 1) as i64)
}

fn put_key(buf: &mut Vec<u8>, key: ChunkKey, prev: &mut ChunkKey) {
    put_varint(buf, zigzag(key.x.wrapping_sub(prev.x)));
    put_varint(buf, zigzag(key.y.wrapping_sub(prev.y)));
    put_varint(buf, zigzag(key.z.wrapping_sub(prev.z)));
    *prev = key;
}

fn get_key(cursor: &mut Cursor<'_>, prev: &mut Option<ChunkKey>) -> Result<ChunkKey, PersistError> {
    let base = prev.unwrap_or(ChunkKey { x: 0, y: 0, z: 0 });
    let key = ChunkKey {
        x: base.x.wrapping_add(unzigzag(cursor.varint()?)),
        y: base.y.wrapping_add(unzigzag(cursor.varint()?)),
        z: base.z.wrapping_add(unzigzag(cursor.varint()?)),
    };
    if prev.is_some_and(|prev| key <= prev) {
        return Err(PersistError::Corrupt("chunk keys out of order"));
    }
    *prev = Some(key);
    Ok(key)
}

/// `locals` ascending, no repeats.
fn put_presence(buf: &mut Vec<u8>, locals: &[u16]) {
    put_varint(buf, locals.len() as u64);
    let mut next = 0u32;
    let mut index = 0;
    while index < locals.len() {
        let start = u32::from(locals[index]);
        let mut end = start + 1;
        index += 1;
        while index < locals.len() && u32::from(locals[index]) == end {
            end += 1;
            index += 1;
        }
        put_varint(buf, u64::from(start - next));
        put_varint(buf, u64::from(end - start));
        next = end;
    }
}

fn get_presence(
    cursor: &mut Cursor<'_>,
    volume: usize,
    locals: &mut Vec<u16>,
) -> Result<(), PersistError> {
    let count = cursor.varint()?;
    if count == 0 || count > volume as u64 {
        return Err(PersistError::Corrupt("voxel count"));
    }
    locals.clear();
    let mut next = 0u64;
    while (locals.len() as u64) < count {
        let gap = cursor.varint()?;
        let run = cursor.varint()?;
        let start = next.saturating_add(gap);
        let end = start.saturating_add(run);
        if run == 0 || end > volume as u64 || locals.len() as u64 + run > count {
            return Err(PersistError::Corrupt("presence runs"));
        }
        locals.extend((start..end).map(|local| local as u16));
        next = end;
    }
    Ok(())
}

fn put_votes(buf: &mut Vec<u8>, values: &[Votes]) {
    let whole = values
        .iter()
        .all(|votes| votes.hits % Votes::UNIT == 0 && votes.misses % Votes::UNIT == 0);
    buf.push(u8::from(whole));
    let scale = if whole { Votes::UNIT } else { 1 };
    let mut index = 0;
    while index < values.len() {
        let votes = values[index];
        let mut run = 1;
        while index + run < values.len() && values[index + run] == votes {
            run += 1;
        }
        let repeat = u64::from(run > 1);
        put_varint(buf, u64::from(votes.hits / scale) << 1 | repeat);
        put_varint(buf, u64::from(votes.misses / scale));
        if run > 1 {
            put_varint(buf, run as u64 - 2);
        }
        index += run;
    }
}

fn get_votes(
    cursor: &mut Cursor<'_>,
    count: usize,
    values: &mut Vec<Votes>,
) -> Result<(), PersistError> {
    values.clear();
    let scale = match cursor.byte()? {
        0 => 1,
        1 => Votes::UNIT,
        _ => return Err(PersistError::Corrupt("vote flags")),
    };
    let out_of_range = PersistError::Corrupt("vote count out of range");
    while values.len() < count {
        let token = cursor.varint()?;
        let misses = cursor.varint()?;
        let run = if token & 1 == 1 {
            cursor.varint()?.saturating_add(2)
        } else {
            1
        };
        if run > (count - values.len()) as u64 {
            return Err(PersistError::Corrupt("vote runs"));
        }
        let scaled = |value: u64| u32::try_from(value).ok().and_then(|v| v.checked_mul(scale));
        let (Some(hits), Some(misses)) = (scaled(token >> 1), scaled(misses)) else {
            return Err(out_of_range);
        };
        values.extend(std::iter::repeat_n(Votes { hits, misses }, run as usize));
    }
    Ok(())
}

const CRC_TABLE: [u32; 256] = {
    let mut table = [0u32; 256];
    let mut index = 0;
    while index < 256 {
        let mut crc = index as u32;
        let mut bit = 0;
        while bit < 8 {
            crc = if crc & 1 != 0 {
                0xEDB8_8320 ^ (crc >> 1)
            } else {
                crc >> 1
            };
            bit += 1;
        }
        table[index] = crc;
        index += 1;
    }
    table
};

/// CRC-32 (IEEE 802.3, as zlib and PNG).
fn crc32(data: &[u8]) -> u32 {
    let mut crc = !0u32;
    for &byte in data {
        crc = CRC_TABLE[((crc ^ u32::from(byte)) & 0xff) as usize] ^ (crc >> 8);
    }
    !crc
}

#[cfg(test)]
mod tests;
