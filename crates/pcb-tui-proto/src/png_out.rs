//! PROTOTYPE: Minimal zero-dependency pure-Rust PNG writer for visual parity verification.
//!
//! Writes valid 8-bit RGBA PNGs using uncompressed DEFLATE stored blocks so the prototype crate
//! adds zero external encoding crates to compile-time or dependency-tree measurements.

use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::Path;

use tgk::FrameView;

fn crc32(data: &[u8]) -> u32 {
    let mut crc = 0xffff_ffff_u32;
    for &b in data {
        crc ^= u32::from(b);
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xedb8_8320 & mask);
        }
    }
    !crc
}

fn write_chunk<W: Write>(w: &mut W, tag: &[u8; 4], data: &[u8]) -> io::Result<()> {
    let len = u32::try_from(data.len())
        .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "PNG chunk > 4 GiB"))?;
    w.write_all(&len.to_be_bytes())?;
    w.write_all(tag)?;
    w.write_all(data)?;
    let mut crc_buf = Vec::with_capacity(4 + data.len());
    crc_buf.extend_from_slice(tag);
    crc_buf.extend_from_slice(data);
    w.write_all(&crc32(&crc_buf).to_be_bytes())?;
    Ok(())
}

/// Write a `tgk::FrameView` (converted to straight RGBA8) as an 8-bit RGBA PNG file.
pub fn write_frame_png(path: &Path, view: FrameView<'_>) -> io::Result<()> {
    let width = view.size().width;
    let height = view.size().height;
    let (rgba, _opaque) = view.to_straight_rgba();
    write_rgba8_png(path, width, height, &rgba)
}

/// Write raw straight-alpha `RGBA8` pixels to `path` as an uncompressed PNG.
pub fn write_rgba8_png(path: &Path, width: u32, height: u32, rgba: &[u8]) -> io::Result<()> {
    let row_bytes = width as usize * 4;
    let raw_len = height as usize * (1 + row_bytes);
    let mut raw = Vec::with_capacity(raw_len);
    for y in 0..height as usize {
        raw.push(0u8); // Filter type 0 (None)
        let start = y * row_bytes;
        raw.extend_from_slice(&rgba[start..start + row_bytes]);
    }

    // Wrap raw scanlines in a zlib stream using uncompressed DEFLATE stored blocks (max 65535 B).
    let mut zlib = Vec::with_capacity(raw.len() + (raw.len() / 65_535 + 1) * 5 + 6);
    zlib.push(0x78); // CMF: DEFLATE, 32 KiB window
    zlib.push(0x01); // FLG: no dict, check bits

    let mut offset = 0usize;
    while offset < raw.len() {
        let chunk_len = (raw.len() - offset).min(65_535);
        let is_final = offset + chunk_len == raw.len();
        zlib.push(u8::from(is_final));
        let len_u16 = chunk_len as u16;
        zlib.extend_from_slice(&len_u16.to_le_bytes());
        zlib.extend_from_slice(&(!len_u16).to_le_bytes());
        zlib.extend_from_slice(&raw[offset..offset + chunk_len]);
        offset += chunk_len;
    }

    // Adler-32 over raw uncompressed stream.
    let mut s1: u32 = 1;
    let mut s2: u32 = 0;
    for &b in &raw {
        s1 = (s1 + u32::from(b)) % 65_521;
        s2 = (s2 + s1) % 65_521;
    }
    let adler = (s2 << 16) | s1;
    zlib.extend_from_slice(&adler.to_be_bytes());

    let file = File::create(path)?;
    let mut w = BufWriter::new(file);
    w.write_all(&[137, 80, 78, 71, 13, 10, 26, 10])?;

    let mut ihdr = [0u8; 13];
    ihdr[0..4].copy_from_slice(&width.to_be_bytes());
    ihdr[4..8].copy_from_slice(&height.to_be_bytes());
    ihdr[8] = 8; // bit depth
    ihdr[9] = 6; // color type: RGBA
    ihdr[10] = 0;
    ihdr[11] = 0;
    ihdr[12] = 0;
    write_chunk(&mut w, b"IHDR", &ihdr)?;
    write_chunk(&mut w, b"IDAT", &zlib)?;
    write_chunk(&mut w, b"IEND", &[])?;
    w.flush()?;
    Ok(())
}
