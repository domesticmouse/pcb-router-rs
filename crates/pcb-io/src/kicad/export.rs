//! Surgical `.kicad_pcb` S-expression exporter with `StripForRefill` zone handling.

use std::collections::{HashMap, HashSet};
use std::fmt::Write as _;
use std::fs;
use std::path::Path;

use pcb_core::{Board, LayerId, NetId, Nm, Point, RoutingSolution, ViaKind};

use crate::sexpr::{SExprError, line_number, skip_sexpr, skip_ws_and_comments};

use super::{KicadError, KicadMetadata, KicadNetEncoding, KicadUuidStyle};

/// Options controlling surgical `.kicad_pcb` write-back behavior.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct KicadExportOptions {
    /// Strip stale `(filled_polygon ...)` blocks and the `yes` token from `(fill yes ...)`
    /// on non-**Keepout**, non-**Teardrop** copper `(zone ...)` blocks so KiCad refills them cleanly.
    pub strip_zone_fills: bool,
    /// Strip stale top-level **Teardrop** `(zone ... (attr (teardrop ...)))` blocks.
    pub strip_teardrops: bool,
}

impl Default for KicadExportOptions {
    fn default() -> Self {
        Self {
            strip_zone_fills: true,
            strip_teardrops: true,
        }
    }
}

/// Surgically patch `source_pcb` with routed tracks and vias from `solution`, preserving all
/// non-routing top-level blocks byte-for-byte.
pub fn export_kicad_pcb_str(
    source_pcb: &str,
    board: &Board,
    solution: &RoutingSolution,
    metadata: &KicadMetadata,
    options: &KicadExportOptions,
) -> Result<String, KicadError> {
    let emitted = serialize_routing_primitives(board, solution, metadata)?;
    let copper_layer_names: HashSet<&str> =
        metadata.layer_names.values().map(String::as_str).collect();

    let trimmed = skip_ws_and_comments(source_pcb);
    if !trimmed.starts_with('(') {
        return Err(KicadError::InvalidFormat(
            "expected root '(' at start of .kicad_pcb".into(),
        ));
    }
    let mut rest = &trimmed[1..];
    let root_tag = skip_sexpr_in(source_pcb, &mut rest)?;
    if root_tag != "kicad_pcb" {
        return Err(KicadError::InvalidFormat(format!(
            "expected root tag 'kicad_pcb', found '{root_tag}'"
        )));
    }

    let mut out = String::with_capacity(source_pcb.len() + emitted.len());
    let header_end = offset_in(source_pcb, rest);
    out.push_str(&source_pcb[..header_end]);

    let (tail_gap, after_root) = loop {
        let gap_start = offset_in(source_pcb, rest);
        let next = skip_ws_and_comments(rest);
        if next.is_empty() {
            return Err(SExprError {
                line: line_number(source_pcb, next),
                message: "1 unclosed '(' at end of file".into(),
            }
            .into());
        }
        if let Some(after_close) = next.strip_prefix(')') {
            let trailing = skip_ws_and_comments(after_close);
            if !trailing.is_empty() {
                return Err(SExprError {
                    line: line_number(source_pcb, trailing),
                    message: "unexpected trailing top-level expression".into(),
                }
                .into());
            }
            let close_offset = offset_in(source_pcb, next);
            break (&source_pcb[gap_start..close_offset], next);
        }

        let expr_start = offset_in(source_pcb, next);
        let child_slice = skip_sexpr_in(source_pcb, &mut rest)?;
        let gap = &source_pcb[gap_start..expr_start];

        match list_tag(child_slice) {
            Some("segment" | "arc" | "via") => {
                push_gap_comments(&mut out, gap);
            }
            Some("zone") => match classify_zone(source_pcb, child_slice, &copper_layer_names)? {
                ZoneClass::Keepout | ZoneClass::NonCopper => {
                    out.push_str(gap);
                    out.push_str(child_slice);
                }
                ZoneClass::Teardrop => {
                    if options.strip_teardrops {
                        push_gap_comments(&mut out, gap);
                    } else {
                        out.push_str(gap);
                        out.push_str(child_slice);
                    }
                }
                ZoneClass::CopperZone => {
                    out.push_str(gap);
                    if options.strip_zone_fills {
                        strip_zone_for_refill(source_pcb, child_slice, &mut out)?;
                    } else {
                        out.push_str(child_slice);
                    }
                }
            },
            _ => {
                out.push_str(gap);
                out.push_str(child_slice);
            }
        }
    };

    if !emitted.is_empty() {
        out.push_str(&emitted);
        if !tail_gap.contains('\n') {
            out.push('\n');
        }
    }
    out.push_str(tail_gap);
    out.push_str(after_root);

    Ok(out)
}

/// Surgically patch `source_pcb` with routed tracks and vias from `solution` and write the
/// result to `path`.
pub fn export_kicad_pcb_file(
    path: &Path,
    source_pcb: &str,
    board: &Board,
    solution: &RoutingSolution,
    metadata: &KicadMetadata,
    options: &KicadExportOptions,
) -> Result<(), KicadError> {
    let patched = export_kicad_pcb_str(source_pcb, board, solution, metadata, options)?;
    fs::write(path, patched)
        .map_err(|e| KicadError::Io(format!("failed to write {}: {e}", path.display())))
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum ZoneClass {
    Keepout,
    Teardrop,
    CopperZone,
    NonCopper,
}

fn classify_zone(
    source_pcb: &str,
    zone_slice: &str,
    copper_layer_names: &HashSet<&str>,
) -> Result<ZoneClass, KicadError> {
    let mut rest = list_body(source_pcb, zone_slice)?;
    let mut is_teardrop = false;
    let mut targets_copper = false;
    loop {
        let next = skip_ws_and_comments(rest);
        if next.is_empty() || next.starts_with(')') {
            break;
        }
        let child = skip_sexpr_in(source_pcb, &mut rest)?;
        match list_tag(child) {
            Some("keepout") => return Ok(ZoneClass::Keepout),
            Some("attr") if attr_has_teardrop(source_pcb, child)? => {
                is_teardrop = true;
            }
            Some("layer" | "layers")
                if zone_layers_target_copper(source_pcb, child, copper_layer_names)? =>
            {
                targets_copper = true;
            }
            _ => {}
        }
    }
    if is_teardrop {
        Ok(ZoneClass::Teardrop)
    } else if targets_copper {
        Ok(ZoneClass::CopperZone)
    } else {
        Ok(ZoneClass::NonCopper)
    }
}

fn zone_layers_target_copper(
    source_pcb: &str,
    layer_expr: &str,
    copper_layer_names: &HashSet<&str>,
) -> Result<bool, KicadError> {
    let mut rest = list_body(source_pcb, layer_expr)?;
    loop {
        let next = skip_ws_and_comments(rest);
        if next.is_empty() || next.starts_with(')') {
            break;
        }
        let tok = skip_sexpr_in(source_pcb, &mut rest)?;
        let name = unquote_simple_atom(tok);
        if name == "*.Cu" || name == "F&B.Cu" || copper_layer_names.contains(name) {
            return Ok(true);
        }
    }
    Ok(false)
}

fn unquote_simple_atom(tok: &str) -> &str {
    tok.strip_prefix('"')
        .and_then(|s| s.strip_suffix('"'))
        .unwrap_or(tok)
}

fn attr_has_teardrop(source_pcb: &str, attr_slice: &str) -> Result<bool, KicadError> {
    let mut rest = list_body(source_pcb, attr_slice)?;
    loop {
        let next = skip_ws_and_comments(rest);
        if next.is_empty() || next.starts_with(')') {
            break;
        }
        let child = skip_sexpr_in(source_pcb, &mut rest)?;
        if list_tag(child) == Some("teardrop") {
            return Ok(true);
        }
    }
    Ok(false)
}

fn strip_zone_for_refill(
    source_pcb: &str,
    zone_slice: &str,
    out: &mut String,
) -> Result<(), KicadError> {
    let mut rest = list_body(source_pcb, zone_slice)?;
    let header_end = offset_in(zone_slice, rest);
    out.push_str(&zone_slice[..header_end]);

    loop {
        let gap_start = offset_in(zone_slice, rest);
        let next = skip_ws_and_comments(rest);
        if next.is_empty() || next.starts_with(')') {
            out.push_str(&zone_slice[gap_start..]);
            return Ok(());
        }
        let expr_start = offset_in(zone_slice, next);
        let child = skip_sexpr_in(source_pcb, &mut rest)?;
        let gap = &zone_slice[gap_start..expr_start];

        match list_tag(child) {
            Some("filled_polygon") => {
                push_gap_comments(out, gap);
            }
            Some("fill") => {
                out.push_str(gap);
                strip_fill_yes(source_pcb, child, out)?;
            }
            _ => {
                out.push_str(gap);
                out.push_str(child);
            }
        }
    }
}

fn strip_fill_yes(source_pcb: &str, fill_slice: &str, out: &mut String) -> Result<(), KicadError> {
    let after_tag = list_body(source_pcb, fill_slice)?;
    let mut peek = after_tag;
    let trimmed = skip_ws_and_comments(peek);
    if !trimmed.is_empty()
        && !trimmed.starts_with(')')
        && let Ok(first_tok) = skip_sexpr(&mut peek)
        && first_tok == "yes"
    {
        let tag_end = offset_in(fill_slice, after_tag);
        let after_yes = offset_in(fill_slice, peek);
        out.push_str(&fill_slice[..tag_end]);
        out.push_str(&fill_slice[after_yes..]);
        return Ok(());
    }
    out.push_str(fill_slice);
    Ok(())
}

fn skip_sexpr_in<'a>(source_pcb: &str, rest: &mut &'a str) -> Result<&'a str, KicadError> {
    let base_line = line_number(source_pcb, rest);
    skip_sexpr(rest).map_err(|mut err| {
        err.line = base_line + err.line.saturating_sub(1);
        KicadError::SExpr(err)
    })
}

fn list_body<'a>(source_pcb: &str, slice: &'a str) -> Result<&'a str, KicadError> {
    let Some(mut rest) = slice.strip_prefix('(') else {
        return Err(KicadError::InvalidFormat(
            "expected parenthesized list".into(),
        ));
    };
    let _tag = skip_sexpr_in(source_pcb, &mut rest)?;
    Ok(rest)
}

fn list_tag(slice: &str) -> Option<&str> {
    let mut rest = slice.strip_prefix('(')?;
    let trimmed = skip_ws_and_comments(rest);
    if trimmed.is_empty() || trimmed.starts_with(')') || trimmed.starts_with('(') {
        return None;
    }
    skip_sexpr(&mut rest).ok()
}

fn offset_in(parent: &str, sub: &str) -> usize {
    sub.as_ptr() as usize - parent.as_ptr() as usize
}

fn push_gap_comments(out: &mut String, gap: &str) {
    if !gap.contains('#') {
        return;
    }
    if gap.starts_with('\n') && !out.ends_with('\n') {
        out.push('\n');
    }
    for line in gap.split_inclusive('\n') {
        if line.contains('#') {
            out.push_str(line);
        }
    }
}

enum ResolvedNet<'a> {
    Integer(u32),
    Name(&'a str),
}

fn serialize_routing_primitives(
    board: &Board,
    solution: &RoutingSolution,
    metadata: &KicadMetadata,
) -> Result<String, KicadError> {
    let net_name_by_id: HashMap<NetId, &str> =
        board.nets.iter().map(|n| (n.id, n.name.as_str())).collect();

    let (top_layer, bottom_layer) = match (board.layers.first(), board.layers.last()) {
        (Some(top), Some(bottom)) => (top.id, bottom.id),
        _ if !solution.vias.is_empty() => {
            return Err(KicadError::Export(
                "cannot export vias: board has no copper layers".into(),
            ));
        }
        _ => (LayerId::TOP, LayerId::TOP),
    };

    let mut out = String::with_capacity((solution.tracks.len() + solution.vias.len()) * 112);
    let mut track_dups: HashMap<TrackKey<'_>, u32> = HashMap::new();
    let mut via_dups: HashMap<ViaKey<'_>, u32> = HashMap::new();

    for track in &solution.tracks {
        let (net_name, net_token) =
            resolve_net(track.net, &net_name_by_id, &metadata.net_encoding)?;
        let layer_name = resolve_layer(track.layer, metadata)?;
        let key = TrackKey {
            net_name,
            layer_name,
            start: track.start,
            end: track.end,
            width: track.width,
        };
        let dup_idx = next_dup_index(&mut track_dups, key);
        let uuid = track_uuid(&key, dup_idx);
        let (x1, y1) = metadata.coord_transform.to_kicad_mm(track.start);
        let (x2, y2) = metadata.coord_transform.to_kicad_mm(track.end);

        out.push_str("\n\t(segment (start ");
        write_mm(&mut out, x1);
        out.push(' ');
        write_mm(&mut out, y1);
        out.push_str(") (end ");
        write_mm(&mut out, x2);
        out.push(' ');
        write_mm(&mut out, y2);
        out.push_str(") (width ");
        write_mm(&mut out, track.width.as_mm());
        out.push_str(") (layer ");
        write_quoted_sexpr(&mut out, layer_name);
        out.push_str(") ");
        write_net_token(&mut out, net_token);
        out.push(' ');
        write_uuid_token(&mut out, metadata.uuid_style, &uuid);
        out.push(')');
    }

    for via in &solution.vias {
        let (net_name, net_token) = resolve_net(via.net, &net_name_by_id, &metadata.net_encoding)?;
        let lo = via.start_layer.min(via.end_layer);
        let hi = via.start_layer.max(via.end_layer);
        let lo_name = resolve_layer(lo, metadata)?;
        let hi_name = resolve_layer(hi, metadata)?;
        let is_blind = via.kind == ViaKind::Standard && !via.is_through(top_layer, bottom_layer);
        let key = ViaKey {
            net_name,
            lo_name,
            hi_name,
            position: via.position,
            diameter: via.diameter,
            drill: via.drill,
            kind: via.kind,
            is_blind,
            remove_unused_layers: via.remove_unused_layers,
            keep_end_layers: via.keep_end_layers,
        };
        let dup_idx = next_dup_index(&mut via_dups, key);
        let uuid = via_uuid(&key, dup_idx);
        let (vx, vy) = metadata.coord_transform.to_kicad_mm(via.position);

        match via.kind {
            ViaKind::Micro => out.push_str("\n\t(via micro (at "),
            ViaKind::Standard if is_blind => out.push_str("\n\t(via blind (at "),
            ViaKind::Standard => out.push_str("\n\t(via (at "),
        }
        write_mm(&mut out, vx);
        out.push(' ');
        write_mm(&mut out, vy);
        out.push_str(") (size ");
        write_mm(&mut out, via.diameter.as_mm());
        out.push_str(") (drill ");
        write_mm(&mut out, via.drill.as_mm());
        out.push_str(") (layers ");
        write_quoted_sexpr(&mut out, lo_name);
        out.push(' ');
        write_quoted_sexpr(&mut out, hi_name);
        out.push(')');
        if via.remove_unused_layers {
            out.push_str(" (remove_unused_layers yes)");
        }
        if via.keep_end_layers {
            out.push_str(" (keep_end_layers yes)");
        }
        out.push(' ');
        write_net_token(&mut out, net_token);
        if let Some(prot) = via.protection {
            out.push_str(" (tenting (front ");
            out.push_str(if prot.tented_front { "yes" } else { "no" });
            out.push_str(") (back ");
            out.push_str(if prot.tented_back { "yes" } else { "no" });
            out.push_str(")) (capping ");
            out.push_str(if prot.capped { "yes" } else { "no" });
            out.push_str(") (filling ");
            out.push_str(if prot.filled { "yes" } else { "no" });
            out.push(')');
        }
        out.push(' ');
        write_uuid_token(&mut out, metadata.uuid_style, &uuid);
        out.push(')');
    }

    Ok(out)
}

fn resolve_net<'a>(
    net_id: NetId,
    net_name_by_id: &HashMap<NetId, &'a str>,
    encoding: &KicadNetEncoding,
) -> Result<(&'a str, ResolvedNet<'a>), KicadError> {
    let &net_name = net_name_by_id
        .get(&net_id)
        .ok_or_else(|| KicadError::Export(format!("net {net_id} not found in board.nets")))?;
    let token = match encoding {
        KicadNetEncoding::ByName => ResolvedNet::Name(net_name),
        KicadNetEncoding::IntegerIds(map) => {
            let &k_num = map.get(net_name).ok_or_else(|| {
                KicadError::Export(format!(
                    "net '{net_name}' ({net_id}) missing from KiCad integer net table"
                ))
            })?;
            ResolvedNet::Integer(k_num)
        }
    };
    Ok((net_name, token))
}

fn resolve_layer(layer: LayerId, metadata: &KicadMetadata) -> Result<&str, KicadError> {
    metadata
        .layer_names
        .get(&layer)
        .map(String::as_str)
        .ok_or_else(|| KicadError::Export(format!("unmapped copper layer {layer}")))
}

fn write_net_token(out: &mut String, token: ResolvedNet<'_>) {
    match token {
        ResolvedNet::Integer(id) => {
            let _ = write!(out, "(net {id})");
        }
        ResolvedNet::Name(name) => {
            out.push_str("(net ");
            write_quoted_sexpr(out, name);
            out.push(')');
        }
    }
}

fn write_uuid_token(out: &mut String, style: KicadUuidStyle, uuid: &str) {
    match style {
        KicadUuidStyle::Tstamp => {
            out.push_str("(tstamp ");
            out.push_str(uuid);
            out.push(')');
        }
        KicadUuidStyle::Uuid => {
            out.push_str("(uuid \"");
            out.push_str(uuid);
            out.push_str("\")");
        }
    }
}

fn write_quoted_sexpr(out: &mut String, value: &str) {
    out.push('"');
    for ch in value.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            other => out.push(other),
        }
    }
    out.push('"');
}

/// Format a millimeter coordinate cleanly without IEEE-754 representation noise while
/// preserving sub-nanometer precision when post-expansion origins are fractional.
fn write_mm(out: &mut String, mm: f64) {
    const SCALE: f64 = 1_000_000_000.0;
    const SCALE_I128: i128 = 1_000_000_000;
    let scaled = (mm * SCALE).round();
    if scaled.is_finite() && scaled.abs() < 1e18 {
        let pm = scaled as i128;
        if pm == 0 {
            out.push('0');
            return;
        }
        if pm < 0 {
            out.push('-');
        }
        let abs_pm = pm.unsigned_abs();
        let whole = abs_pm / (SCALE_I128 as u128);
        let frac = abs_pm % (SCALE_I128 as u128);
        let _ = write!(out, "{whole}");
        if frac != 0 {
            let mut buf = [0u8; 9];
            let mut rem = frac;
            for idx in (0..9).rev() {
                buf[idx] = b'0' + (rem % 10) as u8;
                rem /= 10;
            }
            let mut end = 9;
            while end > 0 && buf[end - 1] == b'0' {
                end -= 1;
            }
            out.push('.');
            for &b in &buf[..end] {
                out.push(b as char);
            }
        }
    } else {
        let _ = write!(out, "{mm}");
    }
}

#[derive(Copy, Clone, Hash, PartialEq, Eq)]
struct TrackKey<'a> {
    net_name: &'a str,
    layer_name: &'a str,
    start: Point,
    end: Point,
    width: Nm,
}

#[derive(Copy, Clone, Hash, PartialEq, Eq)]
struct ViaKey<'a> {
    net_name: &'a str,
    lo_name: &'a str,
    hi_name: &'a str,
    position: Point,
    diameter: Nm,
    drill: Nm,
    kind: ViaKind,
    is_blind: bool,
    remove_unused_layers: bool,
    keep_end_layers: bool,
}

fn next_dup_index<K: std::hash::Hash + Eq>(map: &mut HashMap<K, u32>, key: K) -> u32 {
    let entry = map.entry(key).or_insert(0);
    let idx = *entry;
    *entry = entry.saturating_add(1);
    idx
}

/// Fixed RFC 4122 v5 namespace UUID for `pcb-router-rs` exported KiCad primitives.
const PCB_ROUTER_UUID_NAMESPACE: [u8; 16] = [
    0x6b, 0xa7, 0xb8, 0x10, 0x9d, 0xad, 0x11, 0xd1, 0x80, 0xb4, 0x00, 0xc0, 0x4f, 0xd4, 0x30, 0xc8,
];

fn track_uuid(key: &TrackKey<'_>, dup_idx: u32) -> String {
    let mut sha = Sha1::new();
    sha.update(&PCB_ROUTER_UUID_NAMESPACE);
    sha.update(b"pcb-router-rs:segment");
    sha.update_str(key.net_name);
    sha.update_str(key.layer_name);
    sha.update(&key.start.x.0.to_le_bytes());
    sha.update(&key.start.y.0.to_le_bytes());
    sha.update(&key.end.x.0.to_le_bytes());
    sha.update(&key.end.y.0.to_le_bytes());
    sha.update(&key.width.0.to_le_bytes());
    sha.update(&dup_idx.to_le_bytes());
    format_uuid_v5(sha.finalize())
}

fn via_uuid(key: &ViaKey<'_>, dup_idx: u32) -> String {
    let mut sha = Sha1::new();
    sha.update(&PCB_ROUTER_UUID_NAMESPACE);
    sha.update(b"pcb-router-rs:via");
    sha.update_str(key.net_name);
    sha.update_str(key.lo_name);
    sha.update_str(key.hi_name);
    sha.update(&key.position.x.0.to_le_bytes());
    sha.update(&key.position.y.0.to_le_bytes());
    sha.update(&key.diameter.0.to_le_bytes());
    sha.update(&key.drill.0.to_le_bytes());
    sha.update(&[
        u8::from(key.is_blind),
        u8::from(key.kind == ViaKind::Micro),
        u8::from(key.remove_unused_layers),
        u8::from(key.keep_end_layers),
    ]);
    sha.update(&dup_idx.to_le_bytes());
    format_uuid_v5(sha.finalize())
}

fn format_uuid_v5(digest: [u8; 20]) -> String {
    let mut bytes = [0u8; 16];
    bytes.copy_from_slice(&digest[..16]);
    // RFC 4122 version 5 (SHA-1 name-based) and variant 1 (10xx).
    bytes[6] = (bytes[6] & 0x0f) | 0x50;
    bytes[8] = (bytes[8] & 0x3f) | 0x80;
    format!(
        "{:02x}{:02x}{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}",
        bytes[0],
        bytes[1],
        bytes[2],
        bytes[3],
        bytes[4],
        bytes[5],
        bytes[6],
        bytes[7],
        bytes[8],
        bytes[9],
        bytes[10],
        bytes[11],
        bytes[12],
        bytes[13],
        bytes[14],
        bytes[15],
    )
}

/// Minimal dependency-free FIPS 180-4 SHA-1 hasher for deterministic RFC 4122 v5 UUIDs.
struct Sha1 {
    state: [u32; 5],
    buf: [u8; 64],
    buf_len: usize,
    total_bits: u64,
}

impl Sha1 {
    fn new() -> Self {
        Self {
            state: [
                0x6745_2301,
                0xefcd_ab89,
                0x98ba_dcfe,
                0x1032_5476,
                0xc3d2_e1f0,
            ],
            buf: [0u8; 64],
            buf_len: 0,
            total_bits: 0,
        }
    }

    fn update_str(&mut self, s: &str) {
        self.update(&(s.len() as u64).to_le_bytes());
        self.update(s.as_bytes());
    }

    fn update(&mut self, mut data: &[u8]) {
        self.total_bits = self.total_bits.wrapping_add((data.len() as u64) * 8);
        while !data.is_empty() {
            let take = (64 - self.buf_len).min(data.len());
            self.buf[self.buf_len..self.buf_len + take].copy_from_slice(&data[..take]);
            self.buf_len += take;
            data = &data[take..];
            if self.buf_len == 64 {
                let block = self.buf;
                self.compress(&block);
                self.buf_len = 0;
            }
        }
    }

    fn finalize(mut self) -> [u8; 20] {
        let total_bits = self.total_bits;
        self.buf[self.buf_len] = 0x80;
        self.buf_len += 1;
        if self.buf_len > 56 {
            self.buf[self.buf_len..64].fill(0);
            let block = self.buf;
            self.compress(&block);
            self.buf_len = 0;
        }
        self.buf[self.buf_len..56].fill(0);
        self.buf[56..64].copy_from_slice(&total_bits.to_be_bytes());
        let block = self.buf;
        self.compress(&block);

        let mut out = [0u8; 20];
        for (i, word) in self.state.iter().enumerate() {
            out[i * 4..i * 4 + 4].copy_from_slice(&word.to_be_bytes());
        }
        out
    }

    fn compress(&mut self, block: &[u8; 64]) {
        let mut w = [0u32; 80];
        for i in 0..16 {
            w[i] = u32::from_be_bytes([
                block[i * 4],
                block[i * 4 + 1],
                block[i * 4 + 2],
                block[i * 4 + 3],
            ]);
        }
        for i in 16..80 {
            w[i] = (w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16]).rotate_left(1);
        }

        let [mut a, mut b, mut c, mut d, mut e] = self.state;
        for (i, &wi) in w.iter().enumerate() {
            let (f, k) = match i {
                0..=19 => ((b & c) | ((!b) & d), 0x5a82_7999),
                20..=39 => (b ^ c ^ d, 0x6ed9_eba1),
                40..=59 => ((b & c) | (b & d) | (c & d), 0x8f1b_bcdc),
                _ => (b ^ c ^ d, 0xca62_c1d6),
            };
            let temp = a
                .rotate_left(5)
                .wrapping_add(f)
                .wrapping_add(e)
                .wrapping_add(k)
                .wrapping_add(wi);
            e = d;
            d = c;
            c = b.rotate_left(30);
            b = a;
            a = temp;
        }

        self.state[0] = self.state[0].wrapping_add(a);
        self.state[1] = self.state[1].wrapping_add(b);
        self.state[2] = self.state[2].wrapping_add(c);
        self.state[3] = self.state[3].wrapping_add(d);
        self.state[4] = self.state[4].wrapping_add(e);
    }
}
