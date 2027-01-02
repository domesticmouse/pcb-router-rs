//! Surgical `.kicad_pcb` S-expression exporter with `StripForRefill` zone handling.

use std::collections::{HashMap, HashSet};
use std::fmt::Write as _;
use std::fs;
use std::path::Path;

use pcb_core::{
    Board, FilledPolygon, FilledZoneKind, LayerId, NetId, Nm, Point, Polygon, Rect,
    RoutingSolution, ViaKind,
};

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
    /// Opt-in: serialize `solution.zones` (`FilledZoneKind::Pour`) directly into matching
    /// copper `(zone ...)` blocks as KiCad `(filled_polygon ...)` S-expressions (bridging
    /// interior holes with exact integer **Keyhole Seams** and setting `(fill yes ...)`).
    ///
    /// When `false` (default), `strip_zone_fills` governs whether existing zone fills are
    /// stripped for KiCad refill or preserved verbatim.
    pub emit_zone_fills: bool,
}

impl Default for KicadExportOptions {
    fn default() -> Self {
        Self {
            strip_zone_fills: true,
            strip_teardrops: true,
            emit_zone_fills: false,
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
    let mut zone_fill_pool = if options.emit_zone_fills {
        Some(ZoneFillPool::build(board, solution, metadata)?)
    } else {
        None
    };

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
            Some("generator") if is_tuning_pattern_generator(source_pcb, child_slice)? => {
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
                    if let Some(pool) = zone_fill_pool.as_mut() {
                        patch_zone_with_fills(source_pcb, child_slice, pool, metadata, &mut out)?;
                    } else if options.strip_zone_fills {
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
    fs::write(path, patched).map_err(|source| KicadError::Io {
        context: format!("failed to write {}", path.display()),
        source,
    })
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

/// Returns `true` when a top-level `(generator ...)` block is a KiCad tuning-pattern generator
/// (supporting both KiCad 8/9 `(generator "tuning_pattern" ...)` and KiCad 10
/// `(generator (type "tuning_pattern") ...)`), which must be stripped during surgical patching so
/// replaced tracks never leave dangling UUID references.
fn is_tuning_pattern_generator(source_pcb: &str, gen_slice: &str) -> Result<bool, KicadError> {
    let mut rest = list_body(source_pcb, gen_slice)?;
    let mut is_first = true;
    loop {
        let next = skip_ws_and_comments(rest);
        if next.is_empty() || next.starts_with(')') {
            return Ok(false);
        }
        let child = skip_sexpr_in(source_pcb, &mut rest)?;
        if is_first && !child.starts_with('(') {
            return Ok(unquote_simple_atom(child) == "tuning_pattern");
        }
        is_first = false;
        if list_tag(child) == Some("type") {
            let mut inner = list_body(source_pcb, child)?;
            let inner_next = skip_ws_and_comments(inner);
            if !inner_next.is_empty() && !inner_next.starts_with(')') {
                let val = skip_sexpr_in(source_pcb, &mut inner)?;
                if unquote_simple_atom(val) == "tuning_pattern" {
                    return Ok(true);
                }
            }
        }
    }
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

fn ensure_fill_yes(source_pcb: &str, fill_slice: &str, out: &mut String) -> Result<(), KicadError> {
    let after_tag = list_body(source_pcb, fill_slice)?;
    let mut peek = after_tag;
    let trimmed = skip_ws_and_comments(peek);
    if !trimmed.is_empty()
        && !trimmed.starts_with(')')
        && let Ok(first_tok) = skip_sexpr(&mut peek)
        && first_tok == "yes"
    {
        out.push_str(fill_slice);
        return Ok(());
    }
    let tag_end = offset_in(fill_slice, after_tag);
    out.push_str(&fill_slice[..tag_end]);
    out.push_str(" yes");
    out.push_str(&fill_slice[tag_end..]);
    Ok(())
}

struct PooledPolygon<'a> {
    poly: &'a FilledPolygon,
    bbox: Option<Rect>,
    consumed: bool,
}

struct ZoneFillPool<'a> {
    /// Indexed by `(net_name, layer_name)` -> pour polygons from `solution.zones`.
    by_net_layer: HashMap<(String, String), Vec<PooledPolygon<'a>>>,
    /// Reverse map from KiCad integer net ID -> net name (for KiCad 6–9 `(net <id>)`).
    net_id_to_name: HashMap<u32, &'a str>,
    /// All copper layer names present on this board.
    all_copper_layers: Vec<&'a str>,
}

impl<'a> ZoneFillPool<'a> {
    fn build(
        board: &'a Board,
        solution: &'a RoutingSolution,
        metadata: &'a KicadMetadata,
    ) -> Result<Self, KicadError> {
        let net_name_by_id: HashMap<NetId, &'a str> =
            board.nets.iter().map(|n| (n.id, n.name.as_str())).collect();

        let mut by_net_layer: HashMap<(String, String), Vec<PooledPolygon<'a>>> = HashMap::new();
        for zone in &solution.zones {
            if zone.kind != FilledZoneKind::Pour {
                continue;
            }
            let &net_name = net_name_by_id.get(&zone.net).ok_or_else(|| {
                KicadError::Export(format!("zone net {} not found in board.nets", zone.net))
            })?;
            let layer_name = resolve_layer(zone.layer, metadata)?;
            let bucket = by_net_layer
                .entry((net_name.to_string(), layer_name.to_string()))
                .or_default();
            for poly in &zone.polygons {
                if poly.is_valid() {
                    bucket.push(PooledPolygon {
                        poly,
                        bbox: poly.bbox(),
                        consumed: false,
                    });
                }
            }
        }

        let mut net_id_to_name = HashMap::new();
        if let KicadNetEncoding::IntegerIds(map) = &metadata.net_encoding {
            for (name, &id) in map {
                net_id_to_name.insert(id, name.as_str());
            }
        }

        let all_copper_layers: Vec<&'a str> =
            metadata.layer_names.values().map(String::as_str).collect();

        Ok(Self {
            by_net_layer,
            net_id_to_name,
            all_copper_layers,
        })
    }

    fn take_matching(
        &mut self,
        net_name: &str,
        target_layers: &[String],
        outline_bbox: Option<Rect>,
    ) -> Vec<(String, &'a FilledPolygon)> {
        let mut matched = Vec::new();
        for layer_name in target_layers {
            let Some(bucket) = self
                .by_net_layer
                .get_mut(&(net_name.to_string(), layer_name.clone()))
            else {
                continue;
            };
            for item in bucket.iter_mut() {
                if item.consumed {
                    continue;
                }
                let overlaps = match (outline_bbox, item.bbox) {
                    (Some(zb), Some(pb)) => zb.intersects(pb),
                    _ => true,
                };
                if overlaps {
                    item.consumed = true;
                    matched.push((layer_name.clone(), item.poly));
                }
            }
        }
        matched
    }
}

struct ZoneHeader {
    net_name: Option<String>,
    target_layers: Vec<String>,
    outline_bbox: Option<Rect>,
}

fn parse_zone_header(
    source_pcb: &str,
    zone_slice: &str,
    pool: &ZoneFillPool<'_>,
    metadata: &KicadMetadata,
) -> Result<ZoneHeader, KicadError> {
    let mut rest = list_body(source_pcb, zone_slice)?;
    let mut explicit_net_name: Option<String> = None;
    let mut net_token_name: Option<String> = None;
    let mut target_layers: Vec<String> = Vec::new();
    let mut outline_bbox: Option<Rect> = None;

    loop {
        let next = skip_ws_and_comments(rest);
        if next.is_empty() || next.starts_with(')') {
            break;
        }
        let child = skip_sexpr_in(source_pcb, &mut rest)?;
        match list_tag(child) {
            Some("net_name") => {
                let mut inner = list_body(source_pcb, child)?;
                if let Ok(tok) = skip_sexpr_in(source_pcb, &mut inner) {
                    explicit_net_name = Some(unquote_simple_atom(tok).to_string());
                }
            }
            Some("net") => {
                let mut inner = list_body(source_pcb, child)?;
                if let Ok(tok) = skip_sexpr_in(source_pcb, &mut inner) {
                    if tok.starts_with('"') {
                        net_token_name = Some(unquote_simple_atom(tok).to_string());
                    } else if let Ok(id) = tok.parse::<u32>()
                        && let Some(&name) = pool.net_id_to_name.get(&id)
                    {
                        net_token_name = Some(name.to_string());
                    }
                }
            }
            Some("layer" | "layers") => {
                let mut inner = list_body(source_pcb, child)?;
                loop {
                    let t_next = skip_ws_and_comments(inner);
                    if t_next.is_empty() || t_next.starts_with(')') {
                        break;
                    }
                    let tok = skip_sexpr_in(source_pcb, &mut inner)?;
                    let name = unquote_simple_atom(tok);
                    match name {
                        "*.Cu" => {
                            for &l in &pool.all_copper_layers {
                                push_unique_layer(&mut target_layers, l);
                            }
                        }
                        "F&B.Cu" => {
                            for &l in &["F.Cu", "B.Cu"] {
                                if pool.all_copper_layers.contains(&l) {
                                    push_unique_layer(&mut target_layers, l);
                                }
                            }
                        }
                        _ if pool.all_copper_layers.contains(&name) => {
                            push_unique_layer(&mut target_layers, name);
                        }
                        _ => {}
                    }
                }
            }
            Some("polygon") => {
                outline_bbox = parse_polygon_bbox(source_pcb, child, metadata)?;
            }
            _ => {}
        }
    }

    Ok(ZoneHeader {
        net_name: explicit_net_name.or(net_token_name),
        target_layers,
        outline_bbox,
    })
}

fn push_unique_layer(target_layers: &mut Vec<String>, name: &str) {
    if !target_layers.iter().any(|x| x == name) {
        target_layers.push(name.to_string());
    }
}

fn parse_polygon_bbox(
    source_pcb: &str,
    polygon_slice: &str,
    metadata: &KicadMetadata,
) -> Result<Option<Rect>, KicadError> {
    let mut rest = list_body(source_pcb, polygon_slice)?;
    let mut min_x = i64::MAX;
    let mut min_y = i64::MAX;
    let mut max_x = i64::MIN;
    let mut max_y = i64::MIN;
    let mut count = 0usize;

    loop {
        let next = skip_ws_and_comments(rest);
        if next.is_empty() || next.starts_with(')') {
            break;
        }
        let child = skip_sexpr_in(source_pcb, &mut rest)?;
        if list_tag(child) == Some("pts") {
            let mut pts_rest = list_body(source_pcb, child)?;
            loop {
                let p_next = skip_ws_and_comments(pts_rest);
                if p_next.is_empty() || p_next.starts_with(')') {
                    break;
                }
                let pt_expr = skip_sexpr_in(source_pcb, &mut pts_rest)?;
                if list_tag(pt_expr) == Some("xy") {
                    let mut xy_rest = list_body(source_pcb, pt_expr)?;
                    if let (Ok(xs), Ok(ys)) = (
                        skip_sexpr_in(source_pcb, &mut xy_rest),
                        skip_sexpr_in(source_pcb, &mut xy_rest),
                    ) && let (Ok(xmm), Ok(ymm)) = (xs.parse::<f64>(), ys.parse::<f64>())
                    {
                        let p = metadata.coord_transform.from_kicad_mm((xmm, ymm));
                        min_x = min_x.min(p.x.0);
                        min_y = min_y.min(p.y.0);
                        max_x = max_x.max(p.x.0);
                        max_y = max_y.max(p.y.0);
                        count += 1;
                    }
                }
            }
        }
    }

    if count == 0 {
        Ok(None)
    } else {
        Ok(Some(Rect::new(
            Point::new(Nm(min_x), Nm(min_y)),
            Point::new(Nm(max_x), Nm(max_y)),
        )))
    }
}

fn patch_zone_with_fills(
    source_pcb: &str,
    zone_slice: &str,
    pool: &mut ZoneFillPool<'_>,
    metadata: &KicadMetadata,
    out: &mut String,
) -> Result<(), KicadError> {
    let header = parse_zone_header(source_pcb, zone_slice, pool, metadata)?;
    let matched = match header.net_name.as_deref() {
        Some(net_name) => pool.take_matching(net_name, &header.target_layers, header.outline_bbox),
        None => Vec::new(),
    };
    let has_fills = !matched.is_empty();

    let mut rest = list_body(source_pcb, zone_slice)?;
    let header_end = offset_in(zone_slice, rest);
    out.push_str(&zone_slice[..header_end]);

    loop {
        let gap_start = offset_in(zone_slice, rest);
        let next = skip_ws_and_comments(rest);
        if next.is_empty() || next.starts_with(')') {
            let tail = &zone_slice[gap_start..];
            if has_fills {
                for (layer_name, poly) in &matched {
                    let ring = flatten_filled_polygon_keyhole(poly);
                    if ring.len() < 3 {
                        continue;
                    }
                    out.push_str("\n\t\t(filled_polygon\n\t\t\t(layer ");
                    write_quoted_sexpr(out, layer_name);
                    out.push_str(")\n\t\t\t(pts");
                    for (idx, &pt) in ring.iter().enumerate() {
                        if idx % 4 == 0 {
                            out.push_str("\n\t\t\t\t");
                        } else {
                            out.push(' ');
                        }
                        let (xmm, ymm) = metadata.coord_transform.to_kicad_mm(pt);
                        out.push_str("(xy ");
                        write_mm(out, xmm);
                        out.push(' ');
                        write_mm(out, ymm);
                        out.push(')');
                    }
                    out.push_str("\n\t\t\t)\n\t\t)");
                }
            }
            out.push_str(tail);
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
                if has_fills {
                    ensure_fill_yes(source_pcb, child, out)?;
                } else {
                    strip_fill_yes(source_pcb, child, out)?;
                }
            }
            _ => {
                out.push_str(gap);
                out.push_str(child);
            }
        }
    }
}

/// Flatten a hole-aware [`FilledPolygon`] (`outer \ union(holes)`) into a single closed
/// vertex ring compatible with KiCad's `(filled_polygon (pts ...))` format by bridging each
/// interior hole to the outer ring with a non-crossing zero-width **Keyhole Seam** using
/// exact `i128` arithmetic (Eberly's ear-clipping hole-bridging algorithm).
pub(crate) fn flatten_filled_polygon_keyhole(fp: &FilledPolygon) -> Vec<Point> {
    let mut ring = clean_ring(&fp.outer.vertices);
    if ring.len() < 3 {
        return Vec::new();
    }
    // Ensure outer ring is CCW (positive signed area in mathematical +Y up).
    if Polygon::new(ring.clone())
        .twice_signed_area_i128()
        .is_negative()
    {
        ring.reverse();
    }
    if fp.holes.is_empty() {
        return ring;
    }

    // Collect valid holes oriented CW (negative signed area) and sort by rightmost vertex descending.
    let mut holes: Vec<(Vec<Point>, usize)> = fp
        .holes
        .iter()
        .filter_map(|h| {
            let mut verts = clean_ring(&h.vertices);
            if verts.len() < 3 {
                return None;
            }
            if Polygon::new(verts.clone())
                .twice_signed_area_i128()
                .is_positive()
            {
                verts.reverse();
            }
            let m_idx = rightmost_vertex_index(&verts);
            Some((verts, m_idx))
        })
        .collect();

    holes.sort_by(|(ha, ma), (hb, mb)| {
        let pa = ha[*ma];
        let pb = hb[*mb];
        pb.x.cmp(&pa.x).then_with(|| pb.y.cmp(&pa.y))
    });

    for (hole, m_idx) in holes {
        let m = hole[m_idx];
        let Some(p_idx) = find_bridge_vertex(&ring, m) else {
            continue;
        };
        let mut merged = Vec::with_capacity(ring.len() + hole.len() + 2);
        merged.extend_from_slice(&ring[..=p_idx]);
        merged.extend_from_slice(&hole[m_idx..]);
        merged.extend_from_slice(&hole[..=m_idx]);
        merged.extend_from_slice(&ring[p_idx..]);
        ring = merged;
    }

    ring
}

fn clean_ring(verts: &[Point]) -> Vec<Point> {
    let mut out = Vec::with_capacity(verts.len());
    for &p in verts {
        if out.last().copied() != Some(p) {
            out.push(p);
        }
    }
    if out.len() > 1 && out.first() == out.last() {
        out.pop();
    }
    out
}

fn rightmost_vertex_index(ring: &[Point]) -> usize {
    ring.iter()
        .enumerate()
        .max_by(|(_, a), (_, b)| a.x.cmp(&b.x).then_with(|| a.y.cmp(&b.y)))
        .map_or(0, |(idx, _)| idx)
}

#[inline]
fn cross_2d(ox: i128, oy: i128, ax: i128, ay: i128, bx: i128, by: i128) -> i128 {
    (ax - ox) * (by - oy) - (ay - oy) * (bx - ox)
}

#[inline]
fn cross_pts(o: Point, a: Point, b: Point) -> i128 {
    cross_2d(
        i128::from(o.x.0),
        i128::from(o.y.0),
        i128::from(a.x.0),
        i128::from(a.y.0),
        i128::from(b.x.0),
        i128::from(b.y.0),
    )
}

fn in_interior_cone(prev: Point, curr: Point, next: Point, target: Point) -> bool {
    let c1 = cross_pts(prev, curr, target);
    let c2 = cross_pts(curr, next, target);
    if cross_pts(prev, curr, next) >= 0 {
        c1 >= 0 && c2 >= 0
    } else {
        c1 >= 0 || c2 >= 0
    }
}

fn select_vertex_occurrence(ring: &[Point], target_pt: Point, m: Point, fallback: usize) -> usize {
    let n = ring.len();
    for (i, &pt) in ring.iter().enumerate() {
        if pt == target_pt {
            let prev = i.checked_sub(1).map_or(ring[n - 1], |j| ring[j]);
            let next = if i + 1 == n { ring[0] } else { ring[i + 1] };
            if in_interior_cone(prev, pt, next, m) {
                return i;
            }
        }
    }
    fallback
}

fn find_bridge_vertex(ring: &[Point], m: Point) -> Option<usize> {
    let n = ring.len();
    let mx = i128::from(m.x.0);
    let my = i128::from(m.y.0);

    // 1. Cast +X ray from M to find closest intersection (num / den, den > 0) with any non-horizontal edge of `ring`.
    let mut best_hit: Option<(i128, i128, usize, usize, bool)> = None;

    for i in 0..n {
        let j = (i + 1) % n;
        let (lo_i, hi_i) = if ring[i].y <= ring[j].y {
            (i, j)
        } else {
            (j, i)
        };
        let lo = ring[lo_i];
        let hi = ring[hi_i];
        let (lox, loy) = (i128::from(lo.x.0), i128::from(lo.y.0));
        let (hix, hiy) = (i128::from(hi.x.0), i128::from(hi.y.0));

        if loy == hiy || loy > my || hiy < my {
            continue;
        }

        let dy = hiy - loy;
        let num = lox * dy + (my - loy) * (hix - lox);
        if num < mx * dy {
            continue;
        }
        let (hit_a, hit_b, exact_v) = if loy == my {
            (lo_i, lo_i, true)
        } else if hiy == my {
            (hi_i, hi_i, true)
        } else {
            (lo_i, hi_i, false)
        };

        let better = best_hit.is_none_or(|(bn, bd, _, _, _)| {
            matches!((num * bd).cmp(&(bn * dy)), std::cmp::Ordering::Less)
        });
        if better {
            best_hit = Some((num, dy, hit_a, hit_b, exact_v));
        }
    }

    let (ix_num, den, a_idx, b_idx, exact_vertex) = best_hit?;
    if exact_vertex {
        return Some(select_vertex_occurrence(ring, ring[a_idx], m, a_idx));
    }

    // 2. Choose endpoint P of the intersected edge with larger X (tie-break: closer Y to M.y).
    let (a, b) = (ring[a_idx], ring[b_idx]);
    let p_idx = match a.x.cmp(&b.x) {
        std::cmp::Ordering::Greater => a_idx,
        std::cmp::Ordering::Less => b_idx,
        std::cmp::Ordering::Equal => {
            if (i128::from(a.y.0) - my).abs() <= (i128::from(b.y.0) - my).abs() {
                a_idx
            } else {
                b_idx
            }
        }
    };
    let p = ring[p_idx];

    // 3. Find any vertex R of `ring` inside/on triangle (M, I, P) minimizing angle to +X ray.
    let (msx, msy) = (mx * den, my * den);
    let (isx, isy) = (ix_num, my * den);
    let (psx, psy) = (i128::from(p.x.0) * den, i128::from(p.y.0) * den);
    let tri = cross_2d(msx, msy, isx, isy, psx, psy);

    let mut chosen_idx = p_idx;
    if tri != 0 {
        let ((b1x, b1y), (b2x, b2y)) = if tri.is_positive() {
            ((isx, isy), (psx, psy))
        } else {
            ((psx, psy), (isx, isy))
        };
        let mut best: Option<(i128, i128)> = None; // (abs_dy, dx)

        for (r_idx, &r) in ring.iter().enumerate() {
            if r == p {
                continue;
            }
            let (rx, ry) = (i128::from(r.x.0), i128::from(r.y.0));
            let (rsx, rsy) = (rx * den, ry * den);
            if cross_2d(msx, msy, b1x, b1y, rsx, rsy).is_negative()
                || cross_2d(b1x, b1y, b2x, b2y, rsx, rsy).is_negative()
                || cross_2d(b2x, b2y, msx, msy, rsx, rsy).is_negative()
            {
                continue;
            }

            let dx = rx - mx;
            let abs_dy = (ry - my).abs();
            let better = match best {
                None => true,
                Some((b_dy, b_dx)) => match (abs_dy * b_dx).cmp(&(b_dy * dx)) {
                    std::cmp::Ordering::Less => true,
                    std::cmp::Ordering::Equal => {
                        matches!((dx, abs_dy).cmp(&(b_dx, b_dy)), std::cmp::Ordering::Less)
                    }
                    std::cmp::Ordering::Greater => false,
                },
            };
            if better {
                best = Some((abs_dy, dx));
                chosen_idx = r_idx;
            }
        }
    }

    Some(select_vertex_occurrence(
        ring,
        ring[chosen_idx],
        m,
        chosen_idx,
    ))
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
    if skip_ws_and_comments(rest).starts_with('(') {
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
        if track.start == track.end {
            continue;
        }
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
        match pm.cmp(&0) {
            std::cmp::Ordering::Equal => {
                out.push('0');
                return;
            }
            std::cmp::Ordering::Less => out.push('-'),
            std::cmp::Ordering::Greater => {}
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
            let end = buf.iter().rposition(|&b| b != b'0').map_or(0, |i| i + 1);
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

    fn update(&mut self, data: &[u8]) {
        self.total_bits = self.total_bits.wrapping_add((data.len() as u64) * 8);
        for &byte in data {
            self.buf[self.buf_len] = byte;
            self.buf_len += 1;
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kicad::{KicadLoadOptions, parse_kicad_pcb_str};
    use pcb_core::{DesignRules, Rect, Track, Via};

    fn hex(bytes: &[u8]) -> String {
        let mut s = String::with_capacity(bytes.len() * 2);
        for b in bytes {
            let _ = write!(s, "{b:02x}");
        }
        s
    }

    fn sha1_hex(input: &[u8]) -> String {
        let mut h = Sha1::new();
        h.update(input);
        hex(&h.finalize())
    }

    #[test]
    fn sha1_matches_fips_180_4_vectors_and_block_boundaries() {
        assert_eq!(sha1_hex(b""), "da39a3ee5e6b4b0d3255bfef95601890afd80709");
        assert_eq!(sha1_hex(b"abc"), "a9993e364706816aba3e25717850c26c9cd0d89d");
        // 55 bytes -> buf_len == 56 after 0x80 (does NOT trigger extra block)
        let msg55 = b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnop";
        assert_eq!(msg55.len(), 55);
        assert_eq!(sha1_hex(msg55), "47b172810795699fe739197d1a1f5960700242f1");
        // 56 bytes -> buf_len == 57 > 56 after 0x80 (triggers extra padding block)
        let msg56 = b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
        assert_eq!(msg56.len(), 56);
        assert_eq!(sha1_hex(msg56), "84983e441c3bd26ebaae4aa1f95129e5e54670f1");
        // 112 bytes -> spans multiple 64-byte compression blocks
        let msg112 = b"abcdefghbcdefghicdefghijdefghijkefghijklfghijklmghijklmnhijklmnoijklmnopjklmnopqklmnopqrlmnopqrsmnopqrstnopqrstu";
        assert_eq!(msg112.len(), 112);
        assert_eq!(sha1_hex(msg112), "a49b2446a02c645bf419f995b67091253a04a259");

        // Multi-chunk streaming update produces identical digest.
        let mut h = Sha1::new();
        h.update(&msg112[..17]);
        h.update(&msg112[17..80]);
        h.update(&msg112[80..]);
        assert_eq!(
            hex(&h.finalize()),
            "a49b2446a02c645bf419f995b67091253a04a259"
        );
    }

    #[test]
    fn track_and_via_uuid_depend_on_strings_and_via_kind() {
        let tk1 = TrackKey {
            net_name: "NET_A",
            layer_name: "F.Cu",
            start: Point::mm(0.0, 0.0),
            end: Point::mm(1.0, 0.0),
            width: Nm::from_mm(0.2),
        };
        let tk2 = TrackKey {
            net_name: "NET_B",
            ..tk1
        };
        assert_ne!(track_uuid(&tk1, 0), track_uuid(&tk2, 0));

        let vk_std = ViaKey {
            net_name: "NET_A",
            lo_name: "F.Cu",
            hi_name: "B.Cu",
            position: Point::mm(1.0, 2.0),
            diameter: Nm::from_mm(0.6),
            drill: Nm::from_mm(0.3),
            kind: ViaKind::Standard,
            is_blind: false,
            remove_unused_layers: false,
            keep_end_layers: false,
        };
        let vk_micro = ViaKey {
            kind: ViaKind::Micro,
            ..vk_std
        };
        let u_std = via_uuid(&vk_std, 0);
        let u_micro = via_uuid(&vk_micro, 0);
        assert_ne!(u_std, u_micro);
        // Pin exact RFC 4122 v5 UUID so flipping `kind == ViaKind::Micro` to `!=` is caught.
        let mut sha = Sha1::new();
        sha.update(&PCB_ROUTER_UUID_NAMESPACE);
        sha.update(b"pcb-router-rs:via");
        sha.update_str("NET_A");
        sha.update_str("F.Cu");
        sha.update_str("B.Cu");
        sha.update(&vk_std.position.x.0.to_le_bytes());
        sha.update(&vk_std.position.y.0.to_le_bytes());
        sha.update(&vk_std.diameter.0.to_le_bytes());
        sha.update(&vk_std.drill.0.to_le_bytes());
        sha.update(&[0u8, 0u8, 0u8, 0u8]);
        sha.update(&0u32.to_le_bytes());
        assert_eq!(u_std, format_uuid_v5(sha.finalize()));
    }

    #[test]
    fn write_mm_handles_zero_negative_large_and_nonfinite() {
        let fmt = |v: f64| {
            let mut s = String::new();
            write_mm(&mut s, v);
            s
        };
        assert_eq!(fmt(0.0), "0");
        assert_eq!(fmt(-0.0), "0");
        assert_eq!(fmt(-1.25), "-1.25");
        assert_eq!(fmt(12.3456789), "12.3456789");
        assert_eq!(fmt(f64::INFINITY), "inf");
        // 1e16 has scaled = 1e25 >= 1e18 -> must take fallback branch (no i128 rounding noise).
        assert_eq!(fmt(1e16), format!("{}", 1e16_f64));
    }

    #[test]
    fn zone_classification_layers_attr_list_tag_comments_and_line_errors() {
        // Verify skip_sexpr_in advances `rest` and computes accurate 1-based line numbers first
        // so replacing skip_sexpr_in with a no-op fails fast instead of hanging loop callers.
        let mut probe = "(foo)";
        assert_eq!(skip_sexpr_in("(foo)", &mut probe).unwrap(), "(foo)");
        assert_eq!(probe, "");

        let src = "line1\nline2\n(a\n\"unterminated";
        let mut rest = &src[12..]; // starts at line 3; unterminated string is on line 4
        let err = skip_sexpr_in(src, &mut rest).unwrap_err();
        match err {
            KicadError::SExpr(se) => assert_eq!(se.line, 4),
            other => panic!("expected SExpr error, got {other:?}"),
        }

        let copper: HashSet<&str> = HashSet::from(["F.Cu"]);

        // Keepout on copper layer must classify as Keepout, not CopperZone.
        let ko = r#"(zone (layers "F.Cu") (keepout (tracks not_allowed)))"#;
        assert_eq!(classify_zone(ko, ko, &copper).unwrap(), ZoneClass::Keepout);

        // Copper zone with non-teardrop attr must classify as CopperZone, not Teardrop.
        let non_td = r#"(zone (layer "F.Cu") (attr (hatch)))"#;
        assert_eq!(
            classify_zone(non_td, non_td, &copper).unwrap(),
            ZoneClass::CopperZone
        );
        let empty_attr = "(attr)";
        assert!(!attr_has_teardrop(empty_attr, empty_attr).unwrap());
        let td_attr = "(attr (teardrop (type padvia)))";
        assert!(attr_has_teardrop(td_attr, td_attr).unwrap());

        // zone_layers_target_copper: "*.Cu" and "F&B.Cu" match even when not in copper set.
        let wild = r#"(layers "*.Cu")"#;
        assert!(zone_layers_target_copper(wild, wild, &copper).unwrap());
        let fb = r#"(layers "F&B.Cu")"#;
        assert!(zone_layers_target_copper(fb, fb, &copper).unwrap());
        let silk = r#"(layers "F.SilkS")"#;
        assert!(!zone_layers_target_copper(silk, silk, &copper).unwrap());

        // list_tag rejects empty, empty list, and nested list without atom tag.
        assert_eq!(list_tag("("), None);
        assert_eq!(list_tag("()"), None);
        assert_eq!(list_tag("((a))"), None);
        assert_eq!(list_tag("(zone 1)"), Some("zone"));

        // push_gap_comments preserves comment lines and manages leading newline cleanly.
        let mut out = String::from("(foo)");
        push_gap_comments(&mut out, "   \n  ");
        assert_eq!(out, "(foo)");

        push_gap_comments(&mut out, "\n# keep me\n");
        assert_eq!(out, "(foo)\n# keep me\n");

        push_gap_comments(&mut out, "\n# second\n");
        assert_eq!(out, "(foo)\n# keep me\n# second\n");

        let mut out2 = String::from("(bar)");
        push_gap_comments(&mut out2, "# inline\n");
        assert_eq!(out2, "(bar)# inline\n");
    }

    #[test]
    fn single_line_export_appends_newline_and_empty_layers_via_guard() {
        let one_line = r#"(kicad_pcb (version 20240108) (generator pcbnew) (layers (0 "F.Cu" signal)) (net 1 "SIG") (gr_rect (start 0 0) (end 10 10) (layer "Edge.Cuts")))"#;
        let loaded =
            parse_kicad_pcb_str(one_line, None, &KicadLoadOptions::default()).expect("parse");
        let sol = RoutingSolution {
            tracks: vec![Track {
                net: NetId(1),
                layer: LayerId(0),
                start: Point::mm(1.0, 1.0),
                end: Point::mm(5.0, 1.0),
                width: Nm::from_mm(0.2),
            }],
            vias: vec![],
            zones: vec![],
        };
        let exported = export_kicad_pcb_str(
            one_line,
            &loaded.board,
            &sol,
            &loaded.metadata,
            &KicadExportOptions::default(),
        )
        .expect("export");
        assert!(exported.ends_with("\n)"));

        // serialize_routing_primitives with empty board.layers:
        // empty vias succeeds, non-empty vias fails closed.
        let empty_board = Board {
            name: "empty".into(),
            outline: Rect::new(Point::nm(0, 0), Point::mm(10.0, 10.0)),
            outline_polygon: None,
            cutouts: vec![],
            layers: vec![],
            stackup_dielectrics: vec![],
            board_thickness: None,
            nets: loaded.board.nets.clone(),
            pads: vec![],
            keepouts: vec![],
            copper_graphics: vec![],
            zones: vec![],
            teardrop_pads: vec![],
            diff_pairs: vec![],
            length_rules: vec![],
            skew_rules: vec![],
            rules: DesignRules::default(),
        };
        let empty_sol = RoutingSolution::default();
        assert_eq!(
            serialize_routing_primitives(&empty_board, &empty_sol, &loaded.metadata).unwrap(),
            ""
        );
        let via_sol = RoutingSolution {
            tracks: vec![],
            vias: vec![Via {
                net: NetId(1),
                position: Point::mm(2.0, 2.0),
                diameter: Nm::from_mm(0.6),
                drill: Nm::from_mm(0.3),
                start_layer: LayerId(0),
                end_layer: LayerId(0),
                protection: None,
                kind: ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            }],
            zones: vec![],
        };
        assert!(serialize_routing_primitives(&empty_board, &via_sol, &loaded.metadata).is_err());
    }

    #[test]
    fn ensure_fill_yes_and_zone_header_and_split_zone_bbox_matching() {
        // ensure_fill_yes inserts `yes` when missing and preserves when already present.
        let mut out = String::new();
        let no_yes = "(fill (thermal_gap 0.2))";
        ensure_fill_yes(no_yes, no_yes, &mut out).unwrap();
        assert_eq!(out, "(fill yes (thermal_gap 0.2))");

        out.clear();
        let has_yes = "(fill yes (thermal_gap 0.2))";
        ensure_fill_yes(has_yes, has_yes, &mut out).unwrap();
        assert_eq!(out, "(fill yes (thermal_gap 0.2))");

        out.clear();
        let empty_fill = "(fill)";
        ensure_fill_yes(empty_fill, empty_fill, &mut out).unwrap();
        assert_eq!(out, "(fill yes)");

        // Split zones on the same (net, layer) with KiCad 10 `(net "GND")`, `(layers "*.Cu")`,
        // `(layers "F&B.Cu")`, and empty-fill zone stripping `yes`.
        let k10_pcb = r#"(kicad_pcb (version 20260101) (generator pcbnew)
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal))
  (gr_rect (start 0 0) (end 40 20) (layer "Edge.Cuts"))
  (zone (net "GND") (layers "*.Cu" "F.Cu") (fill (thermal_gap 0.2))
    (polygon (pts (xy 0 0) (xy 15 0) (xy 15 20) (xy 0 20))))
  (zone (net "GND") (layers "F&B.Cu" "B.Cu") (fill yes (thermal_gap 0.2))
    (polygon (pts (xy 25 0) (xy 40 0) (xy 40 20) (xy 25 20))))
  (zone (net "VCC") (layer "F.Cu") (fill yes (thermal_gap 0.2))
    (polygon (pts (xy 0 0) (xy 10 0) (xy 10 10) (xy 0 10))))
)"#;
        let loaded =
            parse_kicad_pcb_str(k10_pcb, None, &KicadLoadOptions::default()).expect("parse k10");
        let gnd = loaded
            .board
            .nets
            .iter()
            .find(|n| n.name == "GND")
            .unwrap()
            .id;
        // 5-vertex polygon in the right zone (x in 26..38) to exercise line wrapping (idx % 4 == 0)
        // and verify it is NOT assigned to the left zone (x in 0..15).
        let right_poly = FilledPolygon::solid(Polygon::new(vec![
            Point::mm(26.0, 2.0),
            Point::mm(38.0, 2.0),
            Point::mm(38.0, 18.0),
            Point::mm(32.0, 19.0),
            Point::mm(26.0, 18.0),
        ]));
        let sol = RoutingSolution {
            tracks: vec![],
            vias: vec![],
            zones: vec![pcb_core::FilledZone {
                net: gnd,
                layer: LayerId(1),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![right_poly],
            }],
        };
        let opts = KicadExportOptions {
            emit_zone_fills: true,
            ..KicadExportOptions::default()
        };
        let exported =
            export_kicad_pcb_str(k10_pcb, &loaded.board, &sol, &loaded.metadata, &opts).unwrap();
        // Left zone (no matching fill) must stay unfilled; right zone must have `(fill yes ...)`
        // and 1 `(filled_polygon ...)` wrapped onto a second line; VCC zone must have `yes` stripped.
        assert_eq!(exported.matches("(filled_polygon").count(), 1);
        assert_eq!(exported.matches("(fill yes").count(), 1);
        assert_eq!(exported.matches("\n\t\t\t\t(xy ").count(), 2);
        // Verify the filled_polygon was placed inside the RIGHT zone (not the left zone).
        let right_zone_pos = exported.find(r#"(layers "F&B.Cu""#).unwrap();
        let filled_pos = exported.find("(filled_polygon").unwrap();
        assert!(filled_pos > right_zone_pos);
        let re = parse_kicad_pcb_str(&exported, None, &KicadLoadOptions::default()).unwrap();
        assert_eq!(re.metadata.filled_polygons_count, 1);

        // 3-vertex triangle filled polygon must still be emitted (kills `< 3` -> `<= 3` / `== 3`).
        let tri_sol = RoutingSolution {
            tracks: vec![],
            vias: vec![],
            zones: vec![pcb_core::FilledZone {
                net: gnd,
                layer: LayerId(1),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::new(vec![
                    Point::mm(26.0, 2.0),
                    Point::mm(38.0, 2.0),
                    Point::mm(32.0, 18.0),
                ]))],
            }],
        };
        let exported_tri =
            export_kicad_pcb_str(k10_pcb, &loaded.board, &tri_sol, &loaded.metadata, &opts)
                .unwrap();
        assert_eq!(exported_tri.matches("(filled_polygon").count(), 1);

        // KiCad 6-9 integer `(net 1)` without `(net_name ...)` and empty `(polygon)` bbox.
        let k8_pcb = r#"(kicad_pcb (version 20240108) (generator pcbnew)
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal))
  (net 0 "") (net 1 "GND")
  (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
  (zone (net 1) (layer "F.Cu") (fill (thermal_gap 0.2))
    (polygon (pts (xy 1 1) (xy 19 1) (xy 19 19) (xy 1 19))))
)"#;
        let l8 = parse_kicad_pcb_str(k8_pcb, None, &KicadLoadOptions::default()).unwrap();
        let g8 = l8.board.nets.iter().find(|n| n.name == "GND").unwrap().id;
        let s8 = RoutingSolution {
            tracks: vec![],
            vias: vec![],
            zones: vec![pcb_core::FilledZone {
                net: g8,
                layer: LayerId(0),
                kind: FilledZoneKind::Pour,
                clearance: None,
                polygons: vec![FilledPolygon::solid(Polygon::new(vec![
                    Point::mm(2.0, 2.0),
                    Point::mm(10.0, 2.0),
                    Point::mm(10.0, 10.0),
                    Point::mm(2.0, 10.0),
                ]))],
            }],
        };
        let e8 = export_kicad_pcb_str(k8_pcb, &l8.board, &s8, &l8.metadata, &opts).unwrap();
        assert!(e8.contains("(fill yes (thermal_gap 0.2))"));
        assert_eq!(e8.matches("(filled_polygon").count(), 1);

        // Empty polygon returns None from parse_polygon_bbox; non-empty returns exact Rect.
        let empty_poly = "(polygon (pts))";
        assert!(
            parse_polygon_bbox(empty_poly, empty_poly, &l8.metadata)
                .unwrap()
                .is_none()
        );
        let rect_poly = "(polygon (pts (xy 2 4) (xy 10 4) (xy 10 12) (xy 2 12)))";
        let bbox = parse_polygon_bbox(rect_poly, rect_poly, &l8.metadata)
            .unwrap()
            .expect("non-empty polygon bbox");
        assert_eq!(bbox.width(), Nm::from_mm(8.0));
        assert_eq!(bbox.height(), Nm::from_mm(8.0));

        // Direct parse_zone_header checks on a 3-layer board for `*.Cu`, `F&B.Cu`, and explicit layers.
        let k3_pcb = r#"(kicad_pcb (version 20240108) (generator pcbnew)
  (layers (0 "F.Cu" signal) (1 "In1.Cu" power) (31 "B.Cu" signal))
  (net 0 "") (net 1 "GND")
  (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts"))
)"#;
        let l3 = parse_kicad_pcb_str(k3_pcb, None, &KicadLoadOptions::default()).unwrap();
        let empty_sol = RoutingSolution::default();
        let pool = ZoneFillPool::build(&l3.board, &empty_sol, &l3.metadata).unwrap();
        let z_star = r#"(zone (net_name "GND") (layers "*.Cu" "F.Cu" "B.Cu"))"#;
        let h_star = parse_zone_header(z_star, z_star, &pool, &l3.metadata).unwrap();
        assert_eq!(h_star.net_name.as_deref(), Some("GND"));
        assert_eq!(h_star.target_layers, vec!["F.Cu", "In1.Cu", "B.Cu"]);

        let z_fb = r#"(zone (net 1) (layers "F&B.Cu" "F.Cu" "F.SilkS"))"#;
        let h_fb = parse_zone_header(z_fb, z_fb, &pool, &l3.metadata).unwrap();
        assert_eq!(h_fb.net_name.as_deref(), Some("GND"));
        assert_eq!(h_fb.target_layers, vec!["F.Cu", "B.Cu"]);

        let z_explicit = r#"(zone (net 1) (layers "In1.Cu" "In1.Cu" "F.SilkS"))"#;
        let h_exp = parse_zone_header(z_explicit, z_explicit, &pool, &l3.metadata).unwrap();
        assert_eq!(h_exp.target_layers, vec!["In1.Cu"]);
    }

    #[test]
    fn keyhole_bridging_covers_concave_reflex_slanted_exact_and_shared_vertices() {
        // 1. Degenerate outer & clean_ring duplicate/closing removal.
        assert!(
            flatten_filled_polygon_keyhole(&FilledPolygon::solid(Polygon::new(vec![
                Point::mm(0.0, 0.0),
                Point::mm(1.0, 0.0),
            ])))
            .is_empty()
        );
        let cleaned = clean_ring(&[
            Point::mm(0.0, 0.0),
            Point::mm(0.0, 0.0),
            Point::mm(5.0, 0.0),
            Point::mm(5.0, 5.0),
            Point::mm(0.0, 0.0),
        ]);
        assert_eq!(cleaned.len(), 3);
        assert_eq!(clean_ring(&[Point::mm(1.0, 1.0)]).len(), 1);
        assert_eq!(
            rightmost_vertex_index(&[
                Point::mm(1.0, 0.0),
                Point::mm(2.0, 5.0),
                Point::mm(5.0, 3.0),
            ]),
            2
        );

        // 3-vertex triangle outer with 3-vertex triangle hole (kills `< 3` -> `<= 3` / `== 3`).
        let tri_fp = FilledPolygon::new(
            Polygon::new(vec![
                Point::mm(0.0, 0.0),
                Point::mm(20.0, 0.0),
                Point::mm(10.0, 20.0),
            ]),
            vec![Polygon::new(vec![
                Point::mm(8.0, 4.0),
                Point::mm(10.0, 8.0),
                Point::mm(12.0, 4.0),
            ])],
        );
        let tri_ring = Polygon::new(flatten_filled_polygon_keyhole(&tri_fp));
        assert_eq!(
            tri_ring.twice_signed_area_i128().unsigned_abs() / 2,
            tri_fp.area_nm2()
        );

        // 2. CW outer + CCW hole + degenerate 2-vertex hole -> reversed properly, exact net area.
        let cw_outer = Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(0.0, 20.0),
            Point::mm(20.0, 20.0),
            Point::mm(20.0, 0.0),
        ]);
        let ccw_hole = Polygon::new(vec![
            Point::mm(5.0, 5.0),
            Point::mm(10.0, 5.0),
            Point::mm(10.0, 10.0),
            Point::mm(5.0, 10.0),
        ]);
        let deg_hole = Polygon::new(vec![Point::mm(1.0, 1.0), Point::mm(2.0, 1.0)]);
        let fp = FilledPolygon::new(cw_outer, vec![ccw_hole, deg_hole]);
        let ring = flatten_filled_polygon_keyhole(&fp);
        let poly = Polygon::new(ring);
        assert_eq!(
            poly.twice_signed_area_i128().unsigned_abs() / 2,
            fp.area_nm2()
        );
        assert!(poly.contains_point(Point::mm(2.0, 2.0)));
        assert!(!poly.contains_point(Point::mm(7.5, 7.5)));

        // 3. Concave polygon with two reflex vertices inside triangle (M, I, P) at different angles
        //    and two collinear reflex vertices at different distances (tests tri > 0 and tri < 0).
        // Outer CCW polygon with a right-side slanted wall (20,0)->(24,10)->(20,20) and an inward
        // notch creating reflex vertices at (14,12) [closer, smaller angle] and (16,14) [same angle, farther]
        // plus (15,15) [larger angle].
        let concave_outer = Polygon::new(vec![
            Point::mm(0.0, 0.0),
            Point::mm(20.0, 0.0),
            Point::mm(24.0, 10.0),
            Point::mm(20.0, 20.0),
            Point::mm(18.0, 20.0),
            Point::mm(16.0, 14.0),
            Point::mm(14.0, 12.0),
            Point::mm(15.0, 15.0),
            Point::mm(12.0, 20.0),
            Point::mm(0.0, 20.0),
        ]);
        // Hole with rightmost vertex M = (10, 10): +X ray hits slanted edge (20,0)->(24,10) at exact vertex (24,10)
        // and another hole with M = (10, 8) hitting interior of (20,0)->(24,10) (tri < 0),
        // and a hole with M = (10, 11) hitting interior of (24,10)->(20,20) (tri > 0) with reflex vertices in triangle!
        let hole_upper = Polygon::new(vec![
            Point::mm(4.0, 11.0),
            Point::mm(4.0, 13.0),
            Point::mm(10.0, 13.0),
            Point::mm(10.0, 11.0),
        ]);
        let hole_lower = Polygon::new(vec![
            Point::mm(4.0, 6.0),
            Point::mm(4.0, 8.0),
            Point::mm(10.0, 8.0),
            Point::mm(10.0, 6.0),
        ]);
        let fp_concave = FilledPolygon::new(concave_outer, vec![hole_upper, hole_lower]);
        let ring_c = flatten_filled_polygon_keyhole(&fp_concave);
        let poly_c = Polygon::new(ring_c.clone());
        assert_eq!(
            poly_c.twice_signed_area_i128().unsigned_abs() / 2,
            fp_concave.area_nm2()
        );
        assert!(poly_c.contains_point(Point::mm(2.0, 10.0)));
        assert!(!poly_c.contains_point(Point::mm(7.0, 12.0)));
        assert!(!poly_c.contains_point(Point::mm(7.0, 7.0)));

        // 4. Direct unit tests on find_bridge_vertex & in_interior_cone & select_vertex_occurrence:
        // Horizontal edge hit on +X ray.
        let l_shape = vec![
            Point::mm(0.0, 0.0),
            Point::mm(10.0, 0.0),
            Point::mm(10.0, 5.0),
            Point::mm(20.0, 5.0),
            Point::mm(20.0, 10.0),
            Point::mm(0.0, 10.0),
        ];
        // M = (4, 5) casts +X ray along horizontal edge (10,5)->(20,5), hitting (10,5) at index 2.
        assert_eq!(find_bridge_vertex(&l_shape, Point::mm(4.0, 5.0)), Some(2));
        // Exact vertex hit on slanted edge: M = (4, 5) in diamond -> hits (20, 5) at index 1.
        let diamond = vec![
            Point::mm(10.0, 0.0),
            Point::mm(20.0, 5.0),
            Point::mm(10.0, 10.0),
            Point::mm(0.0, 5.0),
        ];
        assert_eq!(find_bridge_vertex(&diamond, Point::mm(5.0, 5.0)), Some(1));

        // Reflex vertex strictly inside triangle (M, I, P) must be chosen over P.
        let notched = vec![
            Point::mm(0.0, 0.0),
            Point::mm(20.0, 0.0),
            Point::mm(20.0, 10.0), // index 2 (P candidate for M=(5,7) hitting x=20)
            Point::mm(12.0, 8.0),  // index 3 (reflex vertex inside triangle (5,7)-(20,7)-(20,10))
            Point::mm(15.0, 9.0),  // index 4 (reflex vertex at larger angle)
            Point::mm(0.0, 10.0),
        ];
        assert_eq!(find_bridge_vertex(&notched, Point::mm(5.0, 7.0)), Some(3));

        // Two collinear reflex vertices inside triangle: closer one must win.
        let collinear_reflex = vec![
            Point::mm(0.0, 0.0),
            Point::mm(20.0, 0.0),
            Point::mm(20.0, 10.0),
            Point::mm(15.0, 9.0), // dx=10, dy=2 (slope 0.2, dist2=104)
            Point::mm(10.0, 8.0), // dx=5, dy=1 (slope 0.2, dist2=26 -> closer!)
            Point::mm(0.0, 10.0),
        ];
        assert_eq!(
            find_bridge_vertex(&collinear_reflex, Point::mm(5.0, 7.0)),
            Some(4)
        );

        // Vertical edge tie-break with non-zero Y: closer Y endpoint wins.
        let box_ring = vec![
            Point::mm(0.0, 10.0),
            Point::mm(20.0, 10.0),
            Point::mm(20.0, 20.0),
            Point::mm(0.0, 20.0),
        ];
        assert_eq!(find_bridge_vertex(&box_ring, Point::mm(5.0, 12.0)), Some(1));
        assert_eq!(find_bridge_vertex(&box_ring, Point::mm(5.0, 18.0)), Some(2));
        // Exact vertex hit when loy == my (kills `loy > my` -> `loy >= my`).
        assert_eq!(find_bridge_vertex(&box_ring, Point::mm(5.0, 10.0)), Some(1));
        // Point directly ON the right vertical edge (num == mx * dy) still hits it (kills `<` -> `<=`).
        assert_eq!(
            find_bridge_vertex(&box_ring, Point::mm(20.0, 12.0)),
            Some(1)
        );
        // Point outside to the right hits nothing -> None.
        assert_eq!(find_bridge_vertex(&box_ring, Point::mm(30.0, 15.0)), None);

        // Two competing edges with DIFFERENT dy and non-zero loy:
        // 1) (16,2)->(22,8) has dy=6, at y=6 x=20 vs vertical (19,0)->(19,10) at x=19 (kills hiy-loy -> +).
        let diff_dy = vec![
            Point::mm(0.0, 0.0),
            Point::mm(19.0, 0.0),
            Point::mm(19.0, 10.0),
            Point::mm(24.0, 10.0),
            Point::mm(22.0, 8.0),
            Point::mm(16.0, 2.0),
            Point::mm(24.0, 2.0),
            Point::mm(24.0, 12.0),
            Point::mm(0.0, 12.0),
        ];
        assert_eq!(find_bridge_vertex(&diff_dy, Point::mm(5.0, 6.0)), Some(2));
        // 2) (26,2)->(20,8) has at y=6 x=22 vs vertical (19,0)->(19,10) at x=19 (kills my-loy -> +).
        let diff_loy = vec![
            Point::mm(0.0, 0.0),
            Point::mm(19.0, 0.0),
            Point::mm(19.0, 10.0),
            Point::mm(28.0, 10.0),
            Point::mm(20.0, 8.0),
            Point::mm(26.0, 2.0),
            Point::mm(28.0, 2.0),
            Point::mm(28.0, 12.0),
            Point::mm(0.0, 12.0),
        ];
        assert_eq!(find_bridge_vertex(&diff_loy, Point::mm(5.0, 6.0)), Some(2));

        // Slanted edge with reflex vertex strictly inside triangle (M, I, P) plus an outside vertex
        // (6, 6) just left of M->P (kills `mx * den` -> `+` / `/`), and two reflex vertices where
        // true slope (rx - mx) disagrees with (rx + mx) and (rx / mx).
        let slanted_reflex = vec![
            Point::mm(0.0, 0.0),
            Point::mm(16.0, 0.0),
            Point::mm(24.0, 16.0), // at y=4, x=18; P = (24,16)
            Point::mm(14.0, 7.0), // strictly inside triangle (5,4)-(18,4)-(24,16), slope 3/9 = 0.33
            Point::mm(6.0, 6.0), // strictly outside M->P (slope 2/1 = 2.0 > 12/19), would flip if msx shifted left
            Point::mm(0.0, 16.0),
        ];
        assert_eq!(
            find_bridge_vertex(&slanted_reflex, Point::mm(5.0, 4.0)),
            Some(3)
        );
        // Decoy vertex (6,5) outside true triangle (5,4)-(18,4)-(24,16) must NOT beat P=(24,16);
        // kills `msx = mx * den` -> `mx + den` / `mx / den`.
        let msx_guard = vec![
            Point::mm(0.0, 0.0),
            Point::mm(16.0, 0.0),
            Point::mm(24.0, 16.0),
            Point::mm(6.0, 5.0),
            Point::mm(0.0, 16.0),
        ];
        assert_eq!(find_bridge_vertex(&msx_guard, Point::mm(5.0, 4.0)), Some(2));

        let slope_sub = vec![
            Point::mm(0.0, 0.0),
            Point::mm(20.0, 0.0),
            Point::mm(20.0, 11.0),
            Point::mm(12.0, 6.8), // M=(10,6): dx=2, dy=0.8 (slope 0.4 < 0.5)
            Point::mm(15.0, 7.5), // M=(10,6): dx=5, dy=1.5 (slope 0.3 < 0.4 -> wins!)
            Point::mm(0.0, 11.0),
        ];
        assert_eq!(
            find_bridge_vertex(&slope_sub, Point::mm(10.0, 6.0)),
            Some(4)
        );

        // Slanted edge larger-X endpoint selection (both rising and falling edges).
        let pentagon = vec![
            Point::mm(0.0, 0.0),
            Point::mm(20.0, 0.0),
            Point::mm(24.0, 10.0),
            Point::mm(20.0, 20.0),
            Point::mm(0.0, 20.0),
        ];
        assert_eq!(find_bridge_vertex(&pentagon, Point::mm(5.0, 5.0)), Some(2));
        assert_eq!(find_bridge_vertex(&pentagon, Point::mm(5.0, 15.0)), Some(2));

        // select_vertex_occurrence: wrap-around at index 0 and index n-1, plus duplicated vertex.
        let wrap_ring = vec![
            Point::mm(0.0, 0.0),
            Point::mm(10.0, 0.0),
            Point::mm(10.0, 10.0),
            Point::mm(0.0, 10.0),
        ];
        assert_eq!(
            select_vertex_occurrence(&wrap_ring, Point::mm(0.0, 0.0), Point::mm(5.0, 5.0), 2),
            0
        );
        assert_eq!(
            select_vertex_occurrence(&wrap_ring, Point::mm(0.0, 10.0), Point::mm(5.0, 5.0), 1),
            3
        );
        let bridged_ring = vec![
            Point::mm(0.0, 0.0),
            Point::mm(20.0, 0.0),
            Point::mm(20.0, 10.0), // idx 2: prev=(20,0), next=(12,8) -> cone is lower-left
            Point::mm(12.0, 8.0),
            Point::mm(12.0, 6.0),
            Point::mm(10.0, 6.0),
            Point::mm(10.0, 8.0),
            Point::mm(12.0, 8.0),
            Point::mm(20.0, 10.0), // idx 8: prev=(12,8), next=(0,10) -> cone is upper-left
            Point::mm(0.0, 10.0),
        ];
        assert_eq!(
            select_vertex_occurrence(
                &bridged_ring,
                Point::mm(20.0, 10.0),
                Point::mm(15.0, 9.5),
                0
            ),
            8
        );
        assert_eq!(
            select_vertex_occurrence(
                &bridged_ring,
                Point::mm(20.0, 10.0),
                Point::mm(15.0, 2.0),
                0
            ),
            2
        );

        // in_interior_cone: convex, straight (turn == 0), and reflex.
        assert!(in_interior_cone(
            Point::mm(0.0, 0.0),
            Point::mm(5.0, 0.0),
            Point::mm(10.0, 0.0),
            Point::mm(5.0, 5.0)
        ));
        assert!(!in_interior_cone(
            Point::mm(0.0, 0.0),
            Point::mm(5.0, 0.0),
            Point::mm(10.0, 0.0),
            Point::mm(5.0, -5.0)
        ));
        assert!(in_interior_cone(
            Point::mm(0.0, 0.0),
            Point::mm(10.0, 0.0),
            Point::mm(10.0, 10.0),
            Point::mm(5.0, 5.0)
        ));
        assert!(!in_interior_cone(
            Point::mm(0.0, 0.0),
            Point::mm(10.0, 0.0),
            Point::mm(10.0, 10.0),
            Point::mm(15.0, 5.0)
        ));
        assert!(in_interior_cone(
            Point::mm(10.0, 10.0),
            Point::mm(10.0, 0.0),
            Point::mm(0.0, 0.0),
            Point::mm(15.0, 5.0)
        ));
        assert!(!in_interior_cone(
            Point::mm(10.0, 10.0),
            Point::mm(10.0, 0.0),
            Point::mm(0.0, 0.0),
            Point::mm(5.0, 5.0)
        ));
    }
}
