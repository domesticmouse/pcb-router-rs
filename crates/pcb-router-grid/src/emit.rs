use pcb_core::distance::{
    point_to_pad_distance_nm, point_to_segment_distance_nm, segment_to_pad_distance_nm,
};
use pcb_core::{
    DebugLayer, DebugOverlay, DebugPrimitive, LayerId, NetId, Nm, Point, Rect, RoutingSolution,
    Segment, Track, Via,
};

use crate::astar::CONTACT_EPS_NM;
use crate::grid::{Cell, GridEngine, NetRoute, ResolvedPadEntry};

impl<'a> GridEngine<'a> {
    pub(crate) fn emit_net_geometry(&self, route: &NetRoute, solution: &mut RoutingSolution) {
        let width = self.board.effective_trace_width(route.net_id);
        self.emit_path_tracks(route.net_id, width, &route.paths, &mut solution.tracks);

        for &(vx, vy, l_lo, l_hi) in &route.vias {
            solution.vias.push(Via {
                net: route.net_id,
                position: self.cell_point(vx, vy),
                diameter: self.board.rules.via_diameter,
                drill: self.board.rules.via_drill,
                start_layer: self.board.layers[l_lo as usize].id,
                end_layer: self.board.layers[l_hi as usize].id,
            });
        }

        for &(seg, l) in &route.stub_segments {
            solution.tracks.push(Track {
                net: route.net_id,
                layer: self.board.layers[l as usize].id,
                start: seg.start,
                end: seg.end,
                width,
            });
        }
    }

    pub(crate) fn emit_path_tracks(
        &self,
        net_id: NetId,
        width: Nm,
        paths: &[Vec<Cell>],
        tracks: &mut Vec<Track>,
    ) {
        for path in paths {
            if path.len() < 2 {
                continue;
            }
            // Split path into same-layer runs and merge collinear steps.
            let mut run_start = 0usize;
            while run_start + 1 < path.len() {
                if path[run_start].l != path[run_start + 1].l {
                    run_start += 1;
                    continue;
                }
                let layer = self.board.layers[path[run_start].l as usize].id;
                let mut seg_start = path[run_start];
                let mut cur_dx = path[run_start + 1].x as i32 - seg_start.x as i32;
                let mut cur_dy = path[run_start + 1].y as i32 - seg_start.y as i32;
                let mut i = run_start + 1;

                while i + 1 < path.len() && path[i + 1].l == path[i].l {
                    let ndx = path[i + 1].x as i32 - path[i].x as i32;
                    let ndy = path[i + 1].y as i32 - path[i].y as i32;
                    if ndx == cur_dx && ndy == cur_dy {
                        i += 1;
                    } else {
                        self.push_track_segment(tracks, net_id, layer, seg_start, path[i], width);
                        seg_start = path[i];
                        cur_dx = ndx;
                        cur_dy = ndy;
                        i += 1;
                    }
                }
                self.push_track_segment(tracks, net_id, layer, seg_start, path[i], width);
                run_start = i;
            }
        }
    }

    /// Compute deduplicated contact-only off-grid pad stubs `(Segment, layer_idx)` and their
    /// snapped interior grid check cells for `route` so both occupancy stamping and geometry
    /// emission share the exact same single source of truth.
    ///
    /// Checks Electrical Contact (`<= CONTACT_EPS_NM`) against ANY emitted track passing through
    /// `pt` (including the interior of collinear-merged tracks on 0-step short-circuits) as well
    /// as any coaxial via spanning `c.l` at `pt`.
    pub(crate) fn compute_contact_only_stubs(
        &self,
        net_id: NetId,
        width: Nm,
        paths: &[Vec<Cell>],
        vias: &[(u32, u32, u8, u8)],
        pad_entries: &[ResolvedPadEntry],
    ) -> (Vec<(Segment, u8)>, Vec<usize>) {
        let mut endpoint_cells: Vec<usize> = Vec::with_capacity(paths.len() * 2);
        let mut has_single_cell_path = false;
        for path in paths {
            if path.len() == 1 {
                has_single_cell_path = true;
            }
            if let Some(&first) = path.first() {
                endpoint_cells.push(self.idx(first.x, first.y, first.l));
            }
            if let Some(&last) = path.last() {
                endpoint_cells.push(self.idx(last.x, last.y, last.l));
            }
        }
        endpoint_cells.sort_unstable();
        endpoint_cells.dedup();

        // Fast path: if every visited endpoint entry is a Tier-1a cell (strictly inside/on pad
        // copper) and there are no 0-step single-cell paths, every pad endpoint already has an
        // incident track segment or coaxial via achieving Electrical Contact.
        let any_possible_stub = has_single_cell_path
            || pad_entries
                .iter()
                .any(|e| !e.is_tier1a && endpoint_cells.binary_search(&e.cell_idx).is_ok());
        if !any_possible_stub {
            return (Vec::new(), Vec::new());
        }

        let mut net_tracks = Vec::new();
        self.emit_path_tracks(net_id, width, paths, &mut net_tracks);

        let half_v = self.board.rules.via_diameter.half_f64();
        let pitch_f = self.geom.pitch as f64;
        let mut seen_pairs: Vec<(usize, usize)> = Vec::new();
        let mut stub_segments: Vec<(Segment, u8)> = Vec::new();
        let mut stub_check_cells: Vec<usize> = Vec::new();

        for entry in pad_entries {
            if endpoint_cells.binary_search(&entry.cell_idx).is_err() {
                continue;
            }
            if seen_pairs.contains(&(entry.pad_idx, entry.cell_idx)) {
                continue;
            }
            let pad = &self.board.pads[entry.pad_idx];
            let c = self.cell_of(entry.cell_idx);
            let pt = self.cell_point(c.x, c.y);
            if pt == pad.position {
                continue;
            }
            let layer = self.board.layers[c.l as usize].id;

            let track_contacts = net_tracks.iter().any(|t| {
                if t.layer != layer {
                    return false;
                }
                let seg = Segment::new(t.start, t.end);
                point_to_segment_distance_nm(pt, seg) <= CONTACT_EPS_NM
                    && segment_to_pad_distance_nm(seg, pad) - t.width.half_f64() <= CONTACT_EPS_NM
            });
            if track_contacts {
                continue;
            }

            let via_contacts = vias.iter().any(|&(vx, vy, l_lo, l_hi)| {
                vx == c.x
                    && vy == c.y
                    && c.l >= l_lo
                    && c.l <= l_hi
                    && point_to_pad_distance_nm(pt, pad) - half_v <= CONTACT_EPS_NM
            });
            if via_contacts {
                continue;
            }

            seen_pairs.push((entry.pad_idx, entry.cell_idx));
            let stub = Segment::new(pt, pad.position);
            stub_segments.push((stub, c.l));

            // Record snapped interior grid cells along the stub so PathFinder conflict checks
            // detect foreign tracks crossing a multi-pitch Tier-2 stub symmetrically.
            let len_nm = pt.distance_nm(pad.position);
            let steps = ((len_nm / (pitch_f * 0.5)).ceil() as usize).max(1);
            for s in 0..=steps {
                let t = s as f64 / steps as f64;
                let sample = Point::nm(
                    (pt.x.0 as f64 + (pad.position.x.0 - pt.x.0) as f64 * t).round() as i64,
                    (pt.y.0 as f64 + (pad.position.y.0 - pt.y.0) as f64 * t).round() as i64,
                );
                let (sx, sy) = self.snap_point(sample);
                stub_check_cells.push(self.idx(sx, sy, c.l));
            }
        }

        stub_check_cells.sort_unstable();
        stub_check_cells.dedup();
        (stub_segments, stub_check_cells)
    }

    fn push_track_segment(
        &self,
        tracks: &mut Vec<Track>,
        net: NetId,
        layer: LayerId,
        a: Cell,
        b: Cell,
        width: Nm,
    ) {
        let pa = self.cell_point(a.x, a.y);
        let pb = self.cell_point(b.x, b.y);
        if pa != pb {
            tracks.push(Track {
                net,
                layer,
                start: pa,
                end: pb,
                width,
            });
        }
    }

    pub(crate) fn build_debug_overlay(&self) -> DebugOverlay {
        let mut overlay = DebugOverlay::new();
        let max_hist = self.history.iter().copied().max().unwrap_or(0);
        if max_hist == 0 {
            return overlay;
        }

        let mut layer = DebugLayer::new("pathfinder-congestion");
        let half = Nm(self.geom.pitch / 2);
        for y in 0..self.geom.ny {
            for x in 0..self.geom.nx {
                let mut cell_h = 0u32;
                for l in 0..self.geom.nl {
                    cell_h = cell_h.max(self.history[self.idx(x, y, l)]);
                }
                if cell_h > 0 {
                    let pt = self.cell_point(x, y);
                    let intensity = (cell_h as f32 / max_hist as f32).clamp(0.15, 0.75);
                    layer.primitives.push(DebugPrimitive::Rect {
                        rect: Rect::new(
                            Point::new(pt.x - half, pt.y - half),
                            Point::new(pt.x + half, pt.y + half),
                        ),
                        fill: "#f59e0b".to_string(),
                        opacity: intensity * 0.5,
                    });
                }
            }
        }
        overlay.push_layer(layer);
        overlay
    }
}
