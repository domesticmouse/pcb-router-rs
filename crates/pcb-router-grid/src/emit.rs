use pcb_core::distance::{
    point_to_pad_distance_nm, point_to_segment_distance_nm, segment_to_pad_distance_nm,
};
use pcb_core::{
    CONTACT_EPS_NM, DebugLayer, DebugOverlay, DebugPrimitive, LayerId, NetId, Nm, Point, Rect,
    RoutingSolution, Segment, Track, Via,
};

use crate::grid::{Cell, GridEngine, NeckedStubCheck, NetRoute, ResolvedPadEntry, StubSegment};

/// Output of [`GridEngine::compute_contact_only_stubs`].
pub(crate) struct ComputedStubs {
    pub(crate) stub_segments: Vec<StubSegment>,
    pub(crate) stub_check_cells: Vec<usize>,
    pub(crate) necked_stub_checks: Vec<NeckedStubCheck>,
}

impl<'a> GridEngine<'a> {
    pub(crate) fn emit_net_geometry(&self, route: &NetRoute, solution: &mut RoutingSolution) {
        let width = self.board.effective_trace_width(route.net_id);
        let via_diameter = self.board.effective_via_diameter(route.net_id);
        let via_drill = self.board.effective_via_drill(route.net_id);
        self.emit_path_tracks(route.net_id, width, &route.paths, &mut solution.tracks);

        for &(vx, vy, l_lo, l_hi) in &route.vias {
            solution.vias.push(Via {
                net: route.net_id,
                position: self.cell_point(vx, vy),
                diameter: via_diameter,
                drill: via_drill,
                start_layer: self.board.layers[l_lo as usize].id,
                end_layer: self.board.layers[l_hi as usize].id,
                protection: None,
                kind: pcb_core::ViaKind::Standard,
                flashed_layers: None,
                remove_unused_layers: false,
                keep_end_layers: false,
            });
        }

        for stub in &route.stub_segments {
            solution.tracks.push(Track {
                net: route.net_id,
                layer: self.board.layers[stub.layer as usize].id,
                start: stub.seg.start,
                end: stub.seg.end,
                width: stub.width,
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

    /// Compute deduplicated contact-only off-grid pad stubs (`StubSegment`), O(1) check cells for
    /// full-width stubs, and per-stub check cells for necked (`stub_width < width`) stubs so both
    /// occupancy stamping and geometry emission share the exact same single source of truth.
    ///
    /// Preserves Electrical Contact (`<= CONTACT_EPS_NM`) skip behavior for full-width entries
    /// (`entry.stub_width == width`) against ANY emitted track passing through `pt` or coaxial via
    /// spanning `c.l` at `pt`, while always emitting `StubSegment` for Tier-2 necked entries.
    pub(crate) fn compute_contact_only_stubs(
        &self,
        net_id: NetId,
        width: Nm,
        paths: &[Vec<Cell>],
        vias: &[(u32, u32, u8, u8)],
        pad_entries: &[ResolvedPadEntry],
    ) -> ComputedStubs {
        let mut endpoint_cells: Vec<usize> = Vec::with_capacity(paths.len() * 2);
        for path in paths {
            if let Some(&first) = path.first() {
                endpoint_cells.push(self.idx(first.x, first.y, first.l));
            }
            if let Some(&last) = path.last() {
                endpoint_cells.push(self.idx(last.x, last.y, last.l));
            }
        }
        endpoint_cells.sort_unstable();
        endpoint_cells.dedup();

        let mut net_tracks = Vec::new();
        self.emit_path_tracks(net_id, width, paths, &mut net_tracks);

        let half_v = self.board.effective_via_diameter(net_id).half_f64();
        let mut seen_pairs: Vec<(usize, usize)> = Vec::new();
        let mut stub_segments: Vec<StubSegment> = Vec::new();
        let mut stub_check_cells: Vec<usize> = Vec::new();
        let mut necked_stub_checks: Vec<NeckedStubCheck> = Vec::new();

        for entry in pad_entries {
            if endpoint_cells.binary_search(&entry.cell_idx).is_err() {
                continue;
            }
            if seen_pairs.contains(&(entry.pad_idx, entry.cell_idx)) {
                continue;
            }
            let pad = &self.board.pads[entry.pad_idx];
            let pad_center = pad.copper_center();
            let c = self.cell_of(entry.cell_idx);
            let pt = self.cell_point(c.x, c.y);
            if pt == pad_center {
                continue;
            }

            if entry.stub_width == width {
                let layer = self.board.layers[c.l as usize].id;
                let track_contacts = net_tracks.iter().any(|t| {
                    if t.layer != layer {
                        return false;
                    }
                    let seg = Segment::new(t.start, t.end);
                    point_to_segment_distance_nm(pt, seg) <= CONTACT_EPS_NM
                        && segment_to_pad_distance_nm(seg, pad) - t.width.half_f64()
                            <= CONTACT_EPS_NM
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
            }

            seen_pairs.push((entry.pad_idx, entry.cell_idx));
            let stub_seg = StubSegment {
                seg: Segment::new(pt, pad_center),
                layer: c.l,
                width: entry.stub_width,
            };
            let stub_idx = stub_segments.len();
            stub_segments.push(stub_seg);

            // Record snapped interior grid cells along the stub so PathFinder conflict checks
            // detect foreign tracks crossing a multi-pitch Tier-2 stub symmetrically.
            self.record_stub_check_cells(
                &stub_seg,
                stub_idx,
                width,
                &mut stub_check_cells,
                &mut necked_stub_checks,
            );
        }

        stub_check_cells.sort_unstable();
        stub_check_cells.dedup();
        ComputedStubs {
            stub_segments,
            stub_check_cells,
            necked_stub_checks,
        }
    }

    /// Sample snapped interior grid cells along `stub`, routing full-width stubs to
    /// `stub_check_cells` and necked stubs (`stub.width < active_w`) to `necked_stub_checks`.
    pub(crate) fn record_stub_check_cells(
        &self,
        stub: &StubSegment,
        stub_idx: usize,
        active_w: Nm,
        stub_check_cells: &mut Vec<usize>,
        necked_stub_checks: &mut Vec<NeckedStubCheck>,
    ) {
        let seg = stub.seg;
        let (sx0, sy0) = self.snap_point(seg.start);
        let (sx1, sy1) = self.snap_point(seg.end);
        let steps = sx0.abs_diff(sx1).saturating_add(sy0.abs_diff(sy1)).max(1) as usize;
        let push_samples = |target: &mut Vec<usize>| {
            for s in 0..=steps {
                let t = s as f64 / steps as f64;
                let sample = Point::nm(
                    (seg.start.x.0 as f64 + (seg.end.x.0 - seg.start.x.0) as f64 * t).round()
                        as i64,
                    (seg.start.y.0 as f64 + (seg.end.y.0 - seg.start.y.0) as f64 * t).round()
                        as i64,
                );
                let (cx, cy) = self.snap_point(sample);
                target.push(self.idx(cx, cy, stub.layer));
            }
        };
        if stub.width < active_w {
            let mut cells = Vec::with_capacity(steps + 1);
            push_samples(&mut cells);
            cells.sort_unstable();
            cells.dedup();
            necked_stub_checks.push(NeckedStubCheck { stub_idx, cells });
        } else {
            push_samples(stub_check_cells);
        }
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
        let max_hist_diag = self.history_diag.iter().copied().max().unwrap_or(0);
        let max_all = max_hist.max(max_hist_diag);
        if max_all == 0 {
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
                    let intensity = (cell_h as f32 / max_all as f32).clamp(0.15, 0.75);
                    layer.primitives.push(DebugPrimitive::Rect {
                        rect: Rect::new(
                            Point::new(pt.x - half, pt.y - half),
                            Point::new(pt.x + half, pt.y + half),
                        ),
                        fill: "#f59e0b".to_string(),
                        opacity: intensity * 0.5,
                    });
                }
                if x + 1 < self.geom.nx && y + 1 < self.geom.ny {
                    let mut diag_h = 0u32;
                    for l in 0..self.geom.nl {
                        diag_h = diag_h.max(self.history_diag[self.idx(x, y, l)]);
                    }
                    if diag_h > 0 {
                        let p00 = self.cell_point(x, y);
                        let p11 = self.cell_point(x + 1, y + 1);
                        let intensity = (diag_h as f32 / max_all as f32).clamp(0.15, 0.75);
                        layer.primitives.push(DebugPrimitive::Rect {
                            rect: Rect::new(p00, p11),
                            fill: "#f59e0b".to_string(),
                            opacity: intensity * 0.5,
                        });
                    }
                }
            }
        }
        overlay.push_layer(layer);
        overlay
    }
}

#[cfg(test)]
mod tests {
    use pcb_core::{Board, DesignRules, LayerId, LayerSet, Nm, PadShape, Point, Rect};

    use crate::GridConfig;
    use crate::grid::{Cell, GridEngine, ResolvedPadEntry};

    #[test]
    fn compute_contact_only_stubs_handles_via_contact_bounds_and_multipitch_check_cells() {
        let mut b = Board::builder("emit_stubs", Rect::from_mm(0.0, 0.0, 10.0, 10.0))
            .layers(4)
            .rules(DesignRules {
                trace_width: Nm::from_mm(0.2),
                clearance: Nm::from_mm(0.2),
                via_diameter: Nm::from_mm(0.6), // half_v = 0.3mm = 300_000nm
                via_drill: Nm::from_mm(0.3),
                edge_clearance: Nm::from_mm(0.2),
                ..Default::default()
            });
        let n1 = b.add_net("N1");
        // Pad 0 at (3.25mm, 3.0mm), circle d=0.4mm (r=0.2mm):
        // From grid cell (6, 6) = (3.0mm, 3.0mm), dist to pad copper = 0.25 - 0.20 = 0.05mm <= half_v (0.3mm)
        b.add_pad(
            "P0",
            Point::mm(3.25, 3.0),
            PadShape::Circle {
                diameter: Nm::from_mm(0.4),
            },
            0,
            LayerSet::All,
            Some(n1),
            None,
        );
        // Pad 1 at (4.0mm, 3.0mm), circle d=0.4mm (r=0.2mm):
        // From grid cell (6, 6) = (3.0mm, 3.0mm), dist to pad copper = 1.0 - 0.2 = 0.8mm > half_v (0.3mm)
        b.add_pad(
            "P1",
            Point::mm(4.0, 3.0),
            PadShape::Circle {
                diameter: Nm::from_mm(0.4),
            },
            0,
            LayerSet::All,
            Some(n1),
            None,
        );
        // Pad 2 at (3.02mm, 3.01mm) (near (6,6) on 0.5mm pitch) for multi-pitch diagonal stub from (4,4)
        b.add_pad(
            "P2",
            Point::mm(3.02, 3.01),
            PadShape::Circle {
                diameter: Nm::from_mm(0.2),
            },
            0,
            LayerSet::Single(LayerId(0)),
            Some(n1),
            None,
        );
        let board = b.build();
        let cfg = GridConfig {
            pitch: Nm::from_mm(0.5),
            ..Default::default()
        };
        let engine = GridEngine::new(&board, &cfg).expect("engine");

        // 1. Via contact tests at cell (6, 6, l=1):
        let c1 = Cell { x: 6, y: 6, l: 1 };
        let idx1 = engine.idx(6, 6, 1);
        let paths = vec![vec![c1]];
        let w = board.rules.trace_width;
        let entry_p0 = vec![ResolvedPadEntry {
            pad_idx: 0,
            cell_idx: idx1,
            is_tier3: false,
            stub_width: w,
        }];
        // Matching via covering l=1 (exact lower bound l_lo=1 and exact upper bound l_hi=1) -> 0 stubs
        for span in [(1, 2), (0, 1), (0, 2)] {
            let computed = engine.compute_contact_only_stubs(
                n1,
                w,
                &paths,
                &[(6, 6, span.0, span.1)],
                &entry_p0,
            );
            assert!(
                computed.stub_segments.is_empty(),
                "via span {span:?} should contact P0"
            );
        }
        // Mismatched vx, mismatched vy, c.l < l_lo, c.l > l_hi -> each emits 1 stub
        for bad_via in [(5, 6, 0, 3), (6, 5, 0, 3), (6, 6, 2, 3), (6, 6, 0, 0)] {
            let computed = engine.compute_contact_only_stubs(n1, w, &paths, &[bad_via], &entry_p0);
            assert_eq!(
                computed.stub_segments.len(),
                1,
                "bad via {bad_via:?} must not suppress stub"
            );
        }
        // Coaxial via on P1 where dist - half_v > CONTACT_EPS_NM -> emits 1 stub
        let entry_p1 = vec![ResolvedPadEntry {
            pad_idx: 1,
            cell_idx: idx1,
            is_tier3: false,
            stub_width: w,
        }];
        let computed_far =
            engine.compute_contact_only_stubs(n1, w, &paths, &[(6, 6, 0, 3)], &entry_p1);
        assert_eq!(
            computed_far.stub_segments.len(),
            1,
            "too-far via must not suppress stub for P1"
        );

        // 2. Multi-pitch diagonal stub from (4,4,0) -> P2 near (6,6,0) and reverse (8,8,0) -> P2:
        let c_lo = Cell { x: 4, y: 4, l: 0 };
        let computed_diag = engine.compute_contact_only_stubs(
            n1,
            w,
            &[vec![c_lo]],
            &[],
            &[ResolvedPadEntry {
                pad_idx: 2,
                cell_idx: engine.idx(4, 4, 0),
                is_tier3: false,
                stub_width: w,
            }],
        );
        assert_eq!(computed_diag.stub_segments.len(), 1);
        assert!(computed_diag.necked_stub_checks.is_empty());
        assert_eq!(
            computed_diag.stub_check_cells,
            vec![
                engine.idx(4, 4, 0),
                engine.idx(5, 5, 0),
                engine.idx(6, 6, 0),
            ],
            "2-pitch diagonal stub must record all 3 interior/endpoint snapped cells"
        );

        let c_hi = Cell { x: 8, y: 8, l: 0 };
        let computed_rev = engine.compute_contact_only_stubs(
            n1,
            w,
            &[vec![c_hi]],
            &[],
            &[ResolvedPadEntry {
                pad_idx: 2,
                cell_idx: engine.idx(8, 8, 0),
                is_tier3: false,
                stub_width: w,
            }],
        );
        assert_eq!(computed_rev.stub_segments.len(), 1);
        assert!(computed_rev.necked_stub_checks.is_empty());
        assert_eq!(
            computed_rev.stub_check_cells,
            vec![
                engine.idx(6, 6, 0),
                engine.idx(7, 7, 0),
                engine.idx(8, 8, 0),
            ],
            "reverse 2-pitch diagonal stub must record all 3 snapped cells"
        );

        // 3. Necked stub (stub_width < active_w) routes check cells to necked_stub_checks,
        //    leaving stub_check_cells empty (kills `< -> >` in record_stub_check_cells).
        let neck_w = Nm::from_mm(0.15);
        let computed_neck = engine.compute_contact_only_stubs(
            n1,
            w,
            &[vec![c_lo]],
            &[],
            &[ResolvedPadEntry {
                pad_idx: 2,
                cell_idx: engine.idx(4, 4, 0),
                is_tier3: false,
                stub_width: neck_w,
            }],
        );
        assert_eq!(computed_neck.stub_segments.len(), 1);
        assert_eq!(computed_neck.stub_segments[0].width, neck_w);
        assert!(computed_neck.stub_check_cells.is_empty());
        assert_eq!(computed_neck.necked_stub_checks.len(), 1);
        assert_eq!(computed_neck.necked_stub_checks[0].stub_idx, 0);
        assert_eq!(
            computed_neck.necked_stub_checks[0].cells,
            vec![
                engine.idx(4, 4, 0),
                engine.idx(5, 5, 0),
                engine.idx(6, 6, 0),
            ]
        );
    }

    #[test]
    fn build_debug_overlay_folds_history_diag_half_cell_rects_and_normalizes() {
        use pcb_core::DebugPrimitive;

        let b = Board::builder("debug_diag", Rect::from_mm(0.0, 0.0, 4.0, 4.0)).layers(2);
        let board = b.build();
        let cfg = GridConfig {
            pitch: Nm::from_mm(0.5),
            ..Default::default()
        };
        let mut engine = GridEngine::new(&board, &cfg).expect("engine");

        // 1. All-zero history & history_diag -> empty overlay.
        assert!(engine.build_debug_overlay().layers.is_empty());

        // 2. Non-zero history_diag ONLY on layer 1 at (2, 3): emits half-cell-offset rect
        //    Rect::new((1.0, 1.5), (1.5, 2.0)) centered at (2.5, 3.5) * pitch.
        let diag_idx = engine.idx(2, 3, 1);
        engine.history_diag[diag_idx] = 400;
        let ov_diag_only = engine.build_debug_overlay();
        assert_eq!(ov_diag_only.layers.len(), 1);
        assert_eq!(ov_diag_only.layers[0].name, "pathfinder-congestion");
        assert_eq!(ov_diag_only.layers[0].primitives.len(), 1);
        match &ov_diag_only.layers[0].primitives[0] {
            DebugPrimitive::Rect {
                rect,
                fill,
                opacity,
            } => {
                assert_eq!(
                    *rect,
                    Rect::new(engine.cell_point(2, 3), engine.cell_point(3, 4))
                );
                assert_eq!(fill, "#f59e0b");
                assert!((*opacity - 0.375).abs() < 1e-6, "got opacity {opacity}");
            }
            other => panic!("expected Rect primitive, got {other:?}"),
        }

        // 3. Combined history (100 at (1, 1, 0)) + history_diag (400 at (2, 3, 1)) normalizes
        //    both against max(100, 400) = 400; border history_diag at x=nx-1 / y=ny-1 is skipped.
        let cell_idx = engine.idx(1, 1, 0);
        engine.history[cell_idx] = 100;
        let bx = engine.geom.nx - 1;
        let by = engine.geom.ny - 1;
        let bx_idx = engine.idx(bx, 2, 0);
        let by_idx = engine.idx(2, by, 0);
        engine.history_diag[bx_idx] = 200;
        engine.history_diag[by_idx] = 200;
        let ov_both = engine.build_debug_overlay();
        assert_eq!(ov_both.layers.len(), 1);
        assert_eq!(
            ov_both.layers[0].primitives.len(),
            2,
            "border diagonal entries must not emit out-of-bounds rects"
        );
        let half = Nm(engine.geom.pitch / 2);
        let pt11 = engine.cell_point(1, 1);
        let expected_cell_rect = Rect::new(
            Point::new(pt11.x - half, pt11.y - half),
            Point::new(pt11.x + half, pt11.y + half),
        );
        match &ov_both.layers[0].primitives[0] {
            DebugPrimitive::Rect { rect, opacity, .. } => {
                assert_eq!(*rect, expected_cell_rect);
                assert!(
                    (*opacity - 0.125).abs() < 1e-6,
                    "cell history must normalize against max(max_hist, max_hist_diag)=400, got {opacity}"
                );
            }
            other => panic!("expected cell Rect, got {other:?}"),
        }
        match &ov_both.layers[0].primitives[1] {
            DebugPrimitive::Rect { rect, opacity, .. } => {
                assert_eq!(
                    *rect,
                    Rect::new(engine.cell_point(2, 3), engine.cell_point(3, 4))
                );
                assert!((*opacity - 0.375).abs() < 1e-6, "got opacity {opacity}");
            }
            other => panic!("expected diag Rect, got {other:?}"),
        }
    }
}
