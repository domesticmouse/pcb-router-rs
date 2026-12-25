use pcb_core::{
    DebugLayer, DebugOverlay, DebugPrimitive, LayerId, NetId, Nm, Point, Rect, RoutingSolution,
    Track, Via,
};

use crate::grid::{Cell, GridEngine, NetRoute};

impl<'a> GridEngine<'a> {
    pub(crate) fn emit_net_geometry(&self, route: &NetRoute, solution: &mut RoutingSolution) {
        let width = self.board.effective_trace_width(route.net_id);
        let pad_indices = self.pad_obstacles.pad_indices(route.net_id);

        for path in &route.paths {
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
                        self.push_track_segment(
                            solution,
                            route.net_id,
                            layer,
                            seg_start,
                            path[i],
                            width,
                        );
                        seg_start = path[i];
                        cur_dx = ndx;
                        cur_dy = ndy;
                        i += 1;
                    }
                }
                self.push_track_segment(solution, route.net_id, layer, seg_start, path[i], width);
                run_start = i;
            }
        }

        // Emit deduplicated off-grid pad entry stubs once per visited `(pad.id, layer)` across
        // all cells visited by this net (including via-only touches and 1-cell via-barrel taps).
        for &pad_idx in pad_indices {
            let pad = &self.board.pads[pad_idx];
            let (gx, gy) = self.snap_point(pad.position);
            let pt = self.cell_point(gx, gy);
            if pad.position == pt {
                continue;
            }
            for l in 0..self.geom.nl {
                let layer = self.board.layers[l as usize].id;
                if !pad.layers.contains(layer) {
                    continue;
                }
                let cell_idx = self.idx(gx, gy, l);
                if route.track_cells.binary_search(&cell_idx).is_ok() {
                    solution.tracks.push(Track {
                        net: route.net_id,
                        layer,
                        start: pt,
                        end: pad.position,
                        width,
                    });
                }
            }
        }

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
    }

    fn push_track_segment(
        &self,
        solution: &mut RoutingSolution,
        net: NetId,
        layer: LayerId,
        a: Cell,
        b: Cell,
        width: Nm,
    ) {
        let pa = self.cell_point(a.x, a.y);
        let pb = self.cell_point(b.x, b.y);
        if pa != pb {
            solution.tracks.push(Track {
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
