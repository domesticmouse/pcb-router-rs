use pcb_core::{RouteError, RouteObserver, Segment};

use crate::grid::{Cell, FIXED_EDGE_NEARBY, GridEngine, PAD_EDGE_NEARBY};

use super::net_route::NetSearchContext;
use super::{DIRS, HeapItem, LayerBbox};

#[inline]
pub(super) fn octile_dist_to_tree(
    c: Cell,
    tree_bboxes: &[LayerBbox],
    ortho_cost: u32,
    diag_cost: u32,
    via_cost: u32,
) -> u32 {
    let mut best = u32::MAX;
    for (l_idx, bb) in tree_bboxes.iter().enumerate() {
        if !bb.populated {
            continue;
        }
        let dx = if c.x < bb.min_x {
            bb.min_x - c.x
        } else {
            c.x.saturating_sub(bb.max_x)
        };
        let dy = if c.y < bb.min_y {
            bb.min_y - c.y
        } else {
            c.y.saturating_sub(bb.max_y)
        };
        let dmin = dx.min(dy);
        let dmax = dx.max(dy);
        let planar = dmin
            .saturating_mul(diag_cost)
            .saturating_add((dmax - dmin).saturating_mul(ortho_cost));
        let layer_pen = if c.l as usize == l_idx { 0 } else { via_cost };
        best = best.min(planar.saturating_add(layer_pen));
    }
    best
}

impl<'a> GridEngine<'a> {
    pub(super) fn astar_search_to_tree(
        &mut self,
        ctx: NetSearchContext<'_>,
        sources: &[usize],
        tier3_source_cells: &[u32],
        tree_epoch: u32,
        tree_bboxes: &[LayerBbox],
        tier3_tree_cells: &[u32],
    ) -> Result<Vec<Cell>, RouteError> {
        let active_net = ctx.net_id;
        let active_w = ctx.active_w;
        let active_clr = ctx.active_clr;
        let present_penalty = ctx.present_penalty;
        let observer = ctx.observer;

        // Immediate 0-step short-circuit if any source cell is already stamped in `tree_gen`.
        for &src in sources {
            if self.tree_gen[src] == tree_epoch {
                return Ok(vec![self.cell_of(src)]);
            }
        }

        self.cur_gen = self.cur_gen.wrapping_add(1);
        if self.cur_gen == 0 {
            self.seen_gen.fill(0);
            self.cur_gen = 1;
        }
        let epoch = self.cur_gen;

        let ortho_cost = self.cfg.ortho_cost;
        let diag_cost = self.cfg.diag_cost;
        let via_cost = self.cfg.via_cost;

        self.heap.clear();
        for &src in sources {
            if self.seen_gen[src] == epoch {
                continue;
            }
            // Charge present occupancy and PathFinder history on the starting entry cell so
            // reversed A* steers away from congested pad-entry cells onto adjacent free cells.
            let occ = self.occ_track[src] as u32;
            let src_g = if occ > 0 {
                occ.saturating_mul(present_penalty)
                    .saturating_add(self.history[src])
            } else {
                self.history[src] / 4
            };
            self.seen_gen[src] = epoch;
            self.g_score[src] = src_g;
            self.parent[src] = u32::MAX;
            let c = self.cell_of(src);
            let h = octile_dist_to_tree(c, tree_bboxes, ortho_cost, diag_cost, via_cost);
            self.heap.push(HeapItem {
                f: src_g.saturating_add(h),
                g: src_g,
                idx: src as u32,
                dir: 8,
            });
            self.pushes += 1;
            #[cfg(test)]
            {
                self.total_astar_heap_seeds += 1;
            }
        }

        while let Some(item) = self.heap.pop() {
            let item_idx = item.idx as usize;
            if item.g != self.g_score[item_idx] {
                continue;
            }
            self.pops += 1;
            if (self.pops & 0x3FF) == 0 && observer.is_some_and(RouteObserver::is_cancelled) {
                return Err(RouteError::Cancelled);
            }
            if self.tree_gen[item_idx] == tree_epoch {
                // Reconstruct path from goal back to source.
                let mut rev = Vec::new();
                let mut cur = item.idx;
                while cur != u32::MAX {
                    let cur_usize = cur as usize;
                    rev.push(self.cell_of(cur_usize));
                    cur = self.parent[cur_usize];
                }
                rev.reverse();
                return Ok(rev);
            }

            let c = self.cell_of(item_idx);

            // 1. Planar octilinear moves on current layer `c.l` (skipped on track-disallowed layers).
            if !self.layer_track_disallowed[c.l as usize] {
                let pwr_ortho = self.layer_power_penalty_ortho[c.l as usize];
                let pwr_diag = self.layer_power_penalty_diag[c.l as usize];
                let c_flags = self.static_flags[item_idx];
                let is_tier3_source = tier3_source_cells.contains(&(item_idx as u32));
                for (dir_i, &(dx, dy)) in DIRS.iter().enumerate() {
                    let Some((nx, ny)) = self.offset_xy(c.x, c.y, dx, dy) else {
                        continue;
                    };
                    let nidx = self.idx(nx, ny, c.l);

                    let is_tier3_target = self.tree_gen[nidx] == tree_epoch
                        && tier3_tree_cells.contains(&(nidx as u32));
                    let blocked = self
                        .is_track_cell_statically_blocked(nx, ny, c.l, nidx, active_w)
                        || self.pad_obstacles.is_track_blocked(
                            self.geom,
                            self.board,
                            &self.pad_trees,
                            self.max_clr,
                            nidx,
                            active_net,
                            active_w,
                            active_clr,
                        )
                        || self.fixed_copper.is_track_blocked(
                            self.geom, self.board, nidx, active_net, active_w, active_clr,
                        );
                    if blocked && !is_tier3_target {
                        continue;
                    }

                    let is_diag = dx != 0 && dy != 0;
                    let mut diag_sq = 0usize;
                    let mut diag_is_slash = false;
                    let skip_tier3_edge = is_tier3_target || is_tier3_source;

                    // Enforce exact per-net static diagonal and orthogonal edge clearance
                    // (board substrate/cutouts & keepouts).
                    if is_diag {
                        let sx = c.x.min(nx);
                        let sy = c.y.min(ny);
                        diag_sq = self.idx(sx, sy, c.l);
                        diag_is_slash = dx == dy;
                        if self.is_diag_statically_blocked(
                            sx,
                            sy,
                            c.l,
                            diag_sq,
                            diag_is_slash,
                            active_w,
                        ) {
                            continue;
                        }
                    } else if !skip_tier3_edge {
                        let is_east = dy == 0;
                        let ex = c.x.min(nx);
                        let ey = c.y.min(ny);
                        let edge_idx = self.idx(ex, ey, c.l);
                        if self
                            .is_ortho_statically_blocked(ex, ey, c.l, edge_idx, is_east, active_w)
                        {
                            continue;
                        }
                    }

                    // Lazy exact BVH segment verification for foreign pads (incl. unflashed THT
                    // barrels) and fixed copper on both orthogonal and diagonal moves, gated by
                    // single-ALU proximity bit checks in `static_flags`.
                    if is_diag || !skip_tier3_edge {
                        let edge_flags = c_flags | self.static_flags[nidx];
                        if (edge_flags & PAD_EDGE_NEARBY) != 0 {
                            let seg =
                                Segment::new(self.cell_point(c.x, c.y), self.cell_point(nx, ny));
                            if self.is_segment_blocked_by_foreign_pad(
                                seg, c.l, active_net, active_w, active_clr,
                            ) {
                                continue;
                            }
                        }
                        if (edge_flags & FIXED_EDGE_NEARBY) != 0 {
                            let seg =
                                Segment::new(self.cell_point(c.x, c.y), self.cell_point(nx, ny));
                            if !self
                                .fixed_copper
                                .is_stub_clear_of_fixed(seg, c.l, active_net, active_w, self.board)
                            {
                                continue;
                            }
                        }
                    }

                    let mut step_cost = if is_diag { diag_cost } else { ortho_cost };

                    // Opt-in Power-layer fallback soft penalty (ADR-0009).
                    step_cost =
                        step_cost.saturating_add(if is_diag { pwr_diag } else { pwr_ortho });

                    // Pour-aware foreign-net crossing soft penalty (ADR-0011).
                    step_cost = step_cost.saturating_add(
                        self.pour_penalties
                            .step_penalty(nidx, active_net, is_diag, self.board),
                    );

                    // Bend penalty encourages clean, low-jog routes.
                    if item.dir < 8 && item.dir != dir_i as u8 {
                        step_cost = step_cost.saturating_add(self.cfg.bend_cost);
                    }

                    // Subtle preferred routing direction per layer (H/V alternating by default,
                    // or aligned with the Board Outline long axis on ADR-0011 Case-3 boards).
                    let prefer_horiz = self.layer_prefer_horiz[c.l as usize];
                    let wrong_dir = (dx == 0 && dy != 0 && prefer_horiz)
                        || (dy == 0 && dx != 0 && !prefer_horiz);
                    if wrong_dir {
                        step_cost = step_cost.saturating_add(self.cfg.layer_bias_cost);
                    }

                    // PathFinder congestion cost (present overuse + accumulated history).
                    let occ = self.occ_track[nidx] as u32;
                    if occ > 0 {
                        step_cost = step_cost
                            .saturating_add(occ.saturating_mul(present_penalty))
                            .saturating_add(self.history[nidx]);
                    } else {
                        step_cost = step_cost.saturating_add(self.history[nidx] / 4);
                    }

                    // Directional diagonal congestion cost (parallel 45° clearance + X-crossing).
                    if is_diag {
                        let diag_occ = if diag_is_slash {
                            self.occ_diag_slash[diag_sq] as u32
                        } else {
                            self.occ_diag_bslash[diag_sq] as u32
                        };
                        if diag_occ > 0 {
                            step_cost = step_cost
                                .saturating_add(diag_occ.saturating_mul(present_penalty))
                                .saturating_add(self.history_diag[diag_sq]);
                        } else {
                            step_cost = step_cost.saturating_add(self.history_diag[diag_sq] / 4);
                        }
                    }

                    let ng = item.g.saturating_add(step_cost);
                    let prev_g = if self.seen_gen[nidx] == epoch {
                        self.g_score[nidx]
                    } else {
                        u32::MAX
                    };

                    if ng < prev_g {
                        debug_assert!(self.seen_gen[nidx] != epoch || ng < self.g_score[nidx]);
                        self.seen_gen[nidx] = epoch;
                        self.g_score[nidx] = ng;
                        self.parent[nidx] = item.idx;
                        let nc = Cell {
                            x: nx,
                            y: ny,
                            l: c.l,
                        };
                        let h =
                            octile_dist_to_tree(nc, tree_bboxes, ortho_cost, diag_cost, via_cost);
                        self.heap.push(HeapItem {
                            f: ng.saturating_add(h),
                            g: ng,
                            idx: nidx as u32,
                            dir: dir_i as u8,
                        });
                        self.pushes += 1;
                    }
                }
            }

            // 2. Layer transitions (vias) from `(c.x, c.y, c.l)` to another layer `next_l`.
            // Via legality (board edges, keepouts, THT drill barrels, `!allow_via_in_pad` SMD
            // zones, foreign pad/fixed-copper clearances, and same-net `temp_via_stamps` drill
            // halos) is enforced uniformly by `evaluate_via_span`.
            if self.geom.nl >= 2 {
                enum ViaMode {
                    Through(u32),
                    BlindBuried,
                }
                let via_mode = if self.board.rules.allow_blind_buried_vias {
                    Some(ViaMode::BlindBuried)
                } else {
                    self.evaluate_via_span(c.x, c.y, 0, self.geom.nl - 1, ctx)
                        .map(ViaMode::Through)
                };

                if let Some(via_mode) = via_mode {
                    for next_l in 0..self.geom.nl {
                        if next_l == c.l {
                            continue;
                        }
                        let nidx = self.idx(c.x, c.y, next_l);
                        // A non-target via landing on `next_l` must also be track-legal at
                        // `active_w` because A* will emit a planar track starting at `nidx`.
                        // Via legality alone is insufficient when `active_w > via_diameter`
                        // (wider track endcap than via barrel) or inside a tracks-only keepout.
                        if self.tree_gen[nidx] != tree_epoch
                            && (self
                                .is_track_cell_statically_blocked(c.x, c.y, next_l, nidx, active_w)
                                || self.pad_obstacles.is_track_blocked(
                                    self.geom,
                                    self.board,
                                    &self.pad_trees,
                                    self.max_clr,
                                    nidx,
                                    active_net,
                                    active_w,
                                    active_clr,
                                )
                                || self.fixed_copper.is_track_blocked(
                                    self.geom, self.board, nidx, active_net, active_w, active_clr,
                                ))
                        {
                            continue;
                        }
                        let via_congestion = match via_mode {
                            ViaMode::Through(cong) => cong,
                            ViaMode::BlindBuried => {
                                let lo = c.l.min(next_l);
                                let hi = c.l.max(next_l);
                                let Some(cong) = self.evaluate_via_span(c.x, c.y, lo, hi, ctx)
                                else {
                                    continue;
                                };
                                cong
                            }
                        };

                        let ng = item
                            .g
                            .saturating_add(via_cost)
                            .saturating_add(via_congestion);
                        let prev_g = if self.seen_gen[nidx] == epoch {
                            self.g_score[nidx]
                        } else {
                            u32::MAX
                        };

                        if ng < prev_g {
                            self.seen_gen[nidx] = epoch;
                            self.g_score[nidx] = ng;
                            self.parent[nidx] = item.idx;
                            let nc = Cell {
                                x: c.x,
                                y: c.y,
                                l: next_l,
                            };
                            let h = octile_dist_to_tree(
                                nc,
                                tree_bboxes,
                                ortho_cost,
                                diag_cost,
                                via_cost,
                            );
                            self.heap.push(HeapItem {
                                f: ng.saturating_add(h),
                                g: ng,
                                idx: nidx as u32,
                                dir: 8,
                            });
                            self.pushes += 1;
                        }
                    }
                }
            }
        }

        Err(RouteError::RoutingFailed(format!(
            "A* found no path from {} source(s) to target tree",
            sources.len(),
        )))
    }

    /// Evaluate via legality (`static_flags` / `pad_occ_via` / `fixed_copper`), PathFinder
    /// congestion, and inner-plane **Anti-Pad** web proximity penalty across layers `lo..=hi`
    /// at grid column `(x, y)`.
    /// Returns `None` if any spanned layer is blocked for vias.
    #[inline]
    fn evaluate_via_span(
        &self,
        x: u32,
        y: u32,
        lo: u8,
        hi: u8,
        ctx: NetSearchContext<'_>,
    ) -> Option<u32> {
        let active_net = ctx.net_id;
        let active_clr = ctx.active_clr;
        let active_via_d = ctx.active_via_d;
        let active_via_drill = ctx.active_via_drill;
        let present_penalty = ctx.present_penalty;
        let mut via_congestion = 0u32;
        for sl in lo..=hi {
            let sidx = self.idx(x, y, sl);
            if self.is_via_cell_blocked(
                x,
                y,
                sl,
                sidx,
                active_net,
                active_via_d,
                active_via_drill,
                active_clr,
            ) {
                return None;
            }
            let occ = self.occ_via[sidx] as u32;
            if occ > 0 {
                via_congestion = via_congestion
                    .saturating_add(occ.saturating_mul(present_penalty))
                    .saturating_add(self.history[sidx]);
            }
        }
        let antipad_pen = self
            .antipad_grid
            .via_penalty(self.geom, x, y, lo, hi, active_net, self.board);
        Some(via_congestion.saturating_add(antipad_pen))
    }
}
