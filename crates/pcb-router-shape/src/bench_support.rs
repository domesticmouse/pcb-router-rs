//! Hidden microbenchmark support facade for `pcb-microbench` (ADR-0015 / #179).
//!
//! Exposes narrow, deterministic hot-path kernel entry points without expanding
//! `pcb-router-shape`'s public API surface beyond `ShapeConfig` and `ShapeRouter`.

use pcb_core::{
    Board, LayerRole, NetId, Nm, Point, Rect, RouteError, RouteSeed, RoutingSolution, Segment,
    resolve_layer_index, resolve_via_span_indices,
};
use rustc_hash::FxHashSet;

use crate::astar::{
    AstarCounters, AstarEndpoint, AstarParams, AstarQuery, AstarScratch, DynamicCostHook,
    DynamicEval, run_hybrid_c2_astar,
};
use crate::congestion::{PathFinderDynamicEvaluator, SparseHistoryMap};
use crate::engine::ShapeConfig;
use crate::escape::compute_pad_escapes;
use crate::narrowphase::{NarrowphaseCounters, check_segment_static_counted};
use crate::rails::EscapeRails;
use crate::spatial::{CoarseBinGrid, DEFAULT_BIN_SIZE_NM, DynamicSpatialIndex, StaticIndex};

/// Maximum number of reference tracks sampled for dynamic-index churn benchmarks.
const MAX_CHURN_TRACKS: usize = 128;
/// Maximum number of reference vias sampled for dynamic-index churn benchmarks.
const MAX_CHURN_VIAS: usize = 32;
/// Maximum number of query windows sampled for spatial query benchmarks.
const MAX_QUERY_RECTS: usize = 128;
/// Maximum number of candidate segments evaluated in `narrowphase_segment_eval`.
const MAX_PROBE_SEGMENTS: usize = 128;
/// Preferred minimum pad-to-pad separation (`5 mm`) for the single-connection A\* kernel.
const ASTAR_MIN_DIST_NM: f64 = 5_000_000.0;
/// Preferred maximum pad-to-pad separation (`45 mm`) for the single-connection A\* kernel.
const ASTAR_MAX_DIST_NM: f64 = 45_000_000.0;

struct SingleConnectionCase {
    net: NetId,
    active_w: Nm,
    sources: Vec<AstarEndpoint>,
    targets: Vec<AstarEndpoint>,
    params: AstarParams,
}

/// Setup timing and heap-footprint breakdown for profiling harnesses (`shape_profile`).
#[derive(Copy, Clone, Debug)]
pub struct ShapeSetupProbe {
    /// Wall-clock milliseconds to build `StaticIndex`.
    pub static_ms: f64,
    /// Estimated heap bytes of `StaticIndex`.
    pub static_bytes: usize,
    /// Wall-clock milliseconds to build `EscapeRails`.
    pub rails_ms: f64,
    /// Estimated heap bytes of `EscapeRails`.
    pub rails_bytes: usize,
}

/// Build `StaticIndex` and `EscapeRails` independently and report their timings and heap footprints.
pub fn probe_setup(board: &Board) -> Result<ShapeSetupProbe, RouteError> {
    let t_static = pcb_core::time::ElapsedTimer::start();
    let static_idx = StaticIndex::build(board, &RouteSeed::default())?;
    let static_ms = t_static.elapsed_ms();
    let static_bytes = static_idx.heap_bytes();

    let t_rails = pcb_core::time::ElapsedTimer::start();
    let rails = EscapeRails::build(board);
    let rails_ms = t_rails.elapsed_ms();
    let rails_bytes = rails.heap_bytes();

    Ok(ShapeSetupProbe {
        static_ms,
        static_bytes,
        rails_ms,
        rails_bytes,
    })
}

/// Pre-built hot-path kernel benchmark harness for a [`Board`] and reference [`RoutingSolution`].
///
/// Populates [`StaticIndex`], [`EscapeRails`], [`CoarseBinGrid`], and [`SparseHistoryMap`] once
/// during setup so Criterion iterations measure only the target hot-path kernel.
pub struct ShapeKernelBench<'a> {
    static_idx: StaticIndex<'a>,
    rails: EscapeRails,
    dyn_idx: CoarseBinGrid,
    history: SparseHistoryMap,
    scratch: AstarScratch,
    routable_layers: Vec<u8>,
    power_layer_mask: Vec<bool>,
    churn_tracks: Vec<(Segment, Nm, u8, NetId)>,
    churn_vias: Vec<(Point, Nm, Nm, u8, u8, NetId)>,
    query_rects: Vec<(u8, Rect)>,
    probe_segments: Vec<(Segment, Nm, u8, NetId)>,
    astar_case: SingleConnectionCase,
}

impl<'a> ShapeKernelBench<'a> {
    /// Build a deterministic hot-path kernel harness from `board` and its `reference` copper.
    pub fn new(board: &'a Board, reference: &RoutingSolution) -> Result<Self, RouteError> {
        board.validate()?;
        let seed = RouteSeed::default();
        let static_idx = StaticIndex::build(board, &seed)?;
        let rails = EscapeRails::build(board);
        let mut dyn_idx =
            CoarseBinGrid::new(board.outline, board.layers.len(), DEFAULT_BIN_SIZE_NM);
        let mut history = SparseHistoryMap::new();

        let mut routable_layers = Vec::with_capacity(board.layers.len());
        let mut power_layer_mask = vec![false; board.layers.len()];
        for (li, layer) in board.layers.iter().enumerate() {
            match layer.role {
                LayerRole::Signal | LayerRole::Mixed => routable_layers.push(li as u8),
                LayerRole::Power => power_layer_mask[li] = true,
                LayerRole::Jumper => {}
            }
        }
        if routable_layers.is_empty() && !board.layers.is_empty() {
            routable_layers.push(0);
        }

        // Populate CoarseBinGrid with reference tracks and vias, and collect deterministic
        // subsets for churn, query, and narrowphase probes.
        let mut all_tracks: Vec<(Segment, Nm, u8, NetId)> =
            Vec::with_capacity(reference.tracks.len());
        for track in &reference.tracks {
            if let Ok(li) = resolve_layer_index(board, track.layer) {
                let seg = Segment::new(track.start, track.end);
                dyn_idx.insert_track(seg, track.width, li, track.net);
                all_tracks.push((seg, track.width, li, track.net));
            }
        }

        let mut all_vias: Vec<(Point, Nm, Nm, u8, u8, NetId)> =
            Vec::with_capacity(reference.vias.len());
        for via in &reference.vias {
            if let Ok((lo, hi)) = resolve_via_span_indices(board, via) {
                dyn_idx.insert_via(via.position, via.diameter, via.drill, lo, hi, via.net);
                all_vias.push((via.position, via.diameter, via.drill, lo, hi, via.net));
            }
        }

        // Stamp sparse history on every 16th track so ~6% of bins carry history and both the
        // `has_history` fast-skip path and the Amanatides-Woo DDA lookup path are exercised.
        let mut stamped = FxHashSet::default();
        for (idx, &(seg, _, li, _)) in all_tracks.iter().enumerate() {
            if idx % 16 == 0 {
                history.stamp_conflict_bbox(&mut dyn_idx, li, seg.bbox(), 750_000, &mut stamped);
            }
        }

        let churn_tracks = sample_evenly(&all_tracks, MAX_CHURN_TRACKS);
        let churn_vias = sample_evenly(&all_vias, MAX_CHURN_VIAS);
        let probe_segments = sample_evenly(&all_tracks, MAX_PROBE_SEGMENTS);

        let expand = board
            .rules
            .clearance
            .0
            .saturating_add(board.rules.trace_width.0);
        let query_rects: Vec<(u8, Rect)> = sample_evenly(&all_tracks, MAX_QUERY_RECTS)
            .into_iter()
            .map(|(seg, _, li, _)| {
                let bb = seg.bbox();
                let expanded = Rect {
                    min: Point::nm(
                        bb.min.x.0.saturating_sub(expand),
                        bb.min.y.0.saturating_sub(expand),
                    ),
                    max: Point::nm(
                        bb.max.x.0.saturating_add(expand),
                        bb.max.y.0.saturating_add(expand),
                    ),
                };
                (li, expanded)
            })
            .collect();

        let astar_case = select_representative_connection(board, &static_idx, &routable_layers);

        Ok(Self {
            static_idx,
            rails,
            dyn_idx,
            history,
            scratch: AstarScratch::new(),
            routable_layers,
            power_layer_mask,
            churn_tracks,
            churn_vias,
            query_rects,
            probe_segments,
            astar_case,
        })
    }

    /// Exercise `CoarseBinGrid` insert, broadphase query (`query_tracks` + `query_vias`), and
    /// rip-up removal with LIFO slot recycling.
    pub fn run_coarse_bin_grid_churn_and_query(&mut self) -> usize {
        let mut inserted_tracks = Vec::with_capacity(self.churn_tracks.len());
        for &(seg, width, li, net) in &self.churn_tracks {
            inserted_tracks.push(self.dyn_idx.insert_track(seg, width, li, net));
        }

        let mut inserted_vias = Vec::with_capacity(self.churn_vias.len());
        for &(pos, diam, drill, lo, hi, net) in &self.churn_vias {
            inserted_vias.push(self.dyn_idx.insert_via(pos, diam, drill, lo, hi, net));
        }

        let mut hits = 0usize;
        for &(li, rect) in &self.query_rects {
            self.dyn_idx.query_tracks(li, rect, |_, _| {
                hits += 1;
            });
            self.dyn_idx.query_vias(rect, |_, _| {
                hits += 1;
            });
        }

        for id in inserted_tracks.into_iter().rev() {
            let _ = self.dyn_idx.remove_track(id);
        }
        for id in inserted_vias.into_iter().rev() {
            let _ = self.dyn_idx.remove_via(id);
        }

        hits
    }

    /// Exercise full segment evaluation: static narrowphase (`StaticIndex` + `pcb_core::distance`)
    /// plus PathFinder dynamic evaluation (`CoarseBinGrid` + `SparseHistoryMap` + `has_history`).
    pub fn run_narrowphase_segment_eval(&mut self) -> u64 {
        let mut static_counters = NarrowphaseCounters::default();
        let mut evaluator =
            PathFinderDynamicEvaluator::new(&self.static_idx, &mut self.dyn_idx, &self.history, 2);

        let mut acc = 0u64;
        for &(seg, width, li, net) in &self.probe_segments {
            if check_segment_static_counted(
                &self.static_idx,
                seg,
                width,
                li,
                net,
                &mut static_counters,
            )
            .is_ok()
            {
                acc = acc.wrapping_add(1);
            }
            if let DynamicEval::Allow { extra_cost_nm } =
                evaluator.eval_segment(seg, width, li, net)
            {
                acc = acc.wrapping_add(extra_cost_nm);
            }
        }

        acc.wrapping_add(static_counters.dist_calls)
            .wrapping_add(evaluator.dist_calls)
    }

    /// Exercise a single Hybrid C2 continuous octilinear A\* search (Steiner lattice + escape
    /// rails + obstacle walkaround + PathFinder dynamic evaluation) with reusable `AstarScratch`.
    pub fn run_astar_single_connection(&mut self) -> u64 {
        let mut evaluator =
            PathFinderDynamicEvaluator::new(&self.static_idx, &mut self.dyn_idx, &self.history, 2);
        let mut counters = AstarCounters::default();

        let query = AstarQuery {
            static_idx: &self.static_idx,
            rails: &self.rails,
            net: self.astar_case.net,
            active_w: self.astar_case.active_w,
            routable_layers: &self.routable_layers,
            power_layer_mask: &self.power_layer_mask,
            sources: &self.astar_case.sources,
            targets: &self.astar_case.targets,
            params: &self.astar_case.params,
        };
        let result = run_hybrid_c2_astar(&query, &mut self.scratch, &mut evaluator, &mut counters);

        let seg_count = result.map_or(0, |p| p.chain.len() as u64);
        counters.pops.wrapping_add(seg_count)
    }

    /// Total allocated heap bytes across the pre-built kernel structures.
    pub fn heap_bytes(&self) -> usize {
        self.static_idx.heap_bytes()
            + self.rails.heap_bytes()
            + self.dyn_idx.heap_bytes()
            + self.history.heap_bytes()
            + self.scratch.heap_bytes()
    }
}

fn sample_evenly<T: Copy>(items: &[T], max_count: usize) -> Vec<T> {
    if items.len() <= max_count {
        return items.to_vec();
    }
    let step = items.len() / max_count;
    items
        .iter()
        .step_by(step.max(1))
        .take(max_count)
        .copied()
        .collect()
}

fn select_representative_connection(
    board: &Board,
    static_idx: &StaticIndex<'_>,
    routable_layers: &[u8],
) -> SingleConnectionCase {
    let cfg = ShapeConfig::default();
    let params = AstarParams {
        steiner_pitch_nm: cfg.steiner_pitch.0,
        local_steiner_pitch_nm: cfg.local_steiner_pitch.0,
        via_cost_nm: cfg.via_cost.0.max(0) as u64,
        bend_cost_nm: cfg.bend_cost.0.max(0) as u64,
        layer_bias_factor: cfg.layer_bias_factor,
        power_layer_surcharge_factor: cfg.power_layer_track_surcharge,
        heuristic_weight: cfg.heuristic_weight,
        max_pops: 25_000,
    };

    let mut counters = NarrowphaseCounters::default();
    let mut fallback: Option<SingleConnectionCase> = None;

    for net in &board.nets {
        let pads: Vec<_> = board.pads_on_net(net.id).collect();
        if pads.len() < 2 || pads.len() > 8 {
            continue;
        }
        let p0 = pads[0];
        let p1 = pads[1];
        let dist = p0.position.distance_nm(p1.position);

        let esc0 = compute_pad_escapes(
            static_idx,
            p0,
            net.id,
            routable_layers,
            cfg.max_neckdown_length,
            &mut counters,
        );
        let esc1 = compute_pad_escapes(
            static_idx,
            p1,
            net.id,
            routable_layers,
            cfg.max_neckdown_length,
            &mut counters,
        );

        let sources: Vec<AstarEndpoint> = esc0
            .full_width
            .iter()
            .chain(esc0.necked.iter())
            .enumerate()
            .map(|(tag, e)| AstarEndpoint {
                pos: e.handoff,
                layer_idx: e.layer_idx,
                tag,
            })
            .collect();
        let targets: Vec<AstarEndpoint> = esc1
            .full_width
            .iter()
            .chain(esc1.necked.iter())
            .enumerate()
            .map(|(tag, e)| AstarEndpoint {
                pos: e.handoff,
                layer_idx: e.layer_idx,
                tag,
            })
            .collect();

        if sources.is_empty() || targets.is_empty() {
            continue;
        }

        let case = SingleConnectionCase {
            net: net.id,
            active_w: board.effective_trace_width(net.id),
            sources,
            targets,
            params,
        };

        if (ASTAR_MIN_DIST_NM..=ASTAR_MAX_DIST_NM).contains(&dist) {
            return case;
        }
        if fallback.is_none() {
            fallback = Some(case);
        }
    }

    fallback.unwrap_or_else(|| {
        let layer = routable_layers.first().copied().unwrap_or(0);
        let center = Point::nm(
            (board.outline.min.x.0 + board.outline.max.x.0) / 2,
            (board.outline.min.y.0 + board.outline.max.y.0) / 2,
        );
        SingleConnectionCase {
            net: NetId(1),
            active_w: board.rules.trace_width,
            sources: vec![AstarEndpoint {
                pos: center,
                layer_idx: layer,
                tag: 0,
            }],
            targets: vec![AstarEndpoint {
                pos: Point::nm(center.x.0 + 2_000_000, center.y.0),
                layer_idx: layer,
                tag: 0,
            }],
            params,
        }
    })
}
