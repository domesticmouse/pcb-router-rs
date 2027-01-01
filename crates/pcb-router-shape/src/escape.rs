//! Static-triggered, cross-layer width-first stub-only **Neckdown** escape solver
//! (ADR-0014, ADR-0015 / #170).
//!
//! For any pad on `net`:
//! 1. First tries full **Routing Target** width (`board.effective_trace_width(net)`) across
//!    every eligible routable layer touched by the pad.
//! 2. If full-width entry is statically blocked on a layer (or as a lazy fallback when
//!    full-width handoffs cannot be reached), steps widest-first down
//!    [`Board::neckdown_width_ladder`] to synthesize 1- or 2-segment strictly octilinear
//!    escape stubs up to `max_neckdown_length` out to a handoff point where full target width
//!    is statically legal.
//! 3. Never emits a static-DRC-illegal stub; pads with no legal escape return empty sets.

use std::f64::consts::SQRT_2;

use pcb_core::{NetId, Nm, Pad, Point, Segment};

use crate::inflation::DIRS8;
use crate::narrowphase::{NarrowphaseCounters, check_segment_static_counted};
use crate::spatial::StaticIndex;

/// A statically legal pad escape handoff point on `layer_idx`, optionally preceded by 1 or 2
/// strictly octilinear **Neckdown** stubs connecting `pad.position` to `handoff`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PadEscape {
    /// Stackup layer index of this escape.
    pub layer_idx: u8,
    /// Point where full **Routing Target** width (`active_w`) is statically legal.
    pub handoff: Point,
    /// Ordered escape stubs from `pad.position` to `handoff` (`empty` for full-width entry).
    pub stubs: Vec<(Segment, Nm)>,
}

/// Cross-layer width-first escape candidates for a single pad.
///
/// Callers try `full_width` first; if empty or unreachable, they lazily fall back to `necked`.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PadEscapeSet {
    /// Zero-stub escapes where full **Routing Target** width is statically legal at `pad.position`.
    pub full_width: Vec<PadEscape>,
    /// Widest-first statically legal **Neckdown** stub escapes out to a full-width handoff.
    pub necked: Vec<PadEscape>,
}

impl PadEscapeSet {
    /// Returns `true` if neither full-width nor necked escapes exist for this pad.
    #[cfg(test)]
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.full_width.is_empty() && self.necked.is_empty()
    }
}

/// Compute statically legal full-width and **Neckdown** escape candidates for `pad` on `net`.
///
/// Only considers stackup layer indices in `routable_layers` that are present in `pad.layers`.
/// Triggered strictly by static hard-blocks (ADR-0015 / #170).
pub fn compute_pad_escapes(
    static_idx: &StaticIndex<'_>,
    pad: &Pad,
    net: NetId,
    routable_layers: &[u8],
    max_neckdown_length: Nm,
    counters: &mut NarrowphaseCounters,
) -> PadEscapeSet {
    let board = static_idx.board();
    let active_w = board.effective_trace_width(net);
    let ladder = board.neckdown_width_ladder(net, pad);
    let max_len = max_neckdown_length.0.max(0);

    let mut set = PadEscapeSet::default();

    let pad_center = pad.copper_center();
    // 1. Check full Routing Target width across all eligible layers first.
    let mut blocked_layers: Vec<u8> = Vec::new();
    for &li in routable_layers {
        let layer_id = board.layers[li as usize].id;
        if !pad.layers.contains(layer_id) {
            continue;
        }
        let zero_seg = Segment::new(pad_center, pad_center);
        if check_segment_static_counted(static_idx, zero_seg, active_w, li, net, counters).is_ok() {
            set.full_width.push(PadEscape {
                layer_idx: li,
                handoff: pad_center,
                stubs: Vec::new(),
            });
        } else {
            blocked_layers.push(li);
        }
    }

    // 2. For layers where full-width entry is statically blocked, synthesize widest-first
    //    1- or 2-segment octilinear neckdown stubs out to a full-width handoff.
    let narrow_widths: Vec<Nm> = ladder.into_iter().filter(|&w| w < active_w).collect();
    if narrow_widths.is_empty() || max_len == 0 {
        return set;
    }

    for &li in &blocked_layers {
        if let Some(escapes) = find_necked_escapes_on_layer(
            static_idx,
            pad_center,
            active_w,
            &narrow_widths,
            li,
            net,
            max_len,
            counters,
        ) {
            set.necked.extend(escapes);
        }
    }

    // Also compute lazy fallback necked escapes for full-width layers ONLY if no full-width
    // escape exists at all (already handled above) — or callers can invoke
    // `compute_necked_fallback` if full-width routing fails in a tight pocket.
    set
}

/// Compute necked escapes on all eligible layers of `pad` (used as a lazy fallback when
/// `pad.position` itself is statically legal at `active_w` but surrounded by tight obstacles
/// preventing a full-width ray from escaping).
pub fn compute_necked_fallback(
    static_idx: &StaticIndex<'_>,
    pad: &Pad,
    net: NetId,
    routable_layers: &[u8],
    max_neckdown_length: Nm,
    counters: &mut NarrowphaseCounters,
) -> Vec<PadEscape> {
    let board = static_idx.board();
    let active_w = board.effective_trace_width(net);
    let narrow_widths: Vec<Nm> = board
        .neckdown_width_ladder(net, pad)
        .into_iter()
        .filter(|&w| w < active_w)
        .collect();
    let max_len = max_neckdown_length.0.max(0);
    if narrow_widths.is_empty() || max_len == 0 {
        return Vec::new();
    }

    let pad_center = pad.copper_center();
    let mut out = Vec::new();
    for &li in routable_layers {
        let layer_id = board.layers[li as usize].id;
        if !pad.layers.contains(layer_id) {
            continue;
        }
        if let Some(escapes) = find_necked_escapes_on_layer(
            static_idx,
            pad_center,
            active_w,
            &narrow_widths,
            li,
            net,
            max_len,
            counters,
        ) {
            out.extend(escapes);
        }
    }
    out
}

#[inline]
fn octilinear_step(origin: Point, dx: i64, dy: i64, len_nm: i64) -> Point {
    let step = if dx != 0 && dy != 0 {
        ((len_nm as f64) / SQRT_2).floor() as i64
    } else {
        len_nm
    };
    Point::nm(origin.x.0 + dx * step, origin.y.0 + dy * step)
}

#[inline]
fn is_collinear_dir(dx1: i64, dy1: i64, dx2: i64, dy2: i64) -> bool {
    dx1 * dy2 == dy1 * dx2
}

#[expect(clippy::too_many_arguments)]
fn find_necked_escapes_on_layer(
    static_idx: &StaticIndex<'_>,
    origin: Point,
    active_w: Nm,
    narrow_widths: &[Nm],
    layer_idx: u8,
    net: NetId,
    max_len_nm: i64,
    counters: &mut NarrowphaseCounters,
) -> Option<Vec<PadEscape>> {
    const ONE_SEG_LENS_NM: [i64; 9] = [
        150_000, 250_000, 400_000, 600_000, 850_000, 1_100_000, 1_400_000, 1_700_000, 2_000_000,
    ];
    const LEG1_NM: [i64; 4] = [200_000, 350_000, 550_000, 800_000];
    const LEG2_NM: [i64; 4] = [250_000, 500_000, 800_000, 1_100_000];

    // Step widest-first down the neckdown ladder.
    for &stub_w in narrow_widths {
        // Fast reject: if even the pad center is statically illegal at stub_w, skip it.
        if check_segment_static_counted(
            static_idx,
            Segment::new(origin, origin),
            stub_w,
            layer_idx,
            net,
            counters,
        )
        .is_err()
        {
            continue;
        }

        // 1. Try 1-segment octilinear stubs in all 8 directions, collecting the shortest
        //    legal handoff per direction at this widest legal width. When `max_len_nm < 150 µm`,
        //    fall back to probing `max_len_nm` directly so fine-pitch boards are not starved.
        let mut found_one_seg: Vec<PadEscape> = Vec::new();
        for &(dx, dy) in &DIRS8 {
            let mut try_len = |len_nm: i64| -> Option<PadEscape> {
                let p1 = octilinear_step(origin, dx, dy, len_nm);
                let seg1 = Segment::new(origin, p1);
                if check_segment_static_counted(static_idx, seg1, stub_w, layer_idx, net, counters)
                    .is_ok()
                    && check_segment_static_counted(
                        static_idx,
                        Segment::new(p1, p1),
                        active_w,
                        layer_idx,
                        net,
                        counters,
                    )
                    .is_ok()
                {
                    Some(PadEscape {
                        layer_idx,
                        handoff: p1,
                        stubs: vec![(seg1, stub_w)],
                    })
                } else {
                    None
                }
            };
            let mut tried_any = false;
            for &len_nm in &ONE_SEG_LENS_NM {
                if len_nm > max_len_nm {
                    break;
                }
                tried_any = true;
                if let Some(esc) = try_len(len_nm) {
                    found_one_seg.push(esc);
                    break;
                }
            }
            if !tried_any && let Some(esc) = try_len(max_len_nm) {
                found_one_seg.push(esc);
            }
        }
        if !found_one_seg.is_empty() {
            return Some(found_one_seg);
        }

        // 2. Fallback to 2-segment octilinear L-stubs (out of a tight pad row, then turn).
        let mut found_two_seg: Vec<PadEscape> = Vec::new();
        for &l1_nm in &LEG1_NM {
            if l1_nm >= max_len_nm {
                continue;
            }
            for &(dx1, dy1) in &DIRS8 {
                let p1 = octilinear_step(origin, dx1, dy1, l1_nm);
                let seg1 = Segment::new(origin, p1);
                if check_segment_static_counted(static_idx, seg1, stub_w, layer_idx, net, counters)
                    .is_err()
                {
                    continue;
                }
                for &l2_nm in &LEG2_NM {
                    if l1_nm + l2_nm > max_len_nm {
                        continue;
                    }
                    for &(dx2, dy2) in &DIRS8 {
                        if is_collinear_dir(dx1, dy1, dx2, dy2) {
                            continue;
                        }
                        let p2 = octilinear_step(p1, dx2, dy2, l2_nm);
                        let seg2 = Segment::new(p1, p2);
                        if check_segment_static_counted(
                            static_idx, seg2, stub_w, layer_idx, net, counters,
                        )
                        .is_ok()
                            && check_segment_static_counted(
                                static_idx,
                                Segment::new(p2, p2),
                                active_w,
                                layer_idx,
                                net,
                                counters,
                            )
                            .is_ok()
                        {
                            found_two_seg.push(PadEscape {
                                layer_idx,
                                handoff: p2,
                                stubs: vec![(seg1, stub_w), (seg2, stub_w)],
                            });
                            if found_two_seg.len() >= 4 {
                                return Some(found_two_seg);
                            }
                        }
                    }
                }
            }
        }
        if !found_two_seg.is_empty() {
            return Some(found_two_seg);
        }
    }

    None
}

#[cfg(test)]
mod tests {
    use pcb_core::{Board, DesignRules, LayerId, LayerSet, Nm, Point, Rect, RouteSeed};

    use super::*;
    use crate::narrowphase::is_segment_statically_legal;
    use pcb_core::is_octilinear;

    fn fine_pitch_board(min_trace_width: Option<Nm>, trace_width: Nm) -> (Board, NetId) {
        let mut b =
            Board::builder("neck_unit", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).rules(DesignRules {
                trace_width,
                min_trace_width,
                clearance: Nm::from_um(150),
                min_clearance: Some(Nm::from_um(150)),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n_pwr = b.add_net_with_rules("PWR", Some(Nm::from_um(600)), None);
        let n_other = b.add_net("OTHER");

        // Tight 0.55 mm pitch SMD row: 0.30 mm wide pads -> edge dist 0.40 mm.
        // At 0.60 mm active_w (half_w = 0.30 mm), clearance is 0.10 mm < 0.15 mm (blocked!).
        b.add_smd_rect_pad(
            "U1.1",
            Point::mm(5.0, 5.0),
            Nm::from_um(300),
            Nm::from_um(600),
            LayerId::TOP,
            Some(n_pwr),
        );
        b.add_smd_rect_pad(
            "U1.2",
            Point::mm(5.55, 5.0),
            Nm::from_um(300),
            Nm::from_um(600),
            LayerId::TOP,
            Some(n_other),
        );
        b.add_smd_rect_pad(
            "U1.0",
            Point::mm(4.45, 5.0),
            Nm::from_um(300),
            Nm::from_um(600),
            LayerId::TOP,
            Some(n_other),
        );
        (b.build(), n_pwr)
    }

    #[test]
    fn pad_escape_set_is_empty_checks_both_lists() {
        let dummy = PadEscape {
            layer_idx: 0,
            handoff: Point::mm(1.0, 1.0),
            stubs: Vec::new(),
        };
        assert!(PadEscapeSet::default().is_empty());
        assert!(
            !(PadEscapeSet {
                full_width: vec![dummy.clone()],
                necked: Vec::new(),
            })
            .is_empty()
        );
        assert!(
            !(PadEscapeSet {
                full_width: Vec::new(),
                necked: vec![dummy.clone()],
            })
            .is_empty()
        );
        assert!(
            !(PadEscapeSet {
                full_width: vec![dummy.clone()],
                necked: vec![dummy],
            })
            .is_empty()
        );
    }

    #[test]
    fn octilinear_step_and_collinear_dir_helpers() {
        let origin = Point::nm(10_000, 20_000);
        let len = 1_000_000;
        let diag = ((len as f64) / SQRT_2).floor() as i64;
        assert_eq!(
            octilinear_step(origin, 1, 0, len),
            Point::nm(1_010_000, 20_000)
        );
        assert_eq!(
            octilinear_step(origin, -1, 0, len),
            Point::nm(-990_000, 20_000)
        );
        assert_eq!(
            octilinear_step(origin, 0, 1, len),
            Point::nm(10_000, 1_020_000)
        );
        assert_eq!(
            octilinear_step(origin, 0, -1, len),
            Point::nm(10_000, -980_000)
        );
        assert_eq!(
            octilinear_step(origin, 1, 1, len),
            Point::nm(10_000 + diag, 20_000 + diag)
        );
        assert_eq!(
            octilinear_step(origin, -1, 1, len),
            Point::nm(10_000 - diag, 20_000 + diag)
        );
        assert_eq!(
            octilinear_step(origin, -1, -1, len),
            Point::nm(10_000 - diag, 20_000 - diag)
        );
        assert_eq!(
            octilinear_step(origin, 1, -1, len),
            Point::nm(10_000 + diag, 20_000 - diag)
        );

        for &(dx1, dy1) in &DIRS8 {
            for &(dx2, dy2) in &DIRS8 {
                let expected = (dx1 == dx2 && dy1 == dy2) || (dx1 == -dx2 && dy1 == -dy2);
                assert_eq!(is_collinear_dir(dx1, dy1, dx2, dy2), expected);
            }
        }
    }

    #[test]
    fn neckdown_synthesizes_legal_stub_when_wide_trace_is_blocked_at_fine_pitch_pad() {
        let (board, n_pwr) = fine_pitch_board(Some(Nm::from_um(150)), Nm::from_um(200));
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let mut counters = NarrowphaseCounters::default();

        let escapes = compute_pad_escapes(
            &static_idx,
            &board.pads[0],
            n_pwr,
            &[0, 1],
            Nm::from_mm(2.0),
            &mut counters,
        );
        assert!(
            escapes.full_width.is_empty(),
            "full 0.60 mm width should be statically blocked at pad center"
        );
        assert!(
            !escapes.necked.is_empty(),
            "should synthesize at least one legal neckdown escape"
        );
        for esc in &escapes.necked {
            assert_eq!(esc.layer_idx, 0);
            assert_eq!(esc.stubs.len(), 1);
            for &(seg, w) in &esc.stubs {
                assert!(is_octilinear(seg.start, seg.end));
                assert!(w < Nm::from_um(600));
                assert!(is_segment_statically_legal(&static_idx, seg, w, 0, n_pwr));
            }
            assert!(is_segment_statically_legal(
                &static_idx,
                Segment::new(esc.handoff, esc.handoff),
                Nm::from_um(600),
                0,
                n_pwr,
            ));
        }
    }

    #[test]
    fn compute_pad_escapes_early_returns_when_no_narrow_widths_or_zero_max_len() {
        let (board, n_pwr) = fine_pitch_board(Some(Nm::from_um(150)), Nm::from_um(200));
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let mut baseline = NarrowphaseCounters::default();
        let _ = check_segment_static_counted(
            &static_idx,
            Segment::new(board.pads[0].position, board.pads[0].position),
            Nm::from_um(600),
            0,
            n_pwr,
            &mut baseline,
        );

        // Zero max_neckdown_length must return before probing neckdown widths.
        let mut zero_len_counters = NarrowphaseCounters::default();
        let zero_len = compute_pad_escapes(
            &static_idx,
            &board.pads[0],
            n_pwr,
            &[0, 1],
            Nm(0),
            &mut zero_len_counters,
        );
        assert!(zero_len.is_empty());
        assert_eq!(zero_len_counters, baseline);

        // No widths strictly narrower than active_w must also return early.
        let (no_narrow_board, no_narrow_net) = fine_pitch_board(None, Nm::from_um(600));
        let no_narrow_idx = StaticIndex::build(&no_narrow_board, &RouteSeed::default()).unwrap();
        let mut no_narrow_counters = NarrowphaseCounters::default();
        let no_narrow = compute_pad_escapes(
            &no_narrow_idx,
            &no_narrow_board.pads[0],
            no_narrow_net,
            &[0, 1],
            Nm::from_mm(2.0),
            &mut no_narrow_counters,
        );
        assert!(no_narrow.is_empty());
        assert_eq!(no_narrow_counters, baseline);
    }

    #[test]
    fn compute_necked_fallback_and_one_seg_max_len_boundaries() {
        let mut b = Board::builder("fallback_unit", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).rules(
            DesignRules {
                trace_width: Nm::from_um(200),
                min_trace_width: Some(Nm::from_um(150)),
                clearance: Nm::from_um(150),
                min_clearance: Some(Nm::from_um(150)),
                edge_clearance: Nm::from_um(500),
                ..Default::default()
            },
        );
        let n_pwr = b.add_net_with_rules("PWR", Some(Nm::from_um(600)), None);
        b.add_smd_circle_pad(
            "P1",
            Point::mm(5.0, 5.0),
            Nm::from_um(400),
            LayerId::TOP,
            Some(n_pwr),
        );
        let board = b.build();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();

        // Exact minimum 1-seg length (150 um) succeeds and only uses pad's layer (0) and narrow widths.
        let mut counters = NarrowphaseCounters::default();
        let exact_150 = compute_necked_fallback(
            &static_idx,
            &board.pads[0],
            n_pwr,
            &[0, 1],
            Nm::from_um(150),
            &mut counters,
        );
        assert_eq!(exact_150.len(), 8);
        for esc in &exact_150 {
            assert_eq!(esc.layer_idx, 0);
            assert_eq!(esc.stubs.len(), 1);
            assert!(esc.stubs[0].1 < Nm::from_um(600));
            assert!(esc.stubs[0].0.length_nm() <= 150_000.5);
        }

        // Slightly above 150 um uses the 150 um preset without duplicating a 200 um fallback.
        let above_150 = compute_necked_fallback(
            &static_idx,
            &board.pads[0],
            n_pwr,
            &[0, 1],
            Nm::from_um(200),
            &mut counters,
        );
        assert_eq!(above_150.len(), 8);
        for esc in &above_150 {
            assert!(esc.stubs[0].0.length_nm() <= 150_000.5);
        }

        // Zero max_neckdown_length returns immediately without any static checks.
        let mut zero_counters = NarrowphaseCounters::default();
        let zero = compute_necked_fallback(
            &static_idx,
            &board.pads[0],
            n_pwr,
            &[0, 1],
            Nm(0),
            &mut zero_counters,
        );
        assert!(zero.is_empty());
        assert_eq!(zero_counters, NarrowphaseCounters::default());

        // Shorter than 150 um (100 um) falls back to probing `max_neckdown_length` directly
        // so fine-pitch boards are not starved of escapes.
        let short_100 = compute_necked_fallback(
            &static_idx,
            &board.pads[0],
            n_pwr,
            &[0, 1],
            Nm::from_um(100),
            &mut counters,
        );
        assert_eq!(short_100.len(), 8);
        for esc in &short_100 {
            assert_eq!(esc.layer_idx, 0);
            assert_eq!(esc.stubs.len(), 1);
            assert!(esc.stubs[0].1 < Nm::from_um(600));
            assert!(
                esc.stubs[0].0.length_nm() <= 100_000.5,
                "fallback stub must respect max_neckdown_length (100 um), got {} nm",
                esc.stubs[0].0.length_nm()
            );
        }
    }

    #[test]
    fn two_seg_escape_synthesizes_l_stubs_when_all_one_seg_rays_blocked() {
        let mut b = Board::builder("two_seg_unit", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).rules(
            DesignRules {
                trace_width: Nm::from_um(150),
                min_trace_width: Some(Nm::from_um(150)),
                clearance: Nm::from_um(150),
                min_clearance: Some(Nm::from_um(150)),
                edge_clearance: Nm::from_um(500),
                ..Default::default()
            },
        );
        // active_w = 300 um (half = 150 um), narrow stub_w = 150 um (half = 75 um).
        let n_sig = b.add_net_with_rules("SIG", Some(Nm::from_um(300)), None);
        b.add_smd_circle_pad(
            "P1",
            Point::mm(5.0, 5.0),
            Nm::from_um(100),
            LayerId::TOP,
            Some(n_sig),
        );
        // L-corridor of TOP keepouts around (5.0, 5.0):
        // - W wall at x <= 4.90 (100 um gap: legal at 150 um, blocked at 300 um)
        // - N wall at y >= 5.10 (100 um gap)
        // - Thin E post at x in [5.10, 5.12], y >= 4.90 (blocks E, NE, SE rays from pad)
        // - S cap at x <= 5.10, y <= 4.70 (blocks S beyond y = 4.80 and SW)
        // Only a 2-segment L-stub (S by 200 um to (5.0, 4.80), then E by >= 250 um) escapes.
        b.add_keepout(
            "W",
            Rect::from_mm(4.0, 4.0, 4.90, 6.0),
            LayerSet::Single(LayerId::TOP),
        );
        b.add_keepout(
            "N",
            Rect::from_mm(4.0, 5.10, 6.0, 6.0),
            LayerSet::Single(LayerId::TOP),
        );
        b.add_keepout(
            "E_POST",
            Rect::from_mm(5.10, 4.90, 5.12, 6.0),
            LayerSet::Single(LayerId::TOP),
        );
        b.add_keepout(
            "S_CAP",
            Rect::from_mm(4.0, 4.0, 5.10, 4.70),
            LayerSet::Single(LayerId::TOP),
        );
        let board = b.build();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let mut counters = NarrowphaseCounters::default();

        // Below 200 + 250 = 450 um: no 2-segment escape fits.
        let too_short = compute_pad_escapes(
            &static_idx,
            &board.pads[0],
            n_sig,
            &[0],
            Nm::from_um(449),
            &mut counters,
        );
        assert!(too_short.full_width.is_empty());
        assert!(too_short.necked.is_empty());

        // Exact 450 um: finds < 4 two-segment escapes (exercises non-empty tail return).
        let exact = compute_pad_escapes(
            &static_idx,
            &board.pads[0],
            n_sig,
            &[0],
            Nm::from_um(450),
            &mut counters,
        );
        assert!(exact.full_width.is_empty());
        assert!(
            !exact.necked.is_empty() && exact.necked.len() < 4,
            "expected 1..4 two-segment escapes at 450 um, got {}",
            exact.necked.len()
        );
        for esc in &exact.necked {
            assert_eq!(esc.stubs.len(), 2);
            let (s1, w1) = esc.stubs[0];
            let (s2, w2) = esc.stubs[1];
            assert_eq!(w1, Nm::from_um(150));
            assert_eq!(w2, Nm::from_um(150));
            assert!(is_segment_statically_legal(&static_idx, s1, w1, 0, n_sig));
            assert!(is_segment_statically_legal(&static_idx, s2, w2, 0, n_sig));
            assert!(is_segment_statically_legal(
                &static_idx,
                Segment::new(esc.handoff, esc.handoff),
                Nm::from_um(300),
                0,
                n_sig,
            ));
        }

        // Generous 2.0 mm budget: caps at 4 two-segment escapes.
        let capped = compute_pad_escapes(
            &static_idx,
            &board.pads[0],
            n_sig,
            &[0],
            Nm::from_mm(2.0),
            &mut counters,
        );
        assert_eq!(capped.necked.len(), 4);
        for esc in &capped.necked {
            assert_eq!(esc.stubs.len(), 2);
            for &(seg, w) in &esc.stubs {
                assert!(is_segment_statically_legal(&static_idx, seg, w, 0, n_sig));
            }
            assert!(is_segment_statically_legal(
                &static_idx,
                Segment::new(esc.handoff, esc.handoff),
                Nm::from_um(300),
                0,
                n_sig,
            ));
        }
    }

    #[test]
    fn neckdown_fallback_escapes_statically_blocked_pad_below_150_um() {
        // Fine-pitch pad at (5.0, 5.0) with active_w = 600 um (half_w = 300 um) and a keepout
        // starting at y = 5.20 mm (200 um north of pad center):
        // - Full 600 um width is statically blocked at pad center (200 um < 300 um).
        // - At 150 um neckdown width (half_w = 75 um), pad center and southbound stubs are legal.
        // - A 120 um southbound stub lands at y = 4.88 mm (320 um >= 300 um -> full-width legal!).
        // - An 80 um stub lands at y = 4.92 mm (280 um < 300 um -> still blocked at full width).
        let mut b = Board::builder("sub_150_escape", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).rules(
            DesignRules {
                trace_width: Nm::from_um(200),
                min_trace_width: Some(Nm::from_um(150)),
                clearance: Nm::from_um(150),
                min_clearance: Some(Nm::from_um(150)),
                edge_clearance: Nm::from_um(500),
                ..Default::default()
            },
        );
        let n_pwr = b.add_net_with_rules("PWR", Some(Nm::from_um(600)), None);
        b.add_smd_rect_pad(
            "U1.1",
            Point::mm(5.0, 5.0),
            Nm::from_um(300),
            Nm::from_um(300),
            LayerId::TOP,
            Some(n_pwr),
        );
        b.add_keepout(
            "KO_NORTH",
            Rect::from_mm(3.0, 5.20, 7.0, 7.0),
            LayerSet::Single(LayerId::TOP),
        );
        let board = b.build();
        let static_idx = StaticIndex::build(&board, &RouteSeed::default()).unwrap();
        let mut counters = NarrowphaseCounters::default();

        // 80 um is too short to clear the 100 um deficit from keepout y = 5.20 mm.
        let too_short = compute_pad_escapes(
            &static_idx,
            &board.pads[0],
            n_pwr,
            &[0],
            Nm::from_um(80),
            &mut counters,
        );
        assert!(too_short.full_width.is_empty());
        assert!(too_short.necked.is_empty());

        // 120 um (< 150 um minimum preset) falls back to probing `max_neckdown_length` directly
        // and succeeds southbound with exact 120 um stub length.
        let escaped = compute_pad_escapes(
            &static_idx,
            &board.pads[0],
            n_pwr,
            &[0],
            Nm::from_um(120),
            &mut counters,
        );
        assert!(escaped.full_width.is_empty());
        assert!(
            !escaped.necked.is_empty(),
            "max_neckdown_length = 120 um (< 150 um) must synthesize a legal fallback escape"
        );
        for esc in &escaped.necked {
            assert_eq!(esc.layer_idx, 0);
            assert_eq!(esc.stubs.len(), 1);
            let (seg, w) = esc.stubs[0];
            assert!(is_octilinear(seg.start, seg.end));
            assert!(w < Nm::from_um(600));
            assert!(seg.length_nm() <= 120_000.5);
            assert!(is_segment_statically_legal(&static_idx, seg, w, 0, n_pwr));
            assert!(is_segment_statically_legal(
                &static_idx,
                Segment::new(esc.handoff, esc.handoff),
                Nm::from_um(600),
                0,
                n_pwr,
            ));
        }

        // Exact preset boundary: when 150 um is still blocked (need 200 um clearance) and
        // `max_neckdown_length == 250 um`, the 250 um preset must be tried (`len_nm > max_len_nm`,
        // not `>=`).
        let mut b2 = Board::builder("exact_250_escape", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).rules(
            DesignRules {
                trace_width: Nm::from_um(200),
                min_trace_width: Some(Nm::from_um(150)),
                clearance: Nm::from_um(150),
                min_clearance: Some(Nm::from_um(150)),
                edge_clearance: Nm::from_um(500),
                ..Default::default()
            },
        );
        let n_pwr2 = b2.add_net_with_rules("PWR", Some(Nm::from_um(600)), None);
        b2.add_smd_rect_pad(
            "U1.1",
            Point::mm(5.0, 5.0),
            Nm::from_um(300),
            Nm::from_um(300),
            LayerId::TOP,
            Some(n_pwr2),
        );
        // Keepout starts at y = 5.10 mm (100 um north of pad center):
        // - at 150 um south (y = 4.85 mm): dist = 250 um < 300 um (blocked!)
        // - at 250 um south (y = 4.75 mm): dist = 350 um >= 300 um (legal!)
        b2.add_keepout(
            "KO_NORTH2",
            Rect::from_mm(3.0, 5.10, 7.0, 7.0),
            LayerSet::Single(LayerId::TOP),
        );
        let board2 = b2.build();
        let static_idx2 = StaticIndex::build(&board2, &RouteSeed::default()).unwrap();
        let escaped_250 = compute_pad_escapes(
            &static_idx2,
            &board2.pads[0],
            n_pwr2,
            &[0],
            Nm::from_um(250),
            &mut counters,
        );
        assert!(escaped_250.full_width.is_empty());
        assert!(
            !escaped_250.necked.is_empty(),
            "exact 250 um preset must be probed when 150 um is blocked"
        );
        for esc in &escaped_250.necked {
            assert_eq!(esc.stubs.len(), 1);
            assert!(esc.stubs[0].0.length_nm() <= 250_000.5);
        }
    }
}
