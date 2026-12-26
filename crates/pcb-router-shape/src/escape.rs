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

    // 1. Check full Routing Target width across all eligible layers first.
    let mut blocked_layers: Vec<u8> = Vec::new();
    for &li in routable_layers {
        let layer_id = board.layers[li as usize].id;
        if !pad.layers.contains(layer_id) {
            continue;
        }
        let zero_seg = Segment::new(pad.position, pad.position);
        if check_segment_static_counted(static_idx, zero_seg, active_w, li, net, counters).is_ok() {
            set.full_width.push(PadEscape {
                layer_idx: li,
                handoff: pad.position,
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
            pad.position,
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

    let mut out = Vec::new();
    for &li in routable_layers {
        let layer_id = board.layers[li as usize].id;
        if !pad.layers.contains(layer_id) {
            continue;
        }
        if let Some(escapes) = find_necked_escapes_on_layer(
            static_idx,
            pad.position,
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
    const ONE_SEG_LENS_UM: [i64; 9] = [150, 250, 400, 600, 850, 1100, 1400, 1700, 2000];
    const LEG1_UM: [i64; 4] = [200, 350, 550, 800];
    const LEG2_UM: [i64; 4] = [250, 500, 800, 1100];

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
        //    legal handoff per direction at this widest legal width.
        let mut found_one_seg: Vec<PadEscape> = Vec::new();
        for &(dx, dy) in &DIRS8 {
            for &len_um in &ONE_SEG_LENS_UM {
                let len_nm = len_um * 1_000;
                if len_nm > max_len_nm {
                    break;
                }
                let step = if dx != 0 && dy != 0 {
                    ((len_nm as f64) / SQRT_2).floor() as i64
                } else {
                    len_nm
                };
                if step <= 0 {
                    continue;
                }
                let p1 = Point::nm(origin.x.0 + dx * step, origin.y.0 + dy * step);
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
                    found_one_seg.push(PadEscape {
                        layer_idx,
                        handoff: p1,
                        stubs: vec![(seg1, stub_w)],
                    });
                    break;
                }
            }
        }
        if !found_one_seg.is_empty() {
            return Some(found_one_seg);
        }

        // 2. Fallback to 2-segment octilinear L-stubs (out of a tight pad row, then turn).
        let mut found_two_seg: Vec<PadEscape> = Vec::new();
        for &l1_um in &LEG1_UM {
            let l1_nm = l1_um * 1_000;
            if l1_nm >= max_len_nm {
                continue;
            }
            for &(dx1, dy1) in &DIRS8 {
                let s1 = if dx1 != 0 && dy1 != 0 {
                    ((l1_nm as f64) / SQRT_2).floor() as i64
                } else {
                    l1_nm
                };
                if s1 <= 0 {
                    continue;
                }
                let p1 = Point::nm(origin.x.0 + dx1 * s1, origin.y.0 + dy1 * s1);
                let seg1 = Segment::new(origin, p1);
                if check_segment_static_counted(static_idx, seg1, stub_w, layer_idx, net, counters)
                    .is_err()
                {
                    continue;
                }
                for &l2_um in &LEG2_UM {
                    let l2_nm = l2_um * 1_000;
                    if l1_nm + l2_nm > max_len_nm {
                        continue;
                    }
                    for &(dx2, dy2) in &DIRS8 {
                        if (dx1 == dx2 && dy1 == dy2) || (dx1 == -dx2 && dy1 == -dy2) {
                            continue;
                        }
                        let s2 = if dx2 != 0 && dy2 != 0 {
                            ((l2_nm as f64) / SQRT_2).floor() as i64
                        } else {
                            l2_nm
                        };
                        if s2 <= 0 {
                            continue;
                        }
                        let p2 = Point::nm(p1.x.0 + dx2 * s2, p1.y.0 + dy2 * s2);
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
    use pcb_core::{Board, DesignRules, LayerId, Nm, Point, Rect, RouteSeed};

    use super::*;
    use crate::inflation::is_octilinear;
    use crate::narrowphase::is_segment_statically_legal;

    #[test]
    fn neckdown_synthesizes_legal_stub_when_wide_trace_is_blocked_at_fine_pitch_pad() {
        let mut b =
            Board::builder("neck_unit", Rect::from_mm(0.0, 0.0, 20.0, 10.0)).rules(DesignRules {
                trace_width: Nm::from_um(200),
                min_trace_width: Some(Nm::from_um(150)),
                clearance: Nm::from_um(150),
                min_clearance: Some(Nm::from_um(150)),
                edge_clearance: Nm::from_um(500),
                via_diameter: Nm::from_um(600),
                via_drill: Nm::from_um(300),
                ..Default::default()
            });
        let n_pwr = b.add_net_with_rules("PWR", Some(Nm::from_um(600)), None);
        let n_other = b.add_net("OTHER");

        // Tight 0.65 mm pitch SMD row: 0.30 mm wide pads, 0.35 mm gap.
        // At 0.60 mm active_w (half_w = 0.30 mm), distance to neighbor pad edge is
        // 0.65 - 0.15 = 0.50 mm -> actual clearance = 0.50 - 0.30 = 0.20 mm >= 0.15 mm.
        // Make pitch 0.55 mm -> edge dist = 0.40 mm -> 0.40 - 0.30 = 0.10 mm < 0.15 mm (blocked!).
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
        let board = b.build();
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
            assert!(!esc.stubs.is_empty());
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
}
