//! Shared Kitty TGP protocol-hygiene assertion helper for Tier C PTY tests.

use tgk_protocol::model::{Geometry, Model, Rule};

/// Feed captured PTY output into `tgk_protocol::model::Model` and assert zero unexpected TGP
/// protocol violations.
pub fn assert_no_protocol_violations(
    output: &[u8],
    cols: u16,
    rows: u16,
    cell_w: u32,
    cell_h: u32,
) {
    let mut model = Model::new(Geometry {
        cols,
        rows,
        cell_width: cell_w,
        cell_height: cell_h,
    });
    model.feed(output);
    let has_unbacked_media = model.violations().iter().any(|v| {
        matches!(
            &v.rule,
            Rule::Unsupported { feature } if feature.contains("media that cannot")
        )
    });
    let violations: Vec<_> = model
        .violations()
        .iter()
        .filter(|v| match &v.rule {
            // Ignore the harmless startup delete of an unused image ID, the two-stage tmux probe
            // re-sending its `a=q` SHM probe wrapped in DCS passthrough, and the lack of PNG/zlib
            // media decoders on Model::new's default InMemory backend (which also causes
            // continuation chunks of a rejected chunked `a=f` PNG upload to appear as OrphanChunk).
            Rule::UnknownImage { .. } => false,
            Rule::SharedMemoryReused { .. } if v.context.contains("a=q") => false,
            Rule::Unsupported { feature } if feature.contains("media that cannot") => false,
            Rule::OrphanChunk if has_unbacked_media && v.context.contains("a=f") => false,
            _ => true,
        })
        .collect();
    assert!(
        violations.is_empty(),
        "unexpected TGP protocol violations: {violations:?}"
    );
}
