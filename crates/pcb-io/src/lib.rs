//! KiCad (`.kicad_pcb` / `.kicad_pro`) board, design rule, and reference-routing importer.

#![warn(missing_docs)]

pub mod kicad;
/// Non-recursive KiCad S-expression parser and AST helpers.
pub mod sexpr;

pub use kicad::{
    DesignRulesOverride, DiffPairOverride, KicadCoordTransform, KicadError, KicadExportOptions,
    KicadLoadOptions, KicadMetadata, KicadNetEncoding, KicadUuidStyle, LengthRuleOverride,
    LoadedKicadBoard, NetRuleOverride, ParseWarning, RuleSource, SkewRuleOverride,
    export_kicad_pcb_file, export_kicad_pcb_str, load_kicad_pcb_file, parse_kicad_pcb_str,
    parse_kicad_pcb_str_with_dru, tessellate_arc_mm,
};
pub use sexpr::{SExpr, SExprError, parse_sexpr, skip_sexpr};
