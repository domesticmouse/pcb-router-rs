//! GPUI-specific keyboard shortcut classification for `pcb-ui`.
//!
//! Shared workbench state types (`EngineMode`, `ScrubMode`, `FixtureSelection`, `LayerVisibility`,
//! `RunStatus`) live in `pcb_workbench::state`.

/// Keyboard shortcut recognized by `PcbViewerApp`.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum KeyShortcut {
    /// Fit the board outline into the viewport (`F`).
    FitBoard,
    /// Step the timeline backward by one event (`Left`).
    StepBack,
    /// Step the timeline forward by one event (`Right`).
    StepForward,
    /// Toggle the 0-based copper layer index (`1`–`9`).
    ToggleLayer(usize),
}

/// Classify a key-down event into a [`KeyShortcut`], ignoring chords with `platform`, `control`,
/// or `alt` modifiers held.
pub fn resolve_key_shortcut(
    key: &str,
    platform: bool,
    control: bool,
    alt: bool,
) -> Option<KeyShortcut> {
    if platform || control || alt {
        return None;
    }
    match key {
        "f" => Some(KeyShortcut::FitBoard),
        "left" => Some(KeyShortcut::StepBack),
        "right" => Some(KeyShortcut::StepForward),
        "1" | "2" | "3" | "4" | "5" | "6" | "7" | "8" | "9" => Some(KeyShortcut::ToggleLayer(
            (key.as_bytes()[0] - b'1') as usize,
        )),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn resolve_key_shortcut_guards_platform_control_and_alt_modifiers() {
        assert_eq!(
            resolve_key_shortcut("f", false, false, false),
            Some(KeyShortcut::FitBoard)
        );
        assert_eq!(
            resolve_key_shortcut("left", false, false, false),
            Some(KeyShortcut::StepBack)
        );
        assert_eq!(
            resolve_key_shortcut("right", false, false, false),
            Some(KeyShortcut::StepForward)
        );
        assert_eq!(
            resolve_key_shortcut("1", false, false, false),
            Some(KeyShortcut::ToggleLayer(0))
        );
        assert_eq!(
            resolve_key_shortcut("9", false, false, false),
            Some(KeyShortcut::ToggleLayer(8))
        );
        assert_eq!(resolve_key_shortcut("0", false, false, false), None);

        // Any platform / control / alt modifier suppresses shortcuts.
        assert_eq!(resolve_key_shortcut("f", true, false, false), None);
        assert_eq!(resolve_key_shortcut("left", false, true, false), None);
        assert_eq!(resolve_key_shortcut("right", false, false, true), None);
        assert_eq!(resolve_key_shortcut("1", false, false, true), None);
        assert_eq!(resolve_key_shortcut("f", false, false, true), None);
    }
}
