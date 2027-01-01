//! Interactive GPUI-Kit desktop PCB viewer and live routing timeline for `pcb-router-rs`.

mod app;
mod canvas;
mod platform;
mod state;

use std::ffi::OsString;
use std::path::PathBuf;
use std::sync::Arc;

use gpui_kit::component::{Theme, ThemeMode};
use gpui_kit::{
    AppContext as _, Bounds, KeyBinding, TaskExt as _, WindowBounds, WindowOptions, px,
    size as gpui_size,
};

use crate::app::{OpenBoard, PcbViewerApp};
use crate::platform::{RunController, SHUTDOWN_WAIT_LIMIT};

gpui_kit::actions!(pcb_ui, [Quit]);

/// Extract an optional positional `.kicad_pcb` path from CLI arguments (`pcb-ui [path/to/board.kicad_pcb]`).
fn parse_cli_board_path<I>(args: I) -> Option<PathBuf>
where
    I: IntoIterator<Item = OsString>,
{
    let mut iter = args.into_iter().skip(1);
    while let Some(arg) = iter.next() {
        if arg == "--" {
            return iter.next().map(PathBuf::from);
        }
        if arg.to_str().is_some_and(|s| s.starts_with('-')) {
            continue;
        }
        return Some(PathBuf::from(arg));
    }
    None
}

fn main() {
    let initial_board_path = parse_cli_board_path(std::env::args_os());
    let controller = Arc::new(RunController::new());
    let app = gpui_kit::platform::application().with_assets(gpui_kit::assets::Assets);

    app.run(move |cx| {
        gpui_kit::init(cx);
        Theme::change(ThemeMode::Dark, None, cx);

        let quit_controller = Arc::clone(&controller);
        cx.on_action(move |_: &Quit, cx| {
            let _ = quit_controller.shutdown(SHUTDOWN_WAIT_LIMIT);
            cx.quit();
        });
        cx.bind_keys([
            KeyBinding::new("cmd-q", Quit, None),
            KeyBinding::new("cmd-o", OpenBoard, None),
        ]);

        let close_controller = Arc::clone(&controller);
        cx.on_window_closed(move |cx, _window_id| {
            if cx.windows().is_empty() {
                let _ = close_controller.shutdown(SHUTDOWN_WAIT_LIMIT);
                cx.quit();
            }
        })
        .detach();

        let bounds = Bounds::centered(None, gpui_size(px(1280.0), px(820.0)), cx);
        let options = WindowOptions {
            window_bounds: Some(WindowBounds::Windowed(bounds)),
            ..WindowOptions::default()
        };

        let view_controller = Arc::clone(&controller);
        let initial_path = initial_board_path.clone();
        gpui_kit::open_window(options, cx, move |window, cx| {
            cx.new(|cx| PcbViewerApp::new(Arc::clone(&view_controller), initial_path, window, cx))
        })
        .detach_and_log_err(cx);
    });
}

#[cfg(test)]
mod tests {
    use std::ffi::OsString;
    use std::path::PathBuf;

    use super::parse_cli_board_path;

    #[test]
    fn parse_cli_board_path_handles_missing_positional_and_double_dash() {
        assert_eq!(parse_cli_board_path([OsString::from("pcb-ui")]), None);
        assert_eq!(
            parse_cli_board_path([OsString::from("pcb-ui"), OsString::from("my.kicad_pcb")]),
            Some(PathBuf::from("my.kicad_pcb"))
        );
        assert_eq!(
            parse_cli_board_path([
                OsString::from("pcb-ui"),
                OsString::from("--"),
                OsString::from("-leading.kicad_pcb"),
            ]),
            Some(PathBuf::from("-leading.kicad_pcb"))
        );
    }
}
