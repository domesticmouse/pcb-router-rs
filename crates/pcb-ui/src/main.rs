//! Interactive GPUI-Kit desktop PCB viewer and live routing timeline for `pcb-router-rs`.

mod app;
mod canvas;
mod platform;
mod state;

use std::sync::Arc;

use gpui_kit::component::{Theme, ThemeMode};
use gpui_kit::{
    AppContext as _, Bounds, KeyBinding, TaskExt as _, WindowBounds, WindowOptions, px,
    size as gpui_size,
};

use crate::app::PcbViewerApp;
use crate::platform::{RunController, SHUTDOWN_WAIT_LIMIT};

gpui_kit::actions!(pcb_ui, [Quit]);

fn main() {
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
        cx.bind_keys([KeyBinding::new("cmd-q", Quit, None)]);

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
        gpui_kit::open_window(options, cx, move |window, cx| {
            cx.new(|cx| PcbViewerApp::new(Arc::clone(&view_controller), window, cx))
        })
        .detach_and_log_err(cx);
    });
}
