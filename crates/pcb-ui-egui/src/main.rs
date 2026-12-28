//! Desktop entry point for the stock `eframe`/`egui` PCB viewer (`pcb-ui-egui`).

use std::sync::Arc;

mod app;
mod canvas;
mod platform;
mod scene;
mod state;

use app::EguiPcbViewerApp;
use platform::RunController;

const APP_TITLE: &str = "PCB Router Viewer (egui)";

fn main() -> eframe::Result {
    let mut native_options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title(APP_TITLE)
            .with_inner_size([1280.0, 820.0]),
        persist_window: false,
        renderer: eframe::Renderer::Wgpu,
        ..Default::default()
    };

    #[cfg(target_os = "macos")]
    {
        let mut setup = eframe::egui_wgpu::WgpuSetupCreateNew::without_display_handle();
        setup.instance_descriptor.backends = wgpu::Backends::METAL;
        native_options.wgpu_options.wgpu_setup = eframe::egui_wgpu::WgpuSetup::CreateNew(setup);
    }

    eframe::run_native(
        APP_TITLE,
        native_options,
        Box::new(|cc| {
            app::install_fonts(&cc.egui_ctx);
            cc.egui_ctx.set_theme(egui::Theme::Dark);
            cc.egui_ctx.set_visuals(egui::Visuals::dark());
            cc.egui_ctx.options_mut(|o| o.zoom_with_keyboard = false);

            let wake_ctx = cc.egui_ctx.clone();
            let controller =
                RunController::with_on_update(Arc::new(move || wake_ctx.request_repaint()));
            Ok(Box::new(EguiPcbViewerApp::new(controller)))
        }),
    )
}

#[cfg(all(test, target_os = "macos"))]
mod tests {
    #[test]
    fn wgpu_enables_metal_backend_on_macos() {
        assert!(
            wgpu::Instance::enabled_backend_features().contains(wgpu::Backends::METAL),
            "macOS build must compile wgpu with the METAL backend feature enabled"
        );
    }
}
