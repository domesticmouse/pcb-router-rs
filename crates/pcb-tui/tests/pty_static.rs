//! Tier C headless PTY integration tests for the static full-screen `pcb-tui` viewer.
//!
//! Each `#[test]` invokes `tgk_term::harness::Harness` at most once (libtest re-exec constraint).

use std::time::Duration;

use pcb_tui::app::{default_app_options, run_cli_with_options};
use pcb_tui::cli::Cli;
use tgk::Transport;
use tgk_protocol::model::{Geometry, Model, Rule};
use tgk_term::harness::{Harness, Profile};

const TIMEOUT: Duration = Duration::from_secs(15);

fn assert_termios_restored(termios_debug: &str) {
    assert!(
        termios_debug.contains("ICANON") && termios_debug.contains("ECHO"),
        "expected canonical+echo Termios to be restored, got: {termios_debug}"
    );
}

fn assert_no_protocol_violations(output: &[u8], cols: u16, rows: u16, cell_w: u32, cell_h: u32) {
    let mut model = Model::new(Geometry {
        cols,
        rows,
        cell_width: cell_w,
        cell_height: cell_h,
    });
    model.feed(output);
    let violations: Vec<_> = model
        .violations()
        .iter()
        .filter(|v| match &v.rule {
            // Ignore the harmless startup delete of an unused image ID and the lack of PNG/zlib
            // media decoders on Model::new's default InMemory backend.
            Rule::UnknownImage { .. } => false,
            Rule::Unsupported { feature } if feature.contains("media that cannot") => false,
            _ => true,
        })
        .collect();
    assert!(
        violations.is_empty(),
        "unexpected TGP protocol violations: {violations:?}"
    );
}

#[test]
fn ghostty_static_render_zero_violations_and_clean_quit() {
    let mut profile = Profile::ghostty();
    // Use inline transport so all TGP commands flow through the captured PTY stream into Model.
    if let Some(gfx) = &mut profile.graphics {
        gfx.transports = tgk_term::harness::Transports::REMOTE;
    }
    let cell = profile.cell_size.expect("ghostty profile has cell size");

    let session = Harness::new(profile)
        .size(120, 30)
        .run(|| {
            let cli = Cli::try_parse_args(["pcb-tui"]).expect("default CLI parses");
            let opts = default_app_options().transport(Some(Transport::Inline));
            let code = run_cli_with_options(&cli, opts);
            assert_eq!(code, std::process::ExitCode::SUCCESS);
        })
        .expect("spawn harness");

    assert!(
        session.wait_for(b"sample_breakout", TIMEOUT),
        "timed out waiting for initial toolbar chrome"
    );
    assert!(
        session.wait_for(b"\x1b[?2026l", TIMEOUT),
        "timed out waiting for synchronized frame"
    );

    session.send(b"q").expect("send quit");
    let outcome = session.wait(TIMEOUT).expect("wait for clean exit");

    assert!(
        outcome.status.success(),
        "expected exit 0, got {:?}",
        outcome.status
    );
    assert_termios_restored(&format!("{:?}", outcome.termios.local_modes));
    assert!(
        outcome.output.windows(8).any(|w| w == b"\x1b[?1049h"),
        "expected alternate screen enter sequence"
    );
    assert!(
        outcome.output.windows(8).any(|w| w == b"\x1b[?1049l"),
        "expected alternate screen leave sequence on exit"
    );
    assert!(
        outcome.output.windows(3).any(|w| w == b"\x1b_G"),
        "expected Kitty TGP graphics upload sequences"
    );
    assert_no_protocol_violations(&outcome.output, 120, 30, cell.width_px, cell.height_px);
}

#[test]
fn interactive_input_layer_sidebar_zen_help_and_40x10_resize_recovery() {
    let mut profile = Profile::ghostty();
    if let Some(gfx) = &mut profile.graphics {
        gfx.transports = tgk_term::harness::Transports::REMOTE;
    }

    let session = Harness::new(profile)
        .size(120, 30)
        .run(|| {
            let cli = Cli::try_parse_args(["pcb-tui"]).expect("default CLI parses");
            let opts = default_app_options().transport(Some(Transport::Inline));
            let code = run_cli_with_options(&cli, opts);
            assert_eq!(code, std::process::ExitCode::SUCCESS);
        })
        .expect("spawn harness");

    // Initial boot renders toolbar + sidebar + board.
    assert!(
        session.wait_for(b"COPPER LAYERS", TIMEOUT),
        "expected docked sidebar on 120x30"
    );

    // Toggle layer 1, sidebar b, zen z, exit zen z.
    session.send(b"1").expect("toggle layer 1");
    session.send(b"b").expect("toggle sidebar");
    session.send(b"z").expect("enter zen");
    session.send(b"z").expect("exit zen");

    // Open Help modal via `?` and dismiss with Esc.
    let before_help = session.output_len();
    session.send(b"?").expect("open help");
    assert!(
        session.wait_for_after(before_help, b"Keyboard & Mouse Help", TIMEOUT),
        "expected Help modal to render"
    );
    session.send(b"\x1b").expect("dismiss help");

    // Shrink below 40x10 minimum guard.
    let before_small = session.output_len();
    session.resize(35, 9).expect("resize below 40x10");
    assert!(
        session.wait_for_after(before_small, b"Terminal too small", TIMEOUT),
        "expected 40x10 too-small notice"
    );

    // Resize back to 100x24 and confirm recovery.
    let before_recover = session.output_len();
    session.resize(100, 24).expect("resize back to 100x24");
    assert!(
        session.wait_for_after(before_recover, b"sample_breakout", TIMEOUT),
        "expected toolbar recovery after resize"
    );

    session.send(b"q").expect("quit");
    let outcome = session.wait(TIMEOUT).expect("wait for clean exit");
    assert!(
        outcome.status.success(),
        "expected exit 0, got {:?}",
        outcome.status
    );
    assert_termios_restored(&format!("{:?}", outcome.termios.local_modes));
}
