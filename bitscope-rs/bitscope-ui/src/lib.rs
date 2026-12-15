//! # bitscope-ui
//!
//! Desktop UI for the bitscope-rs stack — the DSO + Logic replacement front
//! end. **Scaffold:** the crate exists so the UI sits beside
//! [`bitscope_core`] rather than inside it, and so the device layer can be
//! given a UI-shaped API before any framework is committed to.
//!
//! ## Intended shape
//!
//! - **Shell:** Tauri (native window, Rust backend, web front end).
//! - **Rendering:** nyxcharts on wgpu, for the waveform surface.
//! - **Device:** [`bitscope_core`] on a worker thread, handing captures to the
//!   renderer. [`bitscope_core::channel::ByteChannel`] is `Send` precisely so a
//!   connected scope can be moved off the UI thread.
//!
//! ## The open decision (deliberately not yet made)
//!
//! The main integration risk is how a wgpu surface gets into a Tauri window:
//!
//! 1. **Native child surface** — render wgpu directly into a child window.
//!    Fastest and avoids the browser compositor, but the platform-window
//!    plumbing is fiddly and differs per OS.
//! 2. **Webview canvas** — render into a WebGPU/WebGL canvas inside the
//!    webview. Simpler and portable, but adds a compositing hop and depends on
//!    the webview's WebGPU support.
//!
//! No framework dependency is pinned here until that is prototyped, because
//! the choice shapes the whole crate. A thin vertical slice — one surface
//! drawing live samples from
//! [`BitScope::capture_logic`](bitscope_core::vm::BitScope::capture_logic) —
//! should settle it before any UI is built on top.
//!
//! ## What already works underneath
//!
//! The device layer this will sit on is complete and hardware-validated for
//! logic capture and signal generation; see the workspace README. The analog
//! capture path is the remaining gap and is what a DSO view will need.

/// Placeholder so the crate has a public surface while it is a scaffold.
///
/// Returns a one-line description of the intended UI, mostly so that
/// `cargo test --workspace` has something to assert and the crate cannot
/// silently stop compiling as the core API changes.
pub fn describe() -> &'static str {
    "bitscope-ui: Tauri + nyxcharts front end for bitscope-core (scaffold)"
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn describes_itself() {
        assert!(describe().contains("bitscope-core"));
    }

    /// The scaffold links against the device layer, so an API break in
    /// `bitscope-core` fails here rather than surfacing later.
    #[test]
    fn links_against_the_device_layer() {
        use bitscope_core::capture::CaptureConfig;
        use bitscope_core::vm::{DeviceParams, LogicPlan};

        let config = CaptureConfig {
            sample_rate_hz: 1e6,
            samples: 1024,
            logic_channels: vec![],
            trigger: None,
        };
        let plan = LogicPlan::new(&config, &DeviceParams::micro()).unwrap();
        assert_eq!(plan.sample_rate_hz, 1e6);
    }
}
