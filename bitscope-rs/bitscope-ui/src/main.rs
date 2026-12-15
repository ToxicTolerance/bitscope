//! Entry point for the desktop UI.
//!
//! The UI is a scaffold (see the crate docs in `lib.rs`): the window shell and
//! render surface are not built yet, so this binary just reports where things
//! stand instead of opening a window it cannot yet draw into.

fn main() {
    println!("{}", bitscope_ui::describe());
    println!();
    println!("Not yet implemented. The device layer is ready; the open decision");
    println!("is how to host a wgpu surface in a Tauri window — see the crate");
    println!("docs in bitscope-ui/src/lib.rs.");
    println!();
    println!("Working today, via the CLI:");
    println!("  bitscope ports");
    println!("  bitscope selftest <port>");
    println!("  bitscope capture <port> --uart");
    println!("  bitscope awg <port> --freq 1000");
}
