//! Link-time check that the stack keeps enough room.
//!
//! The stack starts at the top of the AXI RAM and grows down towards .bss/.uninit; on the
//! Cortex-M7 nothing catches it running into them (no guard), it just corrupts statics -
//! the BeiDou firmware went silent at power-up that way. So refuse to link when the gap
//! is smaller than MIN_STACK.

const MIN_STACK: u32 = 64 * 1024;

fn main() {
    let out = std::path::PathBuf::from(std::env::var("OUT_DIR").unwrap());
    std::fs::write(
        out.join("stack_check.x"),
        format!(
            "ASSERT(_stack_start - __euninit >= {MIN_STACK:#x}, \"stack room below {} KB: \
             move big statics out of the AXI RAM (see DTCM in src/navtask.rs) - build.rs\");\n",
            MIN_STACK / 1024
        ),
    )
    .unwrap();
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rustc-link-arg-bins=-Tstack_check.x");
    println!("cargo:rerun-if-changed=build.rs");
}
