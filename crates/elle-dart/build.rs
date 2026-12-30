//! This build script copies the `memory.x` file from the crate root into
//! a directory where the linker can always find it at build time.
//! For many projects this is optional, as the linker always searches the
//! project root directory -- wherever `Cargo.toml` is. However, if you
//! are using a workspace or have a more complicated build setup, this
//! build script becomes required. Additionally, by requesting that
//! Cargo re-run the build script whenever `memory.x` is changed,
//! updating `memory.x` ensures a rebuild of the application with the
//! new memory settings.

use std::env;
use std::fs;
use std::path::PathBuf;

/// Flash layout of each board revision, shared with the firmware.
#[allow(dead_code)]
mod flash_map {
    include!("../elle-config/src/flash_map.rs");
}

/// The `FLASH` length in the checked-in `memory.x`: rev A's.
const FLASH_LENGTH: &str = "LENGTH = 2048K";

fn main() {
    let map = if env::var_os("CARGO_FEATURE_BOARD_REV_B").is_some() {
        flash_map::REV_B
    } else {
        flash_map::REV_A
    };

    // Put `memory.x` in our output directory and ensure it's on the linker search
    // path, with the program region ending where the board's settings begin.
    let memory = include_str!("memory.x");
    assert_eq!(
        memory.matches(FLASH_LENGTH).count(),
        1,
        "memory.x must hold `{FLASH_LENGTH}` exactly once"
    );
    let memory = memory.replace(FLASH_LENGTH, &format!("LENGTH = {}K", map.code_end / 1024));
    let out = &PathBuf::from(env::var_os("OUT_DIR").unwrap());
    fs::write(out.join("memory.x"), memory).unwrap();
    println!("cargo:rustc-link-search={}", out.display());

    // By default, Cargo will re-run a build script whenever
    // any file in the project changes. Here only these decide the output.
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-changed=../elle-config/src/flash_map.rs");

    println!("cargo:rustc-link-arg-bins=--nmagic");
    println!("cargo:rustc-link-arg-bins=-Tlink.x");
    println!("cargo:rustc-link-arg-bins=-Tdefmt.x");
}
