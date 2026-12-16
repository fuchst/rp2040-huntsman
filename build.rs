use std::env;
use std::fs::File;
use std::io::Write;
use std::path::PathBuf;

fn main() {
    // Copy the dual-bank application memory.x into OUT_DIR and prioritize it in linker search.
    // Note: Do NOT pass -Tlink-rp.x for the application because embassy-rp runs with `boot2-none`
    // and the bootloader owns the 0x10000000 .boot2 region.
    let out = &PathBuf::from(env::var_os("OUT_DIR").unwrap());
    File::create(out.join("memory.x"))
        .unwrap()
        .write_all(include_bytes!("memory.x"))
        .unwrap();
    File::create(out.join("link-ram.x"))
        .unwrap()
        .write_all(include_bytes!("link-ram.x"))
        .unwrap();

    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rustc-link-arg=-Tlink-ram.x");
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-changed=link-ram.x");
    println!("cargo:rerun-if-changed=build.rs");
}
