use std::env;
use std::fs::{self, File};
use std::io::Write;
use std::path::PathBuf;
use std::process::Command;

fn resolve_git_version() -> String {
    if let Ok(v) = env::var("FW_VERSION") {
        let v = v.trim();
        if !v.is_empty() {
            return v.to_string();
        }
    }

    if let Ok(out) = Command::new("git")
        .args(["describe", "--tags", "--always", "--dirty"])
        .output()
    {
        if out.status.success() {
            let s = String::from_utf8_lossy(&out.stdout).trim().to_string();
            if !s.is_empty() {
                return s;
            }
        }
    }

    if let Ok(head) = fs::read_to_string(".git/HEAD") {
        let head = head.trim();
        if let Some(ref_path) = head.strip_prefix("ref: ") {
            println!("cargo:rerun-if-changed=.git/{ref_path}");
            if let Ok(hash) = fs::read_to_string(format!(".git/{ref_path}")) {
                let hash = hash.trim();
                if hash.len() >= 7 {
                    return hash[..7].to_string();
                }
            }
        } else if head.len() >= 7 {
            return head[..7].to_string();
        }
    }

    env!("CARGO_PKG_VERSION").to_string()
}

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
    println!("cargo:rustc-env=FW_VERSION={}", resolve_git_version());
    println!("cargo:rerun-if-env-changed=FW_VERSION");
    println!("cargo:rerun-if-changed=.git/HEAD");
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-changed=link-ram.x");
    println!("cargo:rerun-if-changed=build.rs");
}
