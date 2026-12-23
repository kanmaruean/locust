//! Puts the icon, the manifest and the version into the Windows program. Other systems need
//! nothing of this.

/// The app's own icon drawing.
#[cfg(windows)]
#[allow(dead_code)]
#[path = "src/icon.rs"]
mod icon;

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=src/icon.rs");
    println!("cargo:rerun-if-changed=windows/locust.manifest");
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() != Ok("windows") {
        return;
    }
    // `winresource` is a dependency only on Windows, so that other systems do not build it.
    #[cfg(windows)]
    add_resources();
    #[cfg(not(windows))]
    println!(
        "cargo:warning=built without its manifest, which the app needs to start: build it on Windows"
    );
}

/// For every program of this package, tests too: none starts without the manifest.
#[cfg(windows)]
fn add_resources() {
    let out = std::env::var("OUT_DIR").expect("cargo sets OUT_DIR");
    let folder = std::env::var("CARGO_MANIFEST_DIR").expect("cargo sets CARGO_MANIFEST_DIR");
    let ico = format!("{out}/locust.ico");
    std::fs::write(&ico, icon::ico()).expect("the icon can be written");
    winresource::WindowsResource::new()
        .set_icon(&ico)
        .set_manifest_file(&format!("{folder}/windows/locust.manifest"))
        .set_language(0x0409) // English (United States)
        .set("ProductName", "Locust")
        .set("FileDescription", "Locust")
        .set("OriginalFilename", "Locust.exe")
        .compile()
        .expect("the resources compile (they need rc.exe from the Windows SDK)");
}
