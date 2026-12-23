//! Write the app's icon: `docs/logo.svg` and its version in one colour, `docs/logo-mono.svg`, or
//! with a folder given, the PNG files `iconutil` makes a macOS `.icns` from. `macos/bundle.sh`
//! runs it.
//!
//! `cargo run -p algo-app --example icon -- [Locust.iconset]`

use std::error::Error;
use std::fs::{self, File};
use std::path::Path;

use algo_app::icon::{LEAP, LEAP_SMALL};

fn main() -> Result<(), Box<dyn Error>> {
    let Some(folder) = std::env::args_os().nth(1) else {
        let docs = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../docs");
        fs::write(docs.join("logo.svg"), LEAP.svg(true) + "\n")?;
        fs::write(docs.join("logo-mono.svg"), LEAP.one_colour_svg() + "\n")?;
        return Ok(());
    };
    fs::create_dir_all(&folder)?;
    for points in [16, 32, 128, 256, 512] {
        for (scale, suffix) in [(1, ""), (2, "@2x")] {
            let size = points * scale;
            let sprite = if size < 32 { &LEAP_SMALL } else { &LEAP };
            let file = File::create(
                Path::new(&folder).join(format!("icon_{points}x{points}{suffix}.png")),
            )?;
            let mut png = png::Encoder::new(file, size as u32, size as u32);
            png.set_color(png::ColorType::Rgba);
            png.set_depth(png::BitDepth::Eight);
            png.write_header()?.write_image_data(&sprite.render(size))?;
        }
    }
    Ok(())
}
