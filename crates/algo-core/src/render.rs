use std::collections::HashMap;
use std::io::Write;

use glam::DVec3;

use crate::error::{CoreError, Result};
use crate::geometry::Mesh;

/// Camera presets for headless CAD inspection previews.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CameraView {
    /// 2x2 contact sheet: Isometric, Front, Right, Top.
    Quad,
    /// Product-shot elevated front perspective view.
    Hero,
    Iso,
    Front,
    Back,
    Right,
    Left,
    Top,
}

#[derive(Debug, Clone, Copy)]
pub struct RenderOptions {
    pub width: u32,
    pub height: u32,
    pub view: CameraView,
    pub wireframe: bool,
}

impl Default for RenderOptions {
    fn default() -> Self {
        Self {
            width: 800,
            height: 800,
            view: CameraView::Quad,
            wireframe: true,
        }
    }
}

struct Framebuffer {
    width: usize,
    height: usize,
    rgb: Vec<u8>,
    depth: Vec<f64>,
}

impl Framebuffer {
    fn new(width: usize, height: usize, bg: [u8; 3]) -> Self {
        let mut rgb = Vec::with_capacity(width * height * 3);
        for _ in 0..(width * height) {
            rgb.extend_from_slice(&bg);
        }
        Self {
            width,
            height,
            rgb,
            depth: vec![f64::NEG_INFINITY; width * height],
        }
    }

    fn set_pixel(&mut self, x: usize, y: usize, color: [u8; 3]) {
        if x < self.width && y < self.height {
            let i = (y * self.width + x) * 3;
            self.rgb[i] = color[0];
            self.rgb[i + 1] = color[1];
            self.rgb[i + 2] = color[2];
        }
    }

    fn blit_pixel_depth(&mut self, x: usize, y: usize, z: f64, color: [u8; 3]) {
        if x < self.width && y < self.height {
            let idx = y * self.width + x;
            if z > self.depth[idx] {
                self.depth[idx] = z;
                let p = idx * 3;
                self.rgb[p] = color[0];
                self.rgb[p + 1] = color[1];
                self.rgb[p + 2] = color[2];
            }
        }
    }

    fn blit_line_depth(
        &mut self,
        p0: (f64, f64, f64),
        p1: (f64, f64, f64),
        z_bias: f64,
        color: [u8; 3],
        vp: Viewport,
    ) {
        let dx = p1.0 - p0.0;
        let dy = p1.1 - p0.1;
        let steps = dx.abs().max(dy.abs()).ceil() as usize;
        if steps == 0 {
            return;
        }
        let inv = 1.0 / (steps as f64);
        for s in 0..=steps {
            let t = (s as f64) * inv;
            let px = (p0.0 + dx * t).round() as isize;
            let py = (p0.1 + dy * t).round() as isize;
            if px >= vp.x0 as isize
                && px < (vp.x0 + vp.w) as isize
                && py >= vp.y0 as isize
                && py < (vp.y0 + vp.h) as isize
            {
                let z = p0.2 + (p1.2 - p0.2) * t + z_bias;
                let idx = (py as usize) * self.width + (px as usize);
                if z >= self.depth[idx] {
                    let p = idx * 3;
                    self.rgb[p] = color[0];
                    self.rgb[p + 1] = color[1];
                    self.rgb[p + 2] = color[2];
                }
            }
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct Viewport {
    x0: usize,
    y0: usize,
    w: usize,
    h: usize,
}

struct OrthoCamera {
    right: DVec3,
    up: DVec3,
    /// Direction pointing FROM the scene TOWARD the camera (view +Z).
    eye_dir: DVec3,
}

impl OrthoCamera {
    fn for_view(view: CameraView) -> (&'static str, Self) {
        match view {
            CameraView::Iso | CameraView::Quad => {
                let eye_dir = DVec3::new(1.0, -1.0, 0.8).normalize();
                ("ISO", Self::from_eye_dir(eye_dir, DVec3::Z))
            }
            CameraView::Hero => {
                let eye_dir = DVec3::new(0.0, -1.0, 0.56).normalize();
                ("HERO", Self::from_eye_dir(eye_dir, DVec3::Z))
            }
            CameraView::Front => ("FRONT", Self::from_eye_dir(DVec3::NEG_Y, DVec3::Z)),
            CameraView::Back => ("BACK", Self::from_eye_dir(DVec3::Y, DVec3::Z)),
            CameraView::Right => ("RIGHT", Self::from_eye_dir(DVec3::X, DVec3::Z)),
            CameraView::Left => ("LEFT", Self::from_eye_dir(DVec3::NEG_X, DVec3::Z)),
            CameraView::Top => ("TOP", Self::from_eye_dir(DVec3::Z, DVec3::Y)),
        }
    }

    fn from_eye_dir(eye_dir: DVec3, world_up: DVec3) -> Self {
        let eye_dir = eye_dir.normalize();
        let right = world_up.cross(eye_dir).normalize();
        let up = eye_dir.cross(right).normalize();
        Self { right, up, eye_dir }
    }

    fn project(&self, p: DVec3, center: DVec3) -> DVec3 {
        let rel = p - center;
        DVec3::new(rel.dot(self.right), rel.dot(self.up), rel.dot(self.eye_dir))
    }
}

/// Render a triangle mesh to an RGB PNG using a pure-Rust Z-buffer software rasterizer.
pub fn render_mesh_png<W: Write>(mesh: &Mesh, opts: RenderOptions, writer: &mut W) -> Result<()> {
    if opts.width < 32 || opts.height < 32 || opts.width > 4096 || opts.height > 4096 {
        return Err(CoreError::InvalidParameter(format!(
            "render dimensions must be between 32 and 4096, got {}x{}",
            opts.width, opts.height
        )));
    }
    if mesh.faces().is_empty() {
        return Err(CoreError::InvalidParameter(
            "cannot render an empty mesh".into(),
        ));
    }

    let w = opts.width as usize;
    let h = opts.height as usize;
    let mut fb = Framebuffer::new(w, h, [245, 247, 250]);

    match opts.view {
        CameraView::Quad => {
            let half_w = w / 2;
            let half_h = h / 2;
            let panes = [
                (
                    CameraView::Iso,
                    Viewport {
                        x0: 0,
                        y0: 0,
                        w: half_w,
                        h: half_h,
                    },
                ),
                (
                    CameraView::Front,
                    Viewport {
                        x0: half_w,
                        y0: 0,
                        w: w - half_w,
                        h: half_h,
                    },
                ),
                (
                    CameraView::Right,
                    Viewport {
                        x0: 0,
                        y0: half_h,
                        w: half_w,
                        h: h - half_h,
                    },
                ),
                (
                    CameraView::Top,
                    Viewport {
                        x0: half_w,
                        y0: half_h,
                        w: w - half_w,
                        h: h - half_h,
                    },
                ),
            ];

            for (view, vp) in panes {
                render_viewport(&mut fb, mesh, view, vp, opts.wireframe);
            }

            // Crisp 2px dividers between quad viewports.
            let divider = [205, 213, 224];
            for y in 0..h {
                fb.set_pixel(half_w.saturating_sub(1), y, divider);
                fb.set_pixel(half_w, y, divider);
            }
            for x in 0..w {
                fb.set_pixel(x, half_h.saturating_sub(1), divider);
                fb.set_pixel(x, half_h, divider);
            }
        }
        single => {
            render_viewport(
                &mut fb,
                mesh,
                single,
                Viewport {
                    x0: 0,
                    y0: 0,
                    w,
                    h,
                },
                opts.wireframe,
            );
        }
    }

    let mut encoder = png::Encoder::new(writer, opts.width, opts.height);
    encoder.set_color(png::ColorType::Rgb);
    encoder.set_depth(png::BitDepth::Eight);
    let mut png_writer = encoder
        .write_header()
        .map_err(|e| CoreError::InvalidParameter(format!("PNG header error: {e}")))?;
    png_writer
        .write_image_data(&fb.rgb)
        .map_err(|e| CoreError::InvalidParameter(format!("PNG write error: {e}")))?;
    Ok(())
}

fn render_viewport(
    fb: &mut Framebuffer,
    mesh: &Mesh,
    view: CameraView,
    vp: Viewport,
    wireframe: bool,
) {
    let (label, cam) = OrthoCamera::for_view(view);
    let bbox = match mesh.bbox() {
        Some(b) => b,
        None => return,
    };
    let center = DVec3::from_array(bbox.center());

    // Project all vertices once for this viewport (mild perspective for Hero, ortho for CAD views).
    let raw_projected: Vec<DVec3> = mesh
        .vertices()
        .iter()
        .map(|&v| cam.project(v, center))
        .collect();

    let projected: Vec<DVec3> = if view == CameraView::Hero {
        let radius = DVec3::from_array(bbox.size()).length() * 0.5;
        let cam_dist = (radius * 2.6).max(1e-3);
        raw_projected
            .into_iter()
            .map(|p| {
                let depth = (cam_dist - p.z).max(1e-3);
                let persp = cam_dist / depth;
                DVec3::new(p.x * persp, p.y * persp, p.z)
            })
            .collect()
    } else {
        raw_projected
    };

    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut min_z = f64::INFINITY;
    let mut max_z = f64::NEG_INFINITY;
    for &p in &projected {
        min_x = min_x.min(p.x);
        max_x = max_x.max(p.x);
        min_y = min_y.min(p.y);
        max_y = max_y.max(p.y);
        min_z = min_z.min(p.z);
        max_z = max_z.max(p.z);
    }

    let span_x = (max_x - min_x).max(1e-6);
    let span_y = (max_y - min_y).max(1e-6);
    let span_z = (max_z - min_z).max(1e-6);
    let mid_x = 0.5 * (min_x + max_x);
    let mid_y = 0.5 * (min_y + max_y);

    let pad = 0.82;
    let scale = ((vp.w as f64) * pad / span_x).min((vp.h as f64) * pad / span_y);
    let cx = (vp.x0 as f64) + 0.5 * (vp.w as f64);
    let cy = (vp.y0 as f64) + 0.5 * (vp.h as f64);

    let to_screen = |p: DVec3| -> (f64, f64, f64) {
        let sx = cx + (p.x - mid_x) * scale;
        let sy = cy - (p.y - mid_y) * scale;
        (sx, sy, p.z)
    };

    // Camera-space studio 3-point lighting (key top-right-front, cool fill left, ambient floor).
    let key_light = DVec3::new(0.45, 0.65, 0.62).normalize();
    let fill_light = DVec3::new(-0.7, 0.25, 0.66).normalize();
    let z_bias = span_z * 8e-3;
    let edge_color = [52, 63, 78];

    let verts = mesh.vertices();
    let face_colors = mesh.face_colors();
    let mut edge_normals: HashMap<(u32, u32), Vec<DVec3>> = if wireframe {
        HashMap::with_capacity(mesh.faces().len() * 3 / 2)
    } else {
        HashMap::new()
    };

    // Pass 1: rasterize all shaded triangles to populate the full Z-buffer.
    for (fi, &[ia, ib, ic]) in mesh.faces().iter().enumerate() {
        let va = verts[ia as usize];
        let vb = verts[ib as usize];
        let vc = verts[ic as usize];
        let world_n = match (vb - va).cross(vc - va).try_normalize() {
            Some(n) => n,
            None => continue,
        };
        if wireframe {
            for (u, v) in [(ia, ib), (ib, ic), (ic, ia)] {
                let key = if u < v { (u, v) } else { (v, u) };
                edge_normals.entry(key).or_default().push(world_n);
            }
        }
        // Transform normal to view space.
        let view_n = DVec3::new(
            world_n.dot(cam.right),
            world_n.dot(cam.up),
            world_n.dot(cam.eye_dir),
        );

        let default_front = face_colors
            .map(|cols| [cols[fi][0] as f64, cols[fi][1] as f64, cols[fi][2] as f64])
            .unwrap_or([178.0, 194.0, 214.0]);

        // Two-sided shading so open surfaces (like open lofts) remain visible,
        // slightly tinted cooler on backfaces for CAD inspection clarity.
        let (eff_n, base_rgb) = if view_n.z >= 0.0 {
            (view_n, default_front)
        } else if face_colors.is_some() {
            (-view_n, default_front)
        } else {
            (-view_n, [196.0, 178.0, 168.0])
        };

        let key = eff_n.dot(key_light).max(0.0);
        let fill = eff_n.dot(fill_light).max(0.0);
        let ambient = 0.26;
        let r = (base_rgb[0] * (ambient + 0.64 * key + 0.18 * fill)).clamp(0.0, 255.0) as u8;
        let g = (base_rgb[1] * (ambient + 0.63 * key + 0.21 * fill)).clamp(0.0, 255.0) as u8;
        let b = (base_rgb[2] * (ambient + 0.60 * key + 0.25 * fill)).clamp(0.0, 255.0) as u8;
        let color = [r, g, b];

        let p0 = to_screen(projected[ia as usize]);
        let p1 = to_screen(projected[ib as usize]);
        let p2 = to_screen(projected[ic as usize]);

        rasterize_triangle(fb, p0, p1, p2, color, vp);
    }

    // Pass 2: draw depth-tested feature/crease edges (hiding flat coplanar diagonals for clean CAD readability).
    if wireframe {
        const COPLANAR_COS_THRESHOLD: f64 = 0.992; // ~7.2 degrees
        for (&(u, v), normals) in &edge_normals {
            let is_feature = normals.len() != 2 || normals[0].dot(normals[1]) < COPLANAR_COS_THRESHOLD;
            if is_feature {
                let p0 = to_screen(projected[u as usize]);
                let p1 = to_screen(projected[v as usize]);
                fb.blit_line_depth(p0, p1, z_bias, edge_color, vp);
            }
        }
    }

    draw_label(fb, vp.x0 + 10, vp.y0 + 10, label, [45, 55, 72]);
}

fn edge_fn(ax: f64, ay: f64, bx: f64, by: f64, px: f64, py: f64) -> f64 {
    (px - ax) * (by - ay) - (py - ay) * (bx - ax)
}

fn rasterize_triangle(
    fb: &mut Framebuffer,
    p0: (f64, f64, f64),
    p1: (f64, f64, f64),
    p2: (f64, f64, f64),
    color: [u8; 3],
    vp: Viewport,
) {
    let area = edge_fn(p0.0, p0.1, p1.0, p1.1, p2.0, p2.1);
    if area.abs() <= 1e-6 {
        return;
    }

    let min_x = p0.0.min(p1.0).min(p2.0).floor().max(vp.x0 as f64) as usize;
    let max_x = p0
        .0
        .max(p1.0)
        .max(p2.0)
        .ceil()
        .min((vp.x0 + vp.w - 1) as f64) as usize;
    let min_y = p0.1.min(p1.1).min(p2.1).floor().max(vp.y0 as f64) as usize;
    let max_y = p0
        .1
        .max(p1.1)
        .max(p2.1)
        .ceil()
        .min((vp.y0 + vp.h - 1) as f64) as usize;

    let inv_area = 1.0 / area;
    let sign = if area > 0.0 { 1.0 } else { -1.0 };

    for y in min_y..=max_y {
        let py = (y as f64) + 0.5;
        for x in min_x..=max_x {
            let px = (x as f64) + 0.5;
            let w0 = edge_fn(p1.0, p1.1, p2.0, p2.1, px, py);
            let w1 = edge_fn(p2.0, p2.1, p0.0, p0.1, px, py);
            let w2 = edge_fn(p0.0, p0.1, p1.0, p1.1, px, py);

            if w0 * sign >= -1e-6 && w1 * sign >= -1e-6 && w2 * sign >= -1e-6 {
                let b0 = w0 * inv_area;
                let b1 = w1 * inv_area;
                let b2 = w2 * inv_area;
                let z = b0 * p0.2 + b1 * p1.2 + b2 * p2.2;
                fb.blit_pixel_depth(x, y, z, color);
            }
        }
    }
}

/// Draw crisp 2x-scaled 5x7 pixel-font labels for view names (`ISO`, `FRONT`, `RIGHT`, `TOP`, etc.).
fn draw_label(fb: &mut Framebuffer, x0: usize, y0: usize, text: &str, color: [u8; 3]) {
    let scale = 2usize;
    let mut cx = x0;
    for ch in text.chars() {
        let glyph = glyph_5x7(ch);
        for (row, &bits) in glyph.iter().enumerate() {
            for col in 0..5 {
                if (bits >> (4 - col)) & 1 == 1 {
                    for sy in 0..scale {
                        for sx in 0..scale {
                            fb.set_pixel(cx + col * scale + sx, y0 + row * scale + sy, color);
                        }
                    }
                }
            }
        }
        cx += 6 * scale;
    }
}

pub(crate) fn glyph_5x7(ch: char) -> [u8; 7] {
    // Other forms of the same sign, which word processors put in by themselves.
    let ch = match ch {
        '\u{2010}'..='\u{2015}' | '\u{2212}' => '-',
        '\u{2018}' | '\u{2019}' | '\u{2032}' => '\'',
        '\u{201C}' | '\u{201D}' | '\u{2033}' => '"',
        '\u{00A0}' => ' ',
        '\u{00F8}' | '\u{2300}' => 'Ø',
        c => c,
    };
    match ch {
        'A' => [0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'B' => [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E],
        'C' => [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E],
        'D' => [0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E],
        'E' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
        'F' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        'G' => [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0E],
        'H' => [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'I' => [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E],
        'J' => [0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C],
        'K' => [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11],
        'L' => [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F],
        'M' => [0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11],
        'N' => [0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11],
        'O' => [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'P' => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
        'Q' => [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D],
        'R' => [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
        'S' => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
        'T' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        'U' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'V' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04],
        'W' => [0x11, 0x11, 0x11, 0x15, 0x15, 0x15, 0x0A],
        'X' => [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11],
        'Y' => [0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04],
        'Z' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F],
        '0' => [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
        '1' => [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
        '2' => [0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F],
        '3' => [0x1F, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0E],
        '4' => [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
        '5' => [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
        '6' => [0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E],
        '7' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
        '8' => [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
        '9' => [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C],
        ':' => [0x00, 0x04, 0x04, 0x00, 0x04, 0x04, 0x00],
        '.' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C],
        '-' => [0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00],
        '+' => [0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00],
        '/' => [0x00, 0x01, 0x02, 0x04, 0x08, 0x10, 0x00],
        '(' => [0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02],
        ')' => [0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08],
        '=' => [0x00, 0x00, 0x1F, 0x00, 0x1F, 0x00, 0x00],
        '<' => [0x02, 0x04, 0x08, 0x10, 0x08, 0x04, 0x02],
        '>' => [0x08, 0x04, 0x02, 0x01, 0x02, 0x04, 0x08],
        '_' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1F],
        ',' => [0x00, 0x00, 0x00, 0x00, 0x0C, 0x04, 0x08],
        ';' => [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x04, 0x08],
        '!' => [0x04, 0x04, 0x04, 0x04, 0x04, 0x00, 0x04],
        '?' => [0x0E, 0x11, 0x01, 0x02, 0x04, 0x00, 0x04],
        '#' => [0x0A, 0x0A, 0x1F, 0x0A, 0x1F, 0x0A, 0x0A],
        '%' => [0x18, 0x19, 0x02, 0x04, 0x08, 0x13, 0x03],
        '&' => [0x0C, 0x12, 0x14, 0x08, 0x15, 0x12, 0x0D],
        '*' => [0x00, 0x04, 0x15, 0x0E, 0x15, 0x04, 0x00],
        '@' => [0x0E, 0x11, 0x17, 0x15, 0x17, 0x10, 0x0E],
        '"' => [0x0A, 0x0A, 0x0A, 0x00, 0x00, 0x00, 0x00],
        '\'' => [0x04, 0x04, 0x04, 0x00, 0x00, 0x00, 0x00],
        '\\' => [0x00, 0x10, 0x08, 0x04, 0x02, 0x01, 0x00],
        '[' => [0x0E, 0x08, 0x08, 0x08, 0x08, 0x08, 0x0E],
        ']' => [0x0E, 0x02, 0x02, 0x02, 0x02, 0x02, 0x0E],
        'Ø' => [0x01, 0x0E, 0x13, 0x15, 0x19, 0x0E, 0x10],
        '°' => [0x0C, 0x12, 0x12, 0x0C, 0x00, 0x00, 0x00],
        '±' => [0x04, 0x04, 0x1F, 0x04, 0x04, 0x00, 0x1F],
        '×' => [0x00, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x00],
        '²' => [0x0C, 0x12, 0x04, 0x08, 0x1E, 0x00, 0x00],
        '³' => [0x1C, 0x02, 0x0C, 0x02, 0x1C, 0x00, 0x00],
        ' ' => [0; 7],
        _ if ch.is_ascii() => [0; 7],
        // A letter the font lacks shows as a box, so it is seen to be there.
        _ => [0x1F, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1F],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn other_forms_of_a_sign_are_drawn_as_it() {
        for (typed, plain) in [('–', '-'), ('—', '-'), ('−', '-'), ('’', '\''), ('“', '"'), ('”', '"'), ('\u{A0}', ' '), ('⌀', 'Ø')] {
            assert_eq!(glyph_5x7(typed), glyph_5x7(plain), "{typed}");
        }
    }

    #[test]
    fn renders_valid_png_for_quad_and_iso_views() {
        let mesh = Mesh::box_centered(DVec3::ZERO, DVec3::new(2.0, 3.0, 4.0)).unwrap();

        for view in [CameraView::Quad, CameraView::Iso, CameraView::Top] {
            let mut buf = Vec::new();
            render_mesh_png(
                &mesh,
                RenderOptions {
                    width: 200,
                    height: 200,
                    view,
                    wireframe: true,
                },
                &mut buf,
            )
            .unwrap();
            // PNG magic signature
            assert_eq!(&buf[0..8], b"\x89PNG\r\n\x1a\n");
            assert!(buf.len() > 200);
        }
    }
}
