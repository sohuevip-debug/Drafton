//! Vector / raster export of a paper-space sheet snapshot: PDF (vector lines +
//! standard ASCII / CJK text), DXF R12 (LINE/TEXT entities) and PNG (raster
//! preview). All three consume the same `SheetPrims` produced by the workspace
//! so SVG, viewport, PDF and DXF stay consistent.
//!
//! No external encoder dependency: PDF is written directly, PNG uses stored
//! (uncompressed) DEFLATE blocks with CRC32/Adler32.
use std::fmt::Write as _;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum TextAnchor { Start, Center, End }

#[derive(Clone, Debug)]
pub(crate) struct PrimLine {
    pub(crate) points: Vec<[f64; 2]>,
    pub(crate) width: f64,
    pub(crate) dash: Option<[f64; 2]>,
}

#[derive(Clone, Debug)]
pub(crate) struct PrimText {
    pub(crate) position: [f64; 2],
    pub(crate) text: String,
    pub(crate) height: f64,
    pub(crate) anchor: TextAnchor,
    pub(crate) rotation_deg: f32,
}

#[derive(Clone, Debug, Default)]
pub(crate) struct SheetPrims {
    pub(crate) size_mm: [f64; 2],
    pub(crate) lines: Vec<PrimLine>,
    pub(crate) texts: Vec<PrimText>,
}

/// Conservative text width in mm for layout/review/PDF metrics.
pub(crate) fn text_width_mm(text: &str, height: f64) -> f64 {
    text.chars().map(|c| if c.is_ascii() { height * 0.62 } else { height * 1.0 }).sum()
}

fn xml_escape(text: &str) -> String {
    text.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;").replace('"', "&quot;")
}

/// SVG group for the primitives (used when composing manual annotations into
/// an existing SVG string).
pub(crate) fn prims_to_svg_group(prims: &SheetPrims, height: f64) -> String {
    let mut out = String::from(r#"<g data-manual-annotations="drafton">"#);
    for line in &prims.lines {
        if line.points.len() < 2 { continue; }
        let mut d = String::new();
        for (i, p) in line.points.iter().enumerate() {
            let _ = write!(d, "{} {:.6} {:.6} ", if i == 0 { "M" } else { "L" }, p[0], height - p[1]);
        }
        let dash = line.dash.map(|[a, b]| format!(r#" stroke-dasharray="{a} {b}""#)).unwrap_or_default();
        let _ = write!(out, r#"<path d="{}" fill="none" stroke="black" stroke-width="{}"{dash}/>"#, d.trim_end(), line.width);
    }
    for text in &prims.texts {
        let x = text.position[0];
        let y = height - text.position[1];
        let anchor = match text.anchor { TextAnchor::Start => "start", TextAnchor::Center => "middle", TextAnchor::End => "end" };
        let rotate = if text.rotation_deg.abs() > 0.01 { format!(r#" transform="rotate({} {x:.6} {y:.6})""#, text.rotation_deg) } else { String::new() };
        let _ = write!(out, r#"<text x="{x:.6}" y="{y:.6}" text-anchor="{anchor}" dominant-baseline="central" font-size="{}" font-family="sans-serif"{rotate}>{}</text>"#, text.height, xml_escape(&text.text));
    }
    out.push_str("</g>");
    out
}

fn dxf_text(text: &str) -> String {
    let mut out = String::new();
    for c in text.chars() {
        if c.is_ascii() {
            out.push(c);
        } else {
            let code = c as u32;
            if code <= 0xFFFF { let _ = write!(out, "\\U+{code:04X}"); } else { out.push('?'); }
        }
    }
    out
}

/// ASCII DXF R12 with one LINE/TEXT per primitive (paper millimetres, Y up).
pub(crate) fn to_dxf(prims: &SheetPrims) -> String {
    let mut out = String::with_capacity(prims.lines.len() * 120 + prims.texts.len() * 120 + 512);
    out.push_str("0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n");
    out.push_str("0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLAYER\n70\n2\n");
    out.push_str("0\nLAYER\n2\n0\n70\n0\n62\n7\n6\nCONTINUOUS\n");
    out.push_str("0\nLAYER\n2\nDASHED\n70\n0\n62\n8\n6\nDASHED\n0\nENDTAB\n0\nENDSEC\n");
    out.push_str("0\nSECTION\n2\nENTITIES\n");
    for line in &prims.lines {
        let layer = if line.dash.is_some() { "DASHED" } else { "0" };
        for pair in line.points.windows(2) {
            let [a, b] = [pair[0], pair[1]];
            let _ = write!(out, "0\nLINE\n8\n{layer}\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n11\n{:.6}\n21\n{:.6}\n31\n0.0\n", a[0], a[1], b[0], b[1]);
        }
    }
    for text in &prims.texts {
        if text.text.trim().is_empty() { continue; }
        let (justify, ax) = match text.anchor {
            TextAnchor::Start => (0, text.position[0]),
            TextAnchor::Center => (1, text.position[0]),
            TextAnchor::End => (2, text.position[0]),
        };
        let _ = write!(out, "0\nTEXT\n8\n0\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n40\n{:.4}\n1\n{}\n50\n{:.4}\n72\n{justify}\n73\n2\n11\n{ax:.6}\n21\n{:.6}\n31\n0.0\n",
            text.position[0], text.position[1], text.height, dxf_text(&text.text), -text.rotation_deg, text.position[1]);
    }
    out.push_str("0\nENDSEC\n0\nEOF\n");
    out
}

const PT_PER_MM: f64 = 72.0 / 25.4;

fn pdf_escape_ascii(text: &str) -> String {
    let mut out = String::new();
    for c in text.chars() {
        match c {
            '(' | ')' | '\\' => { out.push('\\'); out.push(c); }
            c if (c as u32) < 128 => out.push(c),
            _ => out.push('?'),
        }
    }
    out
}

fn pdf_utf16_hex(text: &str) -> String {
    let mut out = String::from("<");
    for unit in text.encode_utf16() { let _ = write!(out, "{unit:04X}"); }
    out.push('>');
    out
}

/// Single-page vector PDF (mm → pt). ASCII text uses Helvetica; text that
/// contains CJK characters uses the standard Adobe CJK font STSong-Light
/// (UniGB-UCS2-H) so Chinese title-block fields stay selectable text.
pub(crate) fn to_pdf(prims: &SheetPrims) -> Vec<u8> {
    let [w_mm, h_mm] = prims.size_mm;
    let w = w_mm * PT_PER_MM;
    let h = h_mm * PT_PER_MM;
    let mut content = String::from("1 J 1 j\n");
    let mut current_width = -1.0_f64;
    let mut current_dash = String::new();
    for line in &prims.lines {
        if line.points.len() < 2 { continue; }
        let width = line.width.max(0.05) * PT_PER_MM;
        if (width - current_width).abs() > 1e-6 {
            let _ = write!(content, "{width:.3} w\n");
            current_width = width;
        }
        let dash = match line.dash {
            Some([d, g]) => format!("[{:.3} {:.3}] 0 d", d * PT_PER_MM, g * PT_PER_MM),
            None => "[] 0 d".to_string(),
        };
        if dash != current_dash { content.push_str(&dash); content.push('\n'); current_dash = dash; }
        let _ = write!(content, "{:.3} {:.3} m\n", line.points[0][0] * PT_PER_MM, line.points[0][1] * PT_PER_MM);
        for p in &line.points[1..] {
            let _ = write!(content, "{:.3} {:.3} l\n", p[0] * PT_PER_MM, p[1] * PT_PER_MM);
        }
        content.push_str("S\n");
    }
    for text in &prims.texts {
        if text.text.trim().is_empty() { continue; }
        let size = text.height.max(0.5) * PT_PER_MM;
        let width = text_width_mm(&text.text, text.height) * PT_PER_MM;
        let shift = match text.anchor { TextAnchor::Start => 0.0, TextAnchor::Center => -width * 0.5, TextAnchor::End => -width };
        let angle = (-text.rotation_deg as f64).to_radians();
        let (sin, cos) = angle.sin_cos();
        let x = text.position[0] * PT_PER_MM + shift * cos;
        let y = text.position[1] * PT_PER_MM + shift * sin;
        let cjk = text.text.chars().any(|c| !c.is_ascii());
        let (font, payload) = if cjk { ("/F2", pdf_utf16_hex(&text.text)) } else { ("/F1", format!("({})", pdf_escape_ascii(&text.text))) };
        let _ = write!(content, "BT {font} {size:.3} Tf {cos:.5} {sin:.5} {:.5} {cos:.5} {x:.3} {y:.3} Tm {payload} Tj ET\n", -sin);
    }
    let objects: Vec<Vec<u8>> = vec![
        b"<< /Type /Catalog /Pages 2 0 R >>".to_vec(),
        b"<< /Type /Pages /Kids [3 0 R] /Count 1 >>".to_vec(),
        format!("<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {w:.3} {h:.3}] /Resources << /Font << /F1 5 0 R /F2 6 0 R >> >> /Contents 4 0 R >>").into_bytes(),
        {
            let mut stream = format!("<< /Length {} >>\nstream\n", content.len()).into_bytes();
            stream.extend_from_slice(content.as_bytes());
            stream.extend_from_slice(b"endstream");
            stream
        },
        b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica /Encoding /WinAnsiEncoding >>".to_vec(),
        b"<< /Type /Font /Subtype /Type0 /BaseFont /STSong-Light /Encoding /UniGB-UCS2-H /DescendantFonts [7 0 R] >>".to_vec(),
        b"<< /Type /Font /Subtype /CIDFontType0 /BaseFont /STSong-Light /CIDSystemInfo << /Registry (Adobe) /Ordering (GB1) /Supplement 4 >> /DW 1000 >>".to_vec(),
    ];
    let mut pdf: Vec<u8> = b"%PDF-1.4\n%\xE2\xE3\xCF\xD3\n".to_vec();
    let mut offsets = Vec::with_capacity(objects.len());
    for (i, object) in objects.iter().enumerate() {
        offsets.push(pdf.len());
        pdf.extend_from_slice(format!("{} 0 obj\n", i + 1).as_bytes());
        pdf.extend_from_slice(object);
        pdf.extend_from_slice(b"\nendobj\n");
    }
    let xref = pdf.len();
    pdf.extend_from_slice(format!("xref\n0 {}\n", objects.len() + 1).as_bytes());
    pdf.extend_from_slice(b"0000000000 65535 f \n");
    for offset in &offsets { pdf.extend_from_slice(format!("{offset:010} 00000 n \n").as_bytes()); }
    pdf.extend_from_slice(format!("trailer\n<< /Size {} /Root 1 0 R >>\nstartxref\n{xref}\n%%EOF\n", objects.len() + 1).as_bytes());
    pdf
}

fn crc32(data: &[u8]) -> u32 {
    let mut table = [0u32; 256];
    for (n, slot) in table.iter_mut().enumerate() {
        let mut c = n as u32;
        for _ in 0..8 { c = if c & 1 != 0 { 0xEDB8_8320 ^ (c >> 1) } else { c >> 1 }; }
        *slot = c;
    }
    let mut crc = 0xFFFF_FFFFu32;
    for &byte in data { crc = table[((crc ^ byte as u32) & 0xFF) as usize] ^ (crc >> 8); }
    crc ^ 0xFFFF_FFFF
}

fn adler32(data: &[u8]) -> u32 {
    let (mut a, mut b) = (1u32, 0u32);
    for &byte in data { a = (a + byte as u32) % 65521; b = (b + a) % 65521; }
    (b << 16) | a
}

fn png_chunk(out: &mut Vec<u8>, kind: &[u8; 4], data: &[u8]) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    out.extend_from_slice(kind);
    out.extend_from_slice(data);
    let mut crc_input = Vec::with_capacity(4 + data.len());
    crc_input.extend_from_slice(kind);
    crc_input.extend_from_slice(data);
    out.extend_from_slice(&crc32(&crc_input).to_be_bytes());
}

/// Zlib stream using stored (uncompressed) DEFLATE blocks.
fn zlib_store(raw: &[u8]) -> Vec<u8> {
    let mut out = vec![0x78, 0x01];
    let mut chunks = raw.chunks(65535).peekable();
    if raw.is_empty() { out.extend_from_slice(&[0x01, 0x00, 0x00, 0xFF, 0xFF]); }
    while let Some(chunk) = chunks.next() {
        let final_block = chunks.peek().is_none();
        out.push(if final_block { 0x01 } else { 0x00 });
        let len = chunk.len() as u16;
        out.extend_from_slice(&len.to_le_bytes());
        out.extend_from_slice(&(!len).to_le_bytes());
        out.extend_from_slice(chunk);
    }
    out.extend_from_slice(&adler32(raw).to_be_bytes());
    out
}

fn glyph(c: char) -> Option<[u8; 5]> {
    // 3x5 bitmap, each row uses bits 2..0 (MSB left).
    let rows = match c.to_ascii_uppercase() {
        '0' => [7, 5, 5, 5, 7], '1' => [2, 6, 2, 2, 7], '2' => [7, 1, 7, 4, 7], '3' => [7, 1, 7, 1, 7],
        '4' => [5, 5, 7, 1, 1], '5' => [7, 4, 7, 1, 7], '6' => [7, 4, 7, 5, 7], '7' => [7, 1, 1, 1, 1],
        '8' => [7, 5, 7, 5, 7], '9' => [7, 5, 7, 1, 7],
        'A' => [7, 5, 7, 5, 5], 'B' => [6, 5, 6, 5, 6], 'C' => [7, 4, 4, 4, 7], 'D' => [6, 5, 5, 5, 6],
        'E' => [7, 4, 7, 4, 7], 'F' => [7, 4, 7, 4, 4], 'G' => [7, 4, 5, 5, 7], 'H' => [5, 5, 7, 5, 5],
        'I' => [7, 2, 2, 2, 7], 'J' => [1, 1, 1, 5, 7], 'K' => [5, 5, 6, 5, 5], 'L' => [4, 4, 4, 4, 7],
        'M' => [5, 7, 7, 5, 5], 'N' => [5, 7, 7, 7, 5], 'O' => [7, 5, 5, 5, 7], 'P' => [7, 5, 7, 4, 4],
        'Q' => [7, 5, 5, 7, 1], 'R' => [7, 5, 6, 5, 5], 'S' => [7, 4, 7, 1, 7], 'T' => [7, 2, 2, 2, 2],
        'U' => [5, 5, 5, 5, 7], 'V' => [5, 5, 5, 5, 2], 'W' => [5, 5, 7, 7, 5], 'X' => [5, 5, 2, 5, 5],
        'Y' => [5, 5, 2, 2, 2], 'Z' => [7, 1, 2, 4, 7],
        '.' => [0, 0, 0, 0, 2], ',' => [0, 0, 0, 2, 4], ':' => [0, 2, 0, 2, 0], '-' => [0, 0, 7, 0, 0],
        '+' => [0, 2, 7, 2, 0], '/' => [1, 1, 2, 4, 4], '(' => [1, 2, 2, 2, 1], ')' => [4, 2, 2, 2, 4],
        '=' => [0, 7, 0, 7, 0], '%' => [5, 1, 2, 4, 5], '*' => [5, 2, 7, 2, 5], '!' => [2, 2, 2, 0, 2],
        ' ' => [0, 0, 0, 0, 0],
        _ => return None,
    };
    Some([rows[0], rows[1], rows[2], rows[3], rows[4]])
}

struct Raster {
    w: usize,
    h: usize,
    px: Vec<u8>, // RGB
    ppm: f64,
    height_mm: f64,
}

impl Raster {
    fn darken(&mut self, x: i64, y: i64, coverage: f32) {
        if x < 0 || y < 0 || x >= self.w as i64 || y >= self.h as i64 { return; }
        let idx = (y as usize * self.w + x as usize) * 3;
        let value = (255.0 * (1.0 - coverage.clamp(0.0, 1.0))).round() as u8;
        for k in 0..3 { if value < self.px[idx + k] { self.px[idx + k] = value; } }
    }
    fn set(&mut self, x: i64, y: i64) { self.darken(x, y, 1.0); }
    fn line(&mut self, a: [f64; 2], b: [f64; 2], width_mm: f64, dash: Option<[f64; 2]>) {
        let to_px = |p: [f64; 2]| [p[0] * self.ppm, (self.height_mm - p[1]) * self.ppm];
        let (a, b) = (to_px(a), to_px(b));
        let half = (width_mm * self.ppm * 0.5).max(0.45);
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let len = dx.hypot(dy);
        if !len.is_finite() || len <= 1e-9 { return; }
        let spans: Vec<(f64, f64)> = match dash {
            Some([d, g]) if d > 0. && g >= 0. => {
                let period = (d + g) * self.ppm;
                let mut spans = Vec::new();
                let mut t = 0.0;
                while t < len {
                    let end = (t + d * self.ppm).min(len);
                    spans.push((t / len, end / len));
                    if period <= 0. { break; }
                    t += period;
                }
                spans
            }
            _ => vec![(0.0, 1.0)],
        };
        for (t0, t1) in spans {
            let (p0, p1) = ([a[0] + dx * t0, a[1] + dy * t0], [a[0] + dx * t1, a[1] + dy * t1]);
            let min_x = (p0[0].min(p1[0]) - half - 1.0).floor() as i64;
            let max_x = (p0[0].max(p1[0]) + half + 1.0).ceil() as i64;
            let min_y = (p0[1].min(p1[1]) - half - 1.0).floor() as i64;
            let max_y = (p0[1].max(p1[1]) + half + 1.0).ceil() as i64;
            let sx = p1[0] - p0[0];
            let sy = p1[1] - p0[1];
            let den = sx * sx + sy * sy;
            if max_x - min_x > 20000 || max_y - min_y > 20000 { continue; }
            for py in min_y..=max_y {
                for px in min_x..=max_x {
                    let qx = px as f64 + 0.5 - p0[0];
                    let qy = py as f64 + 0.5 - p0[1];
                    let t = if den > 1e-12 { ((qx * sx + qy * sy) / den).clamp(0.0, 1.0) } else { 0.0 };
                    let dist = (qx - sx * t).hypot(qy - sy * t);
                    let coverage = (half + 0.5 - dist).clamp(0.0, 1.0) as f32;
                    if coverage > 0.0 { self.darken(px, py, coverage); }
                }
            }
        }
    }
    fn text(&mut self, text: &PrimText) {
        let height_px = (text.height * self.ppm).max(5.0);
        let scale = (height_px / 5.0).round().max(1.0);
        let glyph_w = 3.0 * scale;
        let advance = 4.0 * scale;
        let width = advance * text.text.chars().count() as f64;
        let origin_x = match text.anchor {
            TextAnchor::Start => 0.0,
            TextAnchor::Center => -width * 0.5,
            TextAnchor::End => -width,
        };
        let angle = (text.rotation_deg as f64).to_radians();
        let (sin, cos) = angle.sin_cos();
        let cx = text.position[0] * self.ppm;
        let cy = (self.height_mm - text.position[1]) * self.ppm;
        for (index, ch) in text.text.chars().enumerate() {
            let gx = origin_x + index as f64 * advance;
            let rows = glyph(ch).unwrap_or([7, 5, 5, 5, 7]); // unknown (CJK) glyph: hollow box
            for (row, bits) in rows.iter().enumerate() {
                for col in 0..3u8 {
                    if bits & (1 << (2 - col)) == 0 { continue; }
                    for dy in 0..scale as i64 {
                        for dx in 0..scale as i64 {
                            let lx = gx + col as f64 * scale + dx as f64;
                            let ly = -2.5 * scale + row as f64 * scale + dy as f64;
                            let px = cx + lx * cos - ly * sin;
                            let py = cy + lx * sin + ly * cos;
                            self.set(px.floor() as i64, py.floor() as i64);
                        }
                    }
                }
            }
        }
        let _ = glyph_w;
    }
}

/// Raster preview PNG. Text is drawn with a compact built-in 3×5 font
/// (non-ASCII characters appear as hollow boxes); use SVG/PDF for exact type.
pub(crate) fn to_png(prims: &SheetPrims, dpi: f64) -> Vec<u8> {
    let dpi = if dpi.is_finite() { dpi.clamp(48.0, 600.0) } else { 150.0 };
    let ppm = dpi / 25.4;
    let [w_mm, h_mm] = prims.size_mm;
    let w = ((w_mm * ppm).round() as usize).clamp(16, 9000);
    let h = ((h_mm * ppm).round() as usize).clamp(16, 9000);
    let mut raster = Raster { w, h, px: vec![255; w * h * 3], ppm, height_mm: h_mm };
    for line in &prims.lines {
        for pair in line.points.windows(2) { raster.line(pair[0], pair[1], line.width, line.dash); }
    }
    for text in &prims.texts { raster.text(text); }
    let mut raw = Vec::with_capacity(h * (1 + w * 3));
    for row in raster.px.chunks(w * 3) {
        raw.push(0u8);
        raw.extend_from_slice(row);
    }
    let mut out: Vec<u8> = vec![137, 80, 78, 71, 13, 10, 26, 10];
    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&(w as u32).to_be_bytes());
    ihdr.extend_from_slice(&(h as u32).to_be_bytes());
    ihdr.extend_from_slice(&[8, 2, 0, 0, 0]);
    png_chunk(&mut out, b"IHDR", &ihdr);
    png_chunk(&mut out, b"IDAT", &zlib_store(&raw));
    png_chunk(&mut out, b"IEND", &[]);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> SheetPrims {
        SheetPrims {
            size_mm: [297., 210.],
            lines: vec![
                PrimLine { points: vec![[10., 10.], [100., 10.], [100., 60.]], width: 0.5, dash: None },
                PrimLine { points: vec![[20., 20.], [80., 20.]], width: 0.25, dash: Some([3., 1.5]) },
            ],
            texts: vec![
                PrimText { position: [50., 40.], text: "⌀20 H7".into(), height: 3.5, anchor: TextAnchor::Center, rotation_deg: 0. },
                PrimText { position: [30., 50.], text: "标题栏 材料 45 钢".into(), height: 3.5, anchor: TextAnchor::Start, rotation_deg: 0. },
                PrimText { position: [12., 30.], text: "61.5".into(), height: 3.5, anchor: TextAnchor::Center, rotation_deg: -90. },
            ],
        }
    }

    #[test]
    fn dxf_contains_lines_and_text_entities() {
        let dxf = to_dxf(&sample());
        assert!(dxf.starts_with("0\nSECTION\n2\nHEADER"));
        assert!(dxf.contains("AC1009"));
        assert_eq!(dxf.matches("0\nLINE\n").count(), 3);
        assert_eq!(dxf.matches("0\nTEXT\n").count(), 3);
        assert!(dxf.contains("\\U+6807\\U+9898\\U+680F"), "CJK must be unicode-escaped");
        assert!(dxf.trim_end().ends_with("0\nEOF"));
    }

    #[test]
    fn pdf_has_valid_header_page_and_xref() {
        let pdf = to_pdf(&sample());
        assert!(pdf.starts_with(b"%PDF-1.4"));
        let text = String::from_utf8_lossy(&pdf);
        assert!(text.contains("/MediaBox [0 0 841.890 595.276]"));
        assert!(text.contains("/BaseFont /STSong-Light"));
        assert!(text.contains("stream\n1 J 1 j"));
        assert!(text.contains("[] 0 d"));
        assert!(text.contains("[8.504 4.252] 0 d"));
        assert!(text.contains("%%EOF"));
        // startxref must point at the xref keyword (byte offsets, not the lossy string).
        let marker = b"startxref\n";
        let pos = pdf.windows(marker.len()).rposition(|w| w == marker).unwrap();
        let tail = std::str::from_utf8(&pdf[pos + marker.len()..]).unwrap();
        let start: usize = tail.lines().next().unwrap().trim().parse().unwrap();
        assert!(pdf[start..].starts_with(b"xref"));
        assert!(text.contains("0000000000 65535 f "));
    }

    #[test]
    fn png_has_signature_ihdr_and_stored_deflate() {
        let png = to_png(&sample(), 96.0);
        assert_eq!(&png[..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
        let w = u32::from_be_bytes(png[16..20].try_into().unwrap());
        let h = u32::from_be_bytes(png[20..24].try_into().unwrap());
        assert_eq!((w, h), ((297.0_f64 / 25.4 * 96.0).round() as u32, (210.0_f64 / 25.4 * 96.0).round() as u32));
        assert!(png.windows(4).any(|w| w == b"IEND"));
        // zlib header inside IDAT
        let idat = png.windows(4).position(|w| w == b"IDAT").unwrap();
        assert_eq!(&png[idat + 4..idat + 6], &[0x78u8, 0x01]);
    }

    #[test]
    fn text_metrics_are_positive_and_scale_with_height() {
        let small = text_width_mm("61.5", 3.5);
        let big = text_width_mm("61.5", 7.0);
        assert!((big - small * 2.0).abs() < 1e-9);
        assert!(text_width_mm("一般公差", 3.5) > small);
    }
}
