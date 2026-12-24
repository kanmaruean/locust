use super::*;
use crate::drawing::text::text_size;

/// The texts of a symbol on its own, at 1:1: middle, half size and what they say.
fn words(i: &Insert) -> Vec<(DVec2, DVec2, String)> {
    let d = Drawing::carrying(i.clone(), symbol_layer("0"));
    let flat = d.flat();
    let texts = flat.entities.iter().filter_map(|e| {
        let Shape::Text { text, angle, .. } = &e.shape else { return None };
        assert_eq!(*angle, 0.0, "upright");
        let (lo, hi) = e.shape.bounds(1.0).unwrap();
        Some((0.5 * (lo + hi), 0.5 * (hi - lo), text.clone()))
    });
    texts.collect()
}

fn circles(i: &Insert) -> Vec<(DVec2, f64)> {
    let of = |s: &Shape| if let Shape::Circle { center, radius } = s { Some((*center, *radius)) } else { None };
    i.block.drawing.entities.iter().filter_map(|e| of(&e.shape)).collect()
}

fn fills(i: &Insert) -> Vec<Vec<DVec2>> {
    let filled = i.block.drawing.entities.iter().filter(|e| matches!(e.shape, Shape::Fill(_)));
    filled.map(|e| e.shape.outlines(1e-3).remove(0).0).collect()
}

fn mark<'a>(number: &'a str, sheet: &'a str, angle_deg: f64) -> Pointer<'a> {
    Pointer { number, sheet, angle_deg }
}

#[test]
fn numbers_fit_their_circles() {
    for (number, sheet) in [("1", ""), ("01", "AV-07"), ("12", "AV 107"), ("A10", "ELV-107"), ("100", "A-101-B2")] {
        let texts = words(&elevation_symbol(&[mark(number, sheet, 90.0)], 6.0, MarkSizes::default(), Letters::default()).unwrap());
        assert_eq!(texts.len(), if sheet.is_empty() { 1 } else { 2 });
        for (middle, half, text) in texts {
            assert!((middle.abs() + half).length() < 6.0 - 0.2, "{text} sticks out");
            // Clear of the line across, the number over the sheet.
            assert!(sheet.is_empty() || middle.y.abs() - half.y > 0.5, "{text} touches the line");
            assert!(sheet.is_empty() || (middle.y > 0.0) == (text == number));
            assert!(half.y > 0.6, "{text} is {} high", 2.0 * half.y);
        }
    }
}

#[test]
fn marks_lie_on_a_triangle_that_points_the_way_they_look() {
    for deg in [0.0, 90.0, 180.0, 270.0, 37.5] {
        let fill = fills(&elevation_symbol(&[mark("1", "A-1", deg)], 6.0, MarkSizes::default(), Letters::default()).unwrap()).remove(0);
        let way = DVec2::from_angle(f64::to_radians(deg));
        assert!(fill.iter().any(|p| p.distance(way * 6.0 * 2f64.sqrt()) < 1e-9), "{deg}: its tip");
        // Nothing of it is under the circle, or behind its middle.
        assert!(fill.iter().all(|p| p.length() > 6.0 - 2e-3 && p.dot(way) > -1e-9), "{deg}");
        let wide = fill.iter().map(|p| p.dot(way.perp())).fold(0.0, f64::max);
        assert!(wide > 7.0 && wide < 9.0, "a bit wider than the circle: {wide}");
    }
}

#[test]
fn a_mark_can_point_at_two_elevations() {
    // Two ways, and where the first circle goes.
    for (a, b, first) in [
        (90.0, 270.0, (0.0, 6.0)),
        (90.0, 0.0, (0.0, 8.48528)),
        (90.0, 90.0, (-8.48528, 0.0)),
        (0.0, 0.0, (0.0, 8.48528)),
        (85.0, 95.0, (8.48528, 0.0)),
    ] {
        let symbol = elevation_symbol(&[mark("1", "A-1", a), mark("2", "A-2", b)], 6.0, MarkSizes::default(), Letters::default()).unwrap();
        let c = circles(&symbol);
        assert!(c[0].0.distance(first.into()) < 1e-4, "{a} {b}: {}", c[0].0);
        assert!(c[0].0.distance(c[1].0) > 12.0 - 1e-9, "circles don't overlap");
        for (i, f) in fills(&symbol).iter().enumerate() {
            assert!(f.iter().all(|p| p.distance(c[1 - i].0) > 6.0 - 1e-6), "{a} {b}: a triangle lies on the other circle");
        }
        let tags: Vec<&str> = symbol.block.attributes.iter().map(|a| a.tag.as_str()).collect();
        assert_eq!(tags, ["NUMBER", "SHEET", "NUMBER2", "SHEET2"]);
        assert_eq!(words(&symbol).iter().map(|w| w.2.as_str()).collect::<Vec<_>>(), ["1", "A-1", "2", "A-2"]);
    }
    let four = [0.0, 90.0, 180.0, 270.0].map(|a| mark("1", "", a));
    assert_eq!(circles(&elevation_symbol(&four, 6.0, MarkSizes::default(), Letters::default()).unwrap()).len(), 4);
    let close = [0.0, 10.0, 20.0].map(|a| mark("1", "", a));
    let err = elevation_symbol(&close, 6.0, MarkSizes::default(), Letters::default()).unwrap_err().to_string();
    assert!(err.contains("at least 60 degrees apart"), "{err}");
    assert!(elevation_symbol(&[], 6.0, MarkSizes::default(), Letters::default()).is_err());
}

#[test]
fn titles_have_a_line_as_long_as_they_need() {
    let long = |i: &Insert| -> f64 {
        let of = |s: &Shape| if let Shape::Line(a, b) = s { Some((*a, *b)) } else { None };
        let lines = i.block.drawing.entities.iter().filter_map(|e| of(&e.shape));
        let (from, to) = lines.max_by(|a, b| a.1.x.total_cmp(&b.1.x)).unwrap();
        // It starts at the circle, level with its middle.
        assert_eq!((from, to.y), (DVec2::X * 13.0, 0.0));
        to.x - from.x
    };
    let title = |t: &str, scale: &str| title_symbol("1", "A-1", t, scale, &TitleSizes::of(4.0), Letters::default()).unwrap();
    for t in ["PLAN", "KEY PLAN", "GROUND FLOOR PLAN", "GROUND FLOOR PLAN OF THE EAST WING"] {
        let symbol = title(t, "SCALE 1:50");
        let line = long(&symbol);
        for (middle, half, text) in &words(&symbol)[2..] {
            assert!(middle.x + half.x <= 13.0 + line && middle.x - half.x > 13.0, "{text} runs off its line");
        }
        let widest = (text_size(t).x * 4.0).max(text_size("SCALE 1:50").x * 2.5);
        assert!(line < widest + 10.0, "{t}: {line} for {widest}");
        let tags: Vec<&str> = symbol.block.attributes.iter().map(|a| a.tag.as_str()).collect();
        assert_eq!(tags, ["NUMBER", "SHEET", "TITLE", "SCALE"]);
    }
    assert!(long(&title("A", "SCALE 1:50 ON THE FULL SHEET")) > long(&title("A", "NTS")));
    // Titles of about one length share a block, and those of another don't take its name.
    assert_eq!(title("EAST HALL", "").block, title("WEST HALL", "").block);
    assert_ne!(title("PLAN", "").block.name, title("GROUND FLOOR PLAN", "").block.name);

    for (raw, reads) in [("1:50", "SCALE 1:50"), ("50", "SCALE 1:50"), (" NTS ", "NTS"), ("SCALE: 1:60", "SCALE: 1:60"), ("", "")] {
        assert_eq!(scale_text(raw), reads);
    }
}

#[test]
fn symbols_keep_their_size_on_paper() {
    for scale in [1.0, 50.0, 200.0] {
        let mut d = Drawing { plot_scale: scale, ..Drawing::default() };
        let symbol = elevation_symbol(&[mark("1", "", 90.0)], 6.0, MarkSizes::default(), Letters::default()).unwrap();
        d.add_symbol(symbol, DVec2::new(1000.0, 500.0), &symbol_layer("SYMBOLS"));
        let of = |s: &Shape| if let Shape::Circle { center, radius } = s { Some((*center, *radius)) } else { None };
        let circle = d.flat().entities.iter().find_map(|e| of(&e.shape));
        assert_eq!(circle, Some((DVec2::new(1000.0, 500.0), 6.0 * scale)));
    }
}

#[test]
fn section_marks_end_the_cutting_line_outside_it() {
    let mut d = Drawing { plot_scale: 100.0, ..Drawing::default() };
    let (from, to) = (DVec2::ZERO, DVec2::new(5000.0, 0.0));
    let mark = SectionMark { from, to, look: None, number: "A", sheet: "A-2", radius: 6.0, sizes: MarkSizes::default(), letters: Letters::default() };
    let layer = symbol_layer("SYMBOLS");
    d.add_section_mark(&mark, &layer).unwrap();
    d.add_section_mark(&SectionMark { look: Some(DVec2::new(3.0, -1.0)), ..mark.clone() }, &layer).unwrap();
    let flat = d.flat();
    let on = |f: fn(&Shape) -> Option<DVec2>| flat.entities.iter().filter_map(|e| f(&e.shape)).collect::<Vec<_>>();
    let centers = on(|s| if let Shape::Circle { center, .. } = s { Some(*center) } else { None });
    assert_eq!(centers.len(), 4);
    for (c, want) in centers.iter().zip([(-600.0, 0.0), (5600.0, 0.0), (-600.0, 0.0), (5600.0, 0.0)]) {
        assert!(c.distance(want.into()) < 1e-6, "{c}");
    }
    // The first looks to the left of its way, up; the second the way it is told, down.
    let tips = on(|s| {
        let Shape::Fill(f) = s else { return None };
        f.loops[0].vertices.iter().map(|v| v.0).max_by(|a, b| a.y.abs().total_cmp(&b.y.abs()))
    });
    assert_eq!(tips.iter().map(|t| t.y > 0.0).collect::<Vec<_>>(), [true, true, false, false]);
    for (look, to, says) in [(Some(DVec2::X), to, "along the cutting line"), (None, from, "apart on the drawing")] {
        let err = d.add_section_mark(&SectionMark { look, to, ..mark.clone() }, &layer).unwrap_err().to_string();
        assert!(err.contains(says), "{err}");
    }
}

#[test]
fn a_symbol_goes_under_the_middle_of_a_drawing() {
    let mut d = Drawing { plot_scale: 50.0, ..Drawing::default() };
    let l = d.layer(symbol_layer("WALLS"));
    d.push(l, Shape::Line(DVec2::new(1000.0, 200.0), DVec2::new(9000.0, 5000.0)));
    let title = title_symbol("1", "", "PLAN", "1:50", &TitleSizes::of(4.0), Letters::default()).unwrap();
    let at = d.below_for(&title);
    d.add_symbol(title, at, &symbol_layer("SYMBOLS"));
    let Shape::Insert(i) = &d.entities[1].shape else { unreachable!() };
    let (lo, hi) = i.bounds(50.0).unwrap();
    assert!((0.5 * (lo.x + hi.x) - 5000.0).abs() < 1e-6 && (200.0 - hi.y - 400.0).abs() < 1e-6, "{lo} {hi}");
}
