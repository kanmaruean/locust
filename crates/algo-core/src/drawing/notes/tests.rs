use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};

use super::*;
use crate::drawing::{Drawing, Entity, Layout, Paper, Viewport, write_dxf};
use crate::random::Rng;

fn note(tips: &[(f64, f64)], from: (f64, f64), out: (f64, f64)) -> Note {
    Note {
        tips: tips.iter().map(|&t| DVec2::from(t)).collect(),
        via: vec![],
        from: from.into(),
        out: out.into(),
        leftward: false,
        flush_left: false,
        landing: 2.0,
        lean: 0.0,
        end: LeaderEnd::Arrow,
        arrow: 2.0,
        meets: LeaderMeets::FirstLine,
        gap: None,
        ink: Ink::ByLayer,
        lineweight: None,
        height: 2.0,
        text: "SPEAKER\nON WALL".into(),
        given: None,
    }
}

fn leader(n: &Note) -> Vec<(f64, f64)> {
    n.laid_out(1.0, Letters::default()).leaders[0].iter().map(|p| ((p.x * 1e6).round() / 1e6, (p.y * 1e6).round() / 1e6)).collect()
}

fn spec(points: &[(f64, f64)], place: NotePlace) -> NotesSpec {
    NotesSpec {
        points: points.iter().map(|&(x, y)| DVec3::new(x, y, 0.0)).collect(),
        texts: vec!["NOTE".into()],
        bare: false,
        counts: vec![],
        via: vec![],
        place,
        leftward: None,
        flush_left: false,
        lean_deg: 0.0,
        end: LeaderEnd::Arrow,
        arrow: 0.0,
        meets: LeaderMeets::FirstLine,
        gap: None,
        landing: None,
        ink: Ink::ByLayer,
        lineweight: None,
        width: 0.0,
        height: 2.5,
        letters: Letters::default(),
    }
}

fn notes(d: &Drawing) -> Vec<Note> {
    d.entities.iter().filter_map(|e| if let Shape::Note(n) = &e.shape { Some((**n).clone()) } else { None }).collect()
}

#[test]
fn leaders_run_level_from_the_text_and_then_to_the_tip() {
    let n = note(&[(0.0, 0.0)], (0.0, 0.0), (30.0, 10.0));
    assert_eq!(leader(&n), [(0.0, 0.0), (28.0, 10.0), (30.0, 10.0)], "straight, then level for a letter's height");
    let n = Note { lean: FRAC_PI_4, ..n };
    assert_eq!(leader(&n), [(0.0, 0.0), (10.0, 10.0), (30.0, 10.0)]);
    let square = Note { lean: FRAC_PI_2, ..n.clone() };
    assert_eq!(leader(&square), [(0.0, 0.0), (0.0, 10.0), (30.0, 10.0)], "straight down on the point");
    // No room for the angle: as steep as the level part before the text asks for.
    assert_eq!(leader(&Note { out: DVec2::new(5.0, 10.0), ..n.clone() }), [(0.0, 0.0), (3.0, 10.0), (5.0, 10.0)]);
    // Level with its point there is nothing to bend; almost so, an arrow still gets twice its length.
    assert_eq!(leader(&Note { out: DVec2::new(30.0, 0.0), ..square.clone() }), [(0.0, 0.0), (30.0, 0.0)]);
    let low = leader(&Note { out: DVec2::new(30.0, 1.0), ..square.clone() });
    assert!((DVec2::from(low[1]).length() - 4.0).abs() < 1e-5 && low[1].1 == 1.0, "{low:?}");
    assert_eq!(leader(&Note { out: DVec2::new(30.0, 1.0), end: LeaderEnd::Plain, ..square })[1], (0.0, 1.0));
    let left = Note { out: DVec2::new(-30.0, 10.0), leftward: true, ..n.clone() };
    assert_eq!(leader(&left), [(0.0, 0.0), (-10.0, 10.0), (-30.0, 10.0)]);
    let through = Note { via: vec![DVec2::new(4.0, -6.0)], ..n.clone() };
    assert_eq!(leader(&through), [(0.0, 0.0), (4.0, -6.0), (20.0, 10.0), (30.0, 10.0)]);
}

#[test]
fn text_stands_beside_over_or_round_the_end_of_its_leader() {
    let n = Note { lean: FRAC_PI_4, ..note(&[(0.0, 0.0)], (0.0, 0.0), (30.0, 10.0)) };
    let wide = text_size(&n.text).x * 20.0;
    // Half a letter on, its first line's middle level with the leader.
    let laid = n.laid_out(10.0, Letters::default());
    assert_eq!((laid.end, laid.text_at), (DVec2::new(300.0, 100.0), DVec2::new(310.0, 110.0)));
    // Underlined it stands on the leader, which runs on to its end.
    let laid = Note { meets: LeaderMeets::Underline, ..n.clone() }.laid_out(10.0, Letters::default());
    assert_eq!((laid.text_at, laid.valign), (DVec2::new(305.0, 105.0), VAlign::Base));
    assert!((laid.under - 5.0 - wide).abs() < 1e-9);
    // Between its lines the leader runs on past both, as far from one as from the other.
    let between = Note { meets: LeaderMeets::Between, ..n.clone() };
    let laid = between.laid_out(10.0, Letters::default());
    let last = *laid.leaders[0].last().unwrap();
    assert!(last.distance(DVec2::new(310.0 + wide, 100.0)) < 1e-9, "{last}");
    assert_eq!((laid.align, laid.under), (Align::Center, 0.0));
    assert!((laid.text_at.x - 305.0 - 0.5 * wide).abs() < 1e-9);
    let (above, below) = (laid.text_at.y - 20.0 - 100.0, 100.0 - (laid.text_at.y - LINE_PITCH * 20.0));
    assert!((above - below).abs() < 1e-9 && above > 5.0, "{above} {below}");

    // Left of its point: lines end below each other, or start so, the leader reaching the first.
    let left = Note { leftward: true, out: DVec2::new(-30.0, 10.0), text: "AB\nLONGER LINE".into(), ..n };
    let laid = left.laid_out(10.0, Letters::default());
    assert_eq!((laid.text_at, laid.align), (DVec2::new(-310.0, 110.0), Align::Right));
    let flush = Note { flush_left: true, ..left }.laid_out(10.0, Letters::default());
    assert_eq!(flush.align, Align::Left);
    let first = line_width("AB") * 20.0;
    assert!((flush.text_at.x + 310.0 + flush.width).abs() < 1e-9);
    assert!((flush.end.x - (flush.text_at.x + first + 10.0)).abs() < 1e-9, "half a letter off the first line");
}

#[test]
fn leaders_can_do_without_a_text() {
    let mut d = Drawing::default();
    let s = NotesSpec { texts: vec![String::new()], ..spec(&[(0.0, 0.0)], NotePlace::Offset(vec![DVec2::new(20.0, 8.0)])) };
    d.add_notes(&s).unwrap();
    assert!(d.entities.is_empty(), "left out");
    d.add_notes(&NotesSpec { bare: true, ..s }).unwrap();
    let n = &notes(&d)[0];
    assert_eq!(leader(n), [(0.0, 0.0), (20.0, 8.0)]);
    assert!(n.parts(1.0, Letters::default()).iter().all(|s| !matches!(s, Shape::Text { .. })));
    let mut out = Vec::new();
    write_dxf(&d, &mut out).unwrap();
    let out = String::from_utf8(out).unwrap();
    assert!(out.contains("AcDbLeader") && !out.contains("AcDbMText"));
}

#[test]
fn leaders_can_have_a_colour_and_arrows_of_their_own() {
    let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
    let s = spec(&[(0.0, 0.0)], NotePlace::Offset(vec![DVec2::new(20.0, 18.0)]));
    d.add_notes(&NotesSpec { ink: Ink::Index(1), arrow: 4.0, lean_deg: 90.0, ..s }).unwrap();
    let flat = d.flat();
    let inks: Vec<_> = flat.entities.iter().map(|e| (matches!(e.shape, Shape::Text { .. }), e.ink)).collect();
    assert_eq!(inks, [(false, Ink::Index(1)), (false, Ink::Index(1)), (false, Ink::Index(1)), (true, Ink::ByLayer)]);
    let [tip, a, b] = flat.entities.iter().find_map(|e| if let Shape::Solid(p) = e.shape { Some(p) } else { None }).unwrap();
    assert!((a.midpoint(b).distance(tip) - 4.0).abs() < 1e-9 && (a.distance(b) - 4.0 / 3.0).abs() < 1e-9);
}

#[test]
fn several_tips_share_the_level_part_and_each_has_its_end() {
    let n = Note { end: LeaderEnd::Dot, ..note(&[(0.0, 0.0), (3.0, 40.0)], (0.0, 0.0), (30.0, 10.0)) };
    let parts = n.parts(1.0, Letters::default());
    let count = |f: fn(&Shape) -> bool| parts.iter().filter(|s| f(s)).count();
    assert_eq!(count(|s| matches!(s, Shape::Line(..))), 3, "the level part is drawn once");
    assert_eq!(count(|s| matches!(s, Shape::Fill(_))), 2);
    let plain = Note { end: LeaderEnd::Plain, ..n };
    assert_eq!(plain.parts(1.0, Letters::default()).len(), 4);
}

#[test]
fn text_is_wrapped_and_put_where_it_is_asked_for() {
    let mut d = Drawing { plot_scale: 10.0, ..Drawing::default() };
    let mut s = spec(&[(0.0, 0.0), (100.0, 0.0), (500.0, 0.0)], NotePlace::At(vec![DVec3::new(-200.0, 50.0, 0.0), DVec3::new(900.0, 0.0, 0.0)]));
    s.texts = vec!["LOUDSPEAKER ON A WALL BRACKET".into(), "SCREEN".into()];
    (s.counts, s.width) = (vec![2, 1], 30.0);
    d.add_notes(&s).unwrap();
    let got = notes(&d);
    assert_eq!(got[0].text, "LOUDSPEAKER\nON A WALL\nBRACKET");
    assert_eq!((got[0].tips.len(), got[0].leftward, got[1].tips.len(), got[1].leftward), (2, true, 1, false));
    // A side turns the offset round.
    let mut d = Drawing::default();
    d.add_notes(&NotesSpec { leftward: Some(true), ..spec(&[(0.0, 0.0)], NotePlace::Offset(vec![DVec2::new(20.0, 8.0)])) }).unwrap();
    assert_eq!(notes(&d)[0].out, DVec2::new(-20.0, 8.0));

    for (change, says) in [
        (NotesSpec { counts: vec![2], ..spec(&[(0.0, 0.0)], NotePlace::Offset(vec![])) }, "count each of the 1 point(s) once"),
        (NotesSpec { arrow: 0.05, ..spec(&[(0.0, 0.0)], NotePlace::Offset(vec![])) }, "from 0.1 to 20"),
        (NotesSpec { lean_deg: 91.0, ..spec(&[(0.0, 0.0)], NotePlace::Offset(vec![])) }, "from 0 to 90"),
        (NotesSpec { width: 5.0, ..spec(&[(0.0, 0.0)], NotePlace::Offset(vec![])) }, "at least four times"),
        (spec(&[(0.0, 0.0), (9.0, 0.0)], NotePlace::At(vec![DVec3::ZERO])), "1 points in `text_at` for 2 note(s)"),
        (spec(&[(0.0, 0.0), (9.0, 0.0)], NotePlace::Column(Some(5.0))), "go from x 0 to 9"),
        (spec(&[(0.0, 0.0)], NotePlace::Offset(vec![DVec2::ZERO])), "from 1 to 10000 mm"),
    ] {
        let err = Drawing::default().add_notes(&change).unwrap_err().to_string();
        assert!(err.contains(says), "{err}");
    }
}

/// Notes of a column on the left or right of random points, none crossing or running into another.
#[test]
fn columns_never_cross_their_leaders_or_overlap() {
    let mut rng = Rng::seeded(7, "notes");
    let mut cases: Vec<Vec<(f64, f64)>> = vec![
        // A row of ceiling speakers, and a square grid of them: many points on one level.
        (0..7).map(|i| (1000.0 * f64::from(i), 0.0)).collect(),
        (0..9).map(|i| (1000.0 * f64::from(i % 3), 1000.0 * f64::from(i / 3))).collect(),
        (0..5).map(|i| (0.0, 100.0 * f64::from(i))).collect(),
    ];
    for n in 2..14 {
        for _ in 0..4 {
            cases.push((0..n).map(|_| (rng.next_f64() * 8000.0, rng.next_f64() * 6000.0)).collect());
        }
    }
    for (k, points) in cases.iter().enumerate() {
        let ways = [
            (false, LeaderMeets::FirstLine, 0.0),
            (true, LeaderMeets::Underline, 0.0),
            (true, LeaderMeets::FirstLine, 90.0),
            (false, LeaderMeets::Between, 90.0),
            (false, LeaderMeets::FirstLine, 45.0),
        ];
        for (left, meets, lean_deg) in ways {
            let mut d = Drawing { plot_scale: 50.0, ..Drawing::default() };
            let texts = (0..points.len()).map(|i| ["ONE LINE", "TWO\nLINES", "THREE\nSHORT\nLINES"][i % 3].to_string()).collect();
            let s = NotesSpec { texts, meets, lean_deg, leftward: Some(left), ..spec(points, NotePlace::Column(None)) };
            d.add_notes(&s).unwrap();
            let got = notes(&d);
            let laid: Vec<Laid> = got.iter().map(|n| n.laid_out(50.0, Letters::default())).collect();
            assert!(got.iter().all(|n| n.out.x == got[0].out.x && n.leftward == left));
            // Only points right above each other make a column give up its angle.
            assert!(k == 2 || got.iter().all(|n| n.lean == lean_deg.to_radians()), "case {k}: {} notes went straight", got.len());
            let pieces = |i: usize| laid[i].leaders.iter().flat_map(|l| l.windows(2).map(|w| (w[0], w[1])).collect::<Vec<_>>()).collect::<Vec<_>>();
            let box_of = |i: usize| {
                let Laid { text_at, align, valign, .. } = laid[i];
                Shape::Text { at: text_at, height: 2.5, text: got[i].text.clone(), angle: 0.0, align, valign }.bounds(50.0).unwrap()
            };
            for i in 0..got.len() {
                for j in 0..i {
                    for a in pieces(i) {
                        for b in pieces(j) {
                            assert!(!meet(a, b), "case {k}: leaders {i} and {j} of {} cross at {lean_deg} degrees", got.len());
                        }
                    }
                    let ((_, a1), (b0, b1), (a0, _)) = (box_of(i), box_of(j), box_of(i));
                    assert!(a1.y < b0.y - 50.0 || b1.y < a0.y - 50.0, "case {k}: texts {i} and {j} touch");
                }
            }
        }
    }
}

#[test]
fn notes_near_their_points_stay_level_with_them() {
    let mut d = Drawing { plot_scale: 1.0, ..Drawing::default() };
    d.add_notes(&spec(&[(0.0, 0.0), (10.0, 90.0), (20.0, 40.0)], NotePlace::Column(Some(100.0)))).unwrap();
    let levels: Vec<f64> = notes(&d).iter().map(|n| n.laid_out(1.0, Letters::default()).end.y).collect();
    assert_eq!(levels, [0.0, 90.0, 40.0]);
}

#[test]
fn columns_on_both_sides_take_the_notes_nearer_to_them() {
    let mut d = Drawing { plot_scale: 50.0, ..Drawing::default() };
    let layer = d.layer(Layer::new("WALLS", 7, Linetype::Continuous, 25));
    d.push(layer, Shape::Path(Path { vertices: [(0.0, 0.0), (9e3, 0.0), (9e3, 7e3), (0.0, 7e3)].map(|p| (p.into(), 0.0)).into(), closed: true }));
    let points = [(1000.0, 6000.0), (8000.0, 6000.0), (2000.0, 1000.0), (5000.0, 3000.0), (4000.0, 3000.0)];
    let s = NotesSpec { lean_deg: 90.0, ..spec(&points, NotePlace::Columns) };
    d.add_notes(&s).unwrap();
    let got = notes(&d);
    assert_eq!(got.iter().map(|n| n.leftward).collect::<Vec<_>>(), [true, false, true, false, true]);
    for (n, p) in got.iter().zip(points) {
        let laid = n.laid_out(50.0, Letters::default());
        assert_eq!(laid.end.x, if n.leftward { -750.0 } else { 9750.0 }, "15 mm beside the drawing");
        assert!((laid.end.y - p.1).abs() < 1e-6, "level with its point: {}", laid.end);
        assert_eq!(laid.align, if n.leftward { Align::Right } else { Align::Left });
    }
    // Nothing drawn yet: the middle of the points parts them.
    let mut empty = Drawing { plot_scale: 50.0, ..Drawing::default() };
    empty.add_notes(&spec(&[(0.0, 0.0), (100.0, 5.0), (900.0, 0.0)], NotePlace::Columns)).unwrap();
    assert_eq!(notes(&empty).iter().map(|n| n.leftward).collect::<Vec<_>>(), [true, true, false]);
    // A leader without a text bends in a column where one with a text does.
    let mut bare = Drawing { entities: d.entities[..1].to_vec(), ..d.clone() };
    let s = spec(&[(8000.0, 6000.0), (8500.0, 5990.0)], NotePlace::Column(None));
    bare.add_notes(&NotesSpec { bare: true, texts: vec![String::new(), "A".into()], ..s }).unwrap();
    assert!(notes(&bare).iter().all(|n| n.landing == n.height));
    // Long notes for points on one side alone are shared out, rather than run off the sheet.
    let mut d = Drawing { entities: d.entities[..1].to_vec(), ..d };
    let crowd: Vec<(f64, f64)> = (0..8).map(|i| (5000.0 + 400.0 * f64::from(i), 3500.0)).collect();
    let texts = vec![["LINE"; 8].join("\n")];
    d.add_notes(&NotesSpec { texts, ..spec(&crowd, NotePlace::Columns) }).unwrap();
    let left = notes(&d).iter().filter(|n| n.leftward).count();
    assert_eq!(left, 4);
}

#[test]
fn dxf_ties_leaders_to_their_text() {
    let mut d = Drawing { plot_scale: 20.0, ..Drawing::default() };
    let s = spec(&[(0.0, 0.0), (900.0, 100.0)], NotePlace::At(vec![DVec3::new(2000.0, 700.0, 0.0)]));
    d.add_notes(&NotesSpec { counts: vec![2], end: LeaderEnd::Dot, meets: LeaderMeets::Underline, ink: Ink::Index(1), ..s }).unwrap();
    let mut out = Vec::new();
    write_dxf(&d, &mut out).unwrap();
    let text = String::from_utf8(out).unwrap();
    let lines: Vec<&str> = text.lines().collect();
    let pairs: Vec<(&str, &str)> = lines.chunks(2).map(|p| (p[0].trim(), p[1])).collect();
    let entity = |kind: &str| -> Vec<&[(&str, &str)]> {
        pairs.split(|p| p.0 == "0").skip(1).zip(pairs.iter().filter(|p| p.0 == "0")).filter(|(_, p)| p.1 == kind).map(|e| e.0).collect()
    };
    let get = |e: &[(&str, &str)], code: &str| e.iter().filter(|p| p.0 == code).map(|p| p.1.to_string()).collect::<Vec<_>>();
    let (mtext, leaders) = (entity("MTEXT"), entity("LEADER"));
    assert_eq!((mtext.len(), leaders.len()), (1, 2));
    for l in &leaders {
        assert_eq!(get(l, "340"), get(mtext[0], "5"), "each leader names its text");
        assert_eq!((get(l, "73"), get(l, "75")), (vec!["0".to_string()], vec!["1".to_string()]));
        assert_eq!(get(l, "62"), ["1"]);
    }
    assert!(get(mtext[0], "62").is_empty(), "the text keeps the colour of its layer");
    // The text is told of both leaders, then of the block it lies in.
    assert_eq!(get(mtext[0], "330"), [get(leaders[0], "5"), get(leaders[1], "5"), vec!["1F".into()]].concat());
    assert_eq!(get(mtext[0], "102"), ["{ACAD_REACTORS", "}"]);
    // The dot is a block of the file, which the style of the leaders points to.
    let record = entity("BLOCK_RECORD").into_iter().find(|b| get(b, "2") == ["_DotSmall"]).unwrap();
    let style = entity("DIMSTYLE").into_iter().find(|s| get(s, "2") == get(leaders[0], "3")).unwrap();
    assert_eq!(get(style, "341"), get(record, "5"));
    assert_eq!((get(style, "77"), get(style, "41")), (vec!["1".to_string()], vec!["5.0".to_string()]));
}

#[test]
fn notes_keep_their_size_and_colours_on_sheets_and_in_viewports() {
    // A square of the model with a note at 1:50, and the same note on the paper itself.
    let look = |s: NotesSpec| NotesSpec { ink: Ink::Index(1), arrow: 4.0, lean_deg: 90.0, texts: vec!["SEE <SHEET>\nAT <SCALE>".into()], ..s };
    let mut model = Drawing { plot_scale: 50.0, ..Drawing::default() };
    let walls = model.layer(Layer::new("WALLS", 8, Linetype::Continuous, 25));
    model.push(walls, Shape::Line(DVec2::ZERO, DVec2::new(2000.0, 0.0)));
    model.add_notes(&look(spec(&[(1000.0, 0.0)], NotePlace::Offset(vec![DVec2::new(20.0, 30.0)])))).unwrap();
    let mut paper = Drawing { plot_scale: 1.0, ..Drawing::default() };
    paper.add_notes(&look(spec(&[(300.0, 200.0)], NotePlace::Offset(vec![DVec2::new(20.0, 30.0)])))).unwrap();
    let view = |at: (f64, f64), scale| Viewport {
        at: at.into(),
        size: DVec2::new(100.0, 100.0),
        look_at: DVec2::new(1000.0, 1000.0),
        scale,
        turn: 0.0,
        frozen: Vec::new(),
        border: false,
        edge: None,
    };
    let a3 = Paper::from_name("A3").unwrap();
    // The point of the first lies at (60, 40), and at twice the scale off the edge of its viewport.
    let layout = Layout::new("AV-01", a3, None, &[&paper], vec![view((10.0, 10.0), 50.0)]).unwrap();
    model.layouts = vec![layout];
    let sheet = model.sheet_view(0).unwrap();
    let placed = |e: &Entity| if let Shape::Text { at, height, text, .. } = &e.shape { Some((*at, height * e.scale.unwrap_or(1.0), text.clone())) } else { None };
    let flat = sheet.flat();
    let texts: Vec<_> = flat.entities.iter().filter_map(placed).collect();
    assert_eq!(texts.len(), 2);
    // From its tip the text of each is as far, and as high, on the paper.
    for ((at, height, _), tip) in texts.iter().zip([(60.0, 40.0), (300.0, 200.0)]) {
        assert!((*at - DVec2::from(tip) - DVec2::new(21.25, 31.25)).length() < 1e-6 && (height - 2.5).abs() < 1e-9, "{at}");
    }
    assert_eq!(texts[1].2, "SEE AV-01\nAT 1:50", "on the paper it knows its sheet");
    let red = flat.entities.iter().filter(|e| e.ink == Ink::Index(1)).count();
    assert_eq!(red, 6, "two lines and an arrow each");
    // A note over the edge of a viewport is cut like the rest.
    model.layouts[0].viewports = vec![view((10.0, 10.0), 200.0), view((150.0, 10.0), 20.0)];
    let cut = model.sheet_view(0).unwrap();
    for e in cut.flat().entities.iter().filter(|e| e.ink == Ink::Index(1)) {
        let (lo, hi) = e.shape.bounds(1.0).unwrap();
        assert!([(10.0, 10.0), (150.0, 10.0), (280.0, 180.0)].iter().any(|&(x, y)| lo.x > x - 1e-6 && lo.y > y - 1e-6 && hi.x < x + 100.0 + 1e-6 && hi.y < y + 100.0 + 1e-6), "{lo} {hi}");
    }
}
