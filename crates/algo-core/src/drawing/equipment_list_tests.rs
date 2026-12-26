use std::sync::Arc;

use glam::DVec2;

use super::layout_tests::viewport;
use super::*;

/// A box 400 wide on layer 0 with an `ID` and a `MODEL`.
fn device(name: &str) -> Block {
    let mut d = Drawing { plot_scale: 50.0, ..Drawing::default() };
    let zero = d.layer(Layer::new("0", 7, Linetype::Continuous, 25));
    d.push(zero, super::sheet::rectangle(DVec2::splat(-200.0), DVec2::splat(200.0)));
    let tag = |tag: &str, default: &str| AttributeDef { default: default.into(), ..AttributeDef::new(tag, DVec2::ZERO, 2.0) };
    Block::new(name, DVec2::ZERO, d, vec![tag("ID", "X-?"), tag("MODEL", "M1")])
}

fn seen_from(of: &str, view: &str) -> Arc<Block> {
    Arc::new(device(&format!("{of}-{}", view.to_uppercase())).showing(Some(SeenFrom { of: of.into(), view: view.into() })))
}

/// Puts a block on a layer at each place, with values such as `ID=1`.
fn put(d: &mut Drawing, layer: &str, block: &Arc<Block>, places: &[(f64, f64, &str)]) {
    let layer = d.layer(Layer::new(layer, 7, Linetype::Continuous, 25));
    for (x, y, values) in places {
        let values = values.split(';').filter_map(|v| v.split_once('=')).map(|(t, v)| (t.to_string(), v.to_string())).collect();
        d.push(layer, Shape::Insert(Insert { values, ..Insert::new(Arc::clone(block), DVec2::new(*x, *y)) }));
    }
}

fn spec() -> CountSpec {
    let words = |w: &[&str]| w.iter().map(|w| w.to_string()).collect();
    CountSpec { view_suffixes: words(&["-TOP", "-FRONT", "-SIDE"]), id_tags: words(&["ID"]), kind_tags: words(&["MODEL"]), ..CountSpec::default() }
}

fn count(d: &Drawing, spec: &CountSpec) -> EquipmentList {
    equipment_list(&[d], spec).unwrap()
}

/// Names, kinds and quantities.
fn totals(list: &EquipmentList) -> Vec<(&str, &str, usize)> {
    list.lines.iter().map(|l| (l.name.as_str(), l.kind.first().map_or("", String::as_str), l.quantity)).collect()
}

/// A sheet with a viewport at 1:50 of 200 x 200 mm for each place, which hides `frozen`.
fn sheet(d: &mut Drawing, name: &str, look_at: &[(f64, f64)], frozen: &str) {
    let hidden: Vec<String> = frozen.split(',').filter(|f| !f.is_empty()).map(String::from).collect();
    let window = |p: &(f64, f64)| Viewport { frozen: hidden.clone(), ..viewport(DVec2::ZERO, DVec2::splat(200.0), DVec2::new(p.0, p.1), 50.0) };
    let paper = Paper::from_name("A3").unwrap();
    d.add_layout(Layout::new(name, paper, None, &[], look_at.iter().map(window).collect()).unwrap()).unwrap();
}

#[test]
fn a_device_counts_once_whatever_sides_it_is_seen_from() {
    let (top, front, side) = (seen_from("SPEAKER", "top"), seen_from("SPEAKER", "front"), seen_from("SPEAKER", "side"));
    let mut d = Drawing { plot_scale: 50.0, ..Drawing::default() };
    put(&mut d, "AV", &top, &[(0.0, 0.0, "ID=SP-10"), (1000.0, 0.0, "ID=SP-2")]);
    put(&mut d, "AV", &front, &[(0.0, 9000.0, "ID=sp-2"), (1000.0, 9000.0, "ID=SP-10"), (2000.0, 9000.0, "ID=SP-3;MODEL=M2")]);
    put(&mut d, "AV", &side, &[(0.0, 20000.0, "ID=SP-3")]);
    let list = count(&d, &spec());
    assert_eq!(totals(&list), [("SPEAKER", "M1", 2), ("SPEAKER", "M2", 1)]);
    assert_eq!((list.lines[0].ids.join(" "), list.total()), ("SP-2 SP-10".into(), 3));
    assert!(list.notes.is_empty(), "{:?}", list.notes);
    // The symbol is the block of the plan, without its texts.
    let symbol = &list.lines[0].symbol;
    assert_eq!((symbol.as_insert().unwrap().block.name.as_str(), symbol.flat().entities.len()), ("SPEAKER-TOP", 1));
    assert_eq!(list.table(), "equipment,description,model,quantity,ids\nSPEAKER,\"SPEAKER, M1\",M1,2,\"SP-2, SP-10\"\nSPEAKER,\"SPEAKER, M2\",M2,1,SP-3\n");
}

#[test]
fn without_ids_the_plan_counts() {
    let (top, front) = (seen_from("SPEAKER", "top"), seen_from("SPEAKER", "front"));
    let mut d = Drawing { plot_scale: 50.0, ..Drawing::default() };
    put(&mut d, "AV", &top, &[(0.0, 0.0, ""), (1000.0, 0.0, "")]);
    // On two elevations each.
    put(&mut d, "AV", &front, &[(0.0, 9000.0, ""), (1000.0, 9000.0, ""), (9000.0, 9000.0, ""), (9900.0, 9000.0, "")]);
    let list = count(&d, &spec());
    assert_eq!(totals(&list), [("SPEAKER", "M1", 2)]);
    assert!(list.notes[0].contains("4 blocks seen as FRONT against 2 seen as TOP"), "{:?}", list.notes);
    // What only elevations show counts there.
    let mut only = Drawing::default();
    put(&mut only, "AV", &front, &[(0.0, 0.0, ""), (1000.0, 0.0, "")]);
    assert_eq!(count(&only, &spec()).total(), 2);
    // One with a number and two without on the plan are three, whatever the elevation numbers.
    put(&mut d, "AV", &top, &[(2000.0, 0.0, "ID=SP-1")]);
    put(&mut d, "AV", &front, &[(0.0, 12000.0, "ID=SP-2"), (0.0, 12000.0, "ID=SP-1")]);
    let list = count(&d, &spec());
    assert_eq!((list.total(), list.lines[0].ids.join(" ")), (3, "SP-1 SP-2".into()));
    assert!(list.notes.iter().any(|n| n.contains("2 blocks are without an ID beside 2 with one")), "{:?}", list.notes);
}

#[test]
fn sheets_count_what_their_viewports_show() {
    let (top, front) = (seen_from("SPEAKER", "top"), seen_from("SPEAKER", "front"));
    let camera = seen_from("CAMERA", "top");
    let mut d = Drawing { plot_scale: 50.0, ..Drawing::default() };
    put(&mut d, "AUDIO", &top, &[(0.0, 0.0, "ID=1"), (4900.0, 0.0, "ID=2"), (5100.0, 0.0, "ID=3"), (90000.0, 0.0, "ID=9")]);
    put(&mut d, "VIDEO", &camera, &[(0.0, 1000.0, "ID=1")]);
    put(&mut d, "AUDIO", &front, &[(0.0, 50000.0, "ID=1"), (0.0, 51000.0, "ID=2")]);
    // Its middle decides about one on the edge of the viewport, which reaches 5000 each way.
    sheet(&mut d, "PLAN", &[(0.0, 0.0), (100.0, 0.0)], "");
    sheet(&mut d, "AUDIO-ONLY", &[(5000.0, 0.0)], "VIDEO");
    sheet(&mut d, "ELEVATION", &[(0.0, 50000.0)], "");
    sheet(&mut d, "NOTHING", &[(0.0, 0.0)], "AUDIO,VIDEO");
    let list = count(&d, &spec());
    assert_eq!(list.sheets, ["PLAN", "AUDIO-ONLY", "ELEVATION"]);
    let rows: Vec<_> = list.lines.iter().map(|l| (l.name.as_str(), l.quantity, l.on_sheets.clone())).collect();
    assert_eq!(rows, [("SPEAKER", 3, vec![3, 3, 2]), ("CAMERA", 1, vec![1, 0, 0])]);
    let notes = list.notes.join("\n");
    assert!(notes.contains("in the model but on no sheet: 1 SPEAKER"), "{notes}");
    assert!(notes.contains("SPEAKER and CAMERA both have a device with the ID 1"), "{notes}");
    // What is moved off a sheet goes from the list, and a legend on the paper is not equipment.
    let Shape::Insert(i) = &mut d.entities[4].shape else { panic!() };
    i.at.x = 80000.0;
    let mut symbol = Drawing { plot_scale: 1.0, ..list.lines[1].symbol.clone() };
    symbol.entities.iter_mut().for_each(|e| e.shape = e.shape.scaled(0.02).moved(DVec2::splat(50.0)));
    d.put_on_sheet(0, &symbol).unwrap();
    let list = count(&d, &spec());
    assert_eq!(totals(&list), [("SPEAKER", "M1", 3)]);
}

#[test]
fn elevations_never_show_more_than_there_are() {
    let (top, front) = (seen_from("SPEAKER", "top"), seen_from("SPEAKER", "front"));
    let mut d = Drawing { plot_scale: 50.0, ..Drawing::default() };
    put(&mut d, "AV", &top, &[(0.0, 0.0, ""), (1000.0, 0.0, "")]);
    put(&mut d, "AV", &front, &[(0.0, 50000.0, ""), (1000.0, 50000.0, ""), (2000.0, 50000.0, ""), (3000.0, 50000.0, "")]);
    sheet(&mut d, "PLAN", &[(0.0, 0.0)], "");
    sheet(&mut d, "WALLS", &[(0.0, 50000.0)], "");
    assert_eq!(count(&d, &spec()).lines[0].on_sheets, [2, 2]);
}

#[test]
fn layers_that_do_not_show_leave_their_devices_out() {
    let top = seen_from("SPEAKER", "top");
    let mut d = Drawing { plot_scale: 50.0, ..Drawing::default() };
    put(&mut d, "A", &top, &[(0.0, 0.0, "")]);
    put(&mut d, "FROZEN", &top, &[(1000.0, 0.0, ""), (2000.0, 0.0, "")]);
    put(&mut d, "OFF", &top, &[(3000.0, 0.0, "")]);
    put(&mut d, "UNPLOTTED", &top, &[(4000.0, 0.0, "")]);
    (d.layers[1].frozen, d.layers[2].off, d.layers[3].plotted) = (true, true, false);
    let list = count(&d, &spec());
    assert_eq!(list.total(), 1);
    assert!(list.notes[0].contains("frozen, off or not plotted: 4 SPEAKER"), "{:?}", list.notes);
    // A block whose lines are all on a layer of its own that is hidden shows nothing either.
    let mut own = device("AMP");
    own.drawing.layers[0].name = "AMP-LINES".into();
    put(&mut d, "A", &Arc::new(own), &[(5000.0, 0.0, "")]);
    assert_eq!(count(&d, &spec()).total(), 2);
    sheet(&mut d, "S", &[(3000.0, 0.0)], "AMP-*");
    assert_eq!(count(&d, &spec()).total(), 1);
    d.layers[0].frozen = true;
    let err = equipment_list(&[&d], &spec()).unwrap_err().to_string();
    assert!(err.contains("no viewport of a sheet shows any of it"), "{err}");
}

#[test]
fn a_reference_put_in_several_places_counts_once_when_asked() {
    let (top, door) = (seen_from("SPEAKER", "top"), Arc::new(device("DOOR")));
    let mut plan = Drawing { plot_scale: 50.0, ..Drawing::default() };
    put(&mut plan, "AV", &top, &[(0.0, 0.0, "ID=1"), (1000.0, 0.0, "ID=2"), (3000.0, 0.0, "")]);
    put(&mut plan, "DOORS", &door, &[(0.0, 2000.0, "")]);
    let linked = Arc::new(Block::new("PLAN", DVec2::ZERO, plan, Vec::new()).linked(Link { path: "plan.dwg".into(), ..Link::default() }));
    let mut d = Drawing { plot_scale: 50.0, ..Drawing::default() };
    let layer = d.layer(Layer::new("XREF", 7, Linetype::Continuous, 25));
    for x in [0.0, 50000.0, 100000.0] {
        d.push(layer, Shape::Insert(Insert::new(Arc::clone(&linked), DVec2::new(x, 0.0))));
    }
    put(&mut d, "AV", &top, &[(9000.0, 0.0, "ID=7")]);
    let list = count(&d, &spec());
    assert_eq!(totals(&list), [("SPEAKER", "M1", 1)]);
    assert!(list.notes[0].contains("the reference PLAN has 4 blocks"), "{:?}", list.notes);
    let all = CountSpec { in_references: true, skip_blocks: vec!["DOOR*".into()], ..spec() };
    assert_eq!(totals(&count(&d, &all)), [("SPEAKER", "M1", 4)]);
    // Only what shows of it: the layer is `PLAN|AV` here, and a reference can be cut off.
    sheet(&mut d, "ONE", &[(0.0, 0.0)], "");
    sheet(&mut d, "TWO", &[(50000.0, 0.0)], "PLAN|AV");
    assert_eq!(count(&d, &all).lines[0].on_sheets, [3]);
    for e in &mut d.entities[..3] {
        let Shape::Insert(i) = &mut e.shape else { panic!() };
        i.clip = Some(clip_outline(&[DVec2::splat(-500.0), DVec2::splat(1500.0)]).unwrap());
    }
    assert_eq!(count(&d, &all).lines[0].on_sheets, [2]);
}

#[test]
fn blocks_that_are_no_devices_are_looked_into() {
    let top = seen_from("SPEAKER", "top");
    let mut inside = Drawing { plot_scale: 50.0, ..Drawing::default() };
    put(&mut inside, "AV", &top, &[(0.0, 0.0, "ID=1"), (1000.0, 0.0, "ID=2")]);
    let room = Arc::new(Block::new("ROOM", DVec2::ZERO, inside, Vec::new()));
    let mut d = Drawing { plot_scale: 50.0, ..Drawing::default() };
    put(&mut d, "0", &room, &[(0.0, 0.0, "")]);
    let list = count(&d, &spec());
    assert_eq!(totals(&list), [("ROOM", "", 1)]);
    assert!(list.notes[0].contains("ROOM is made of other blocks"), "{:?}", list.notes);
    let speakers = CountSpec { blocks: vec!["SPEAKER".into()], ..spec() };
    assert_eq!(count(&d, &speakers).lines[0].ids, ["1", "2"]);
    // The same IDs in every copy of the room say nothing.
    put(&mut d, "0", &room, &[(5000.0, 0.0, ""), (9000.0, 0.0, "")]);
    let list = count(&d, &speakers);
    assert_eq!((totals(&list), list.lines[0].ids.len()), (vec![("SPEAKER", "M1", 6)], 0));
    assert!(list.notes[0].contains("put in several places"), "{:?}", list.notes);
    let err = equipment_list(&[&d], &CountSpec { blocks: vec!["CAMERA*".into()], ..spec() }).unwrap_err().to_string();
    assert!(err.contains("no block on the drawing is called CAMERA*"), "{err}");
}

#[test]
fn names_tell_sides_apart_unless_told_otherwise() {
    let block = |name: &str| Arc::new(device(name));
    let mut d = Drawing::default();
    // A handed pair is two devices, not two views.
    for (n, name) in ["HORN-LEFT", "HORN-RIGHT", "RACK-TOP", "RACK-FRONT", "TV_PLAN", "TV_ELEV", "-TOP"].iter().enumerate() {
        put(&mut d, "AV", &block(name), &[(1000.0 * n as f64, 0.0, "")]);
    }
    let names = |s: &CountSpec| count(&d, s).lines.iter().map(|l| format!("{} {}", l.name, l.quantity)).collect::<Vec<_>>().join(", ");
    assert_eq!(names(&spec()), "HORN-LEFT 1, HORN-RIGHT 1, RACK 1, TV_PLAN 1, TV_ELEV 1, -TOP 1");
    let told = CountSpec { same_device: vec![("TV".into(), vec!["TV_PLAN".into(), "TV_*".into()])], skip_blocks: vec!["HORN*".into(), "-*".into()], ..spec() };
    assert_eq!(names(&told), "RACK 1, TV 1");
}

/// As in a file, where only the names of blocks are left.
#[test]
fn left_and_right_are_views_only_beside_others() {
    let mut d = Drawing::default();
    let mut row = |name: &str, values: [&str; 2]| {
        let y = 1000.0 * d.entities.len() as f64;
        put(&mut d, "AV", &Arc::new(device(name)), &[(0.0, y, values[0]), (1000.0, y, values[1])]);
    };
    for name in ["Speaker-Left", "SPEAKER-RIGHT", "SPEAKER-FRONT", "SPEAKER-TOP", "HORN-LEFT", "HORN-RIGHT", "SUB-LEFT-TOP", "SUB-LEFT-FRONT", "SUB-RIGHT-TOP"] {
        row(name, ["", ""]);
    }
    row("AMP-FRONT", ["ID=A1", "ID=A2"]);
    row("AMP-LEFT", ["ID=A2", "ID=A3"]);
    let counts = |s: &CountSpec| count(&d, s).lines.iter().map(|l| format!("{} {}", l.name, l.quantity)).collect::<Vec<_>>().join(", ");
    assert_eq!(counts(&spec()), "Speaker 2, HORN-LEFT 2, HORN-RIGHT 2, SUB-LEFT 2, SUB-RIGHT 2, AMP 3");
    let notes = count(&d, &spec()).notes;
    let taken: Vec<&str> = notes.iter().filter_map(|n| n.split_once(" is taken for a view of ")).map(|n| n.0).collect();
    assert_eq!(taken, ["AMP-LEFT", "SPEAKER-RIGHT", "Speaker-Left"], "{notes:?}");
    // Names of equipment in `blocks` and `skip_blocks` hold for these views too.
    assert_eq!(counts(&CountSpec { blocks: vec!["AMP".into()], ..spec() }), "AMP 3");
    assert_eq!(counts(&CountSpec { skip_blocks: vec!["SPEAKER".into(), "SUB*".into(), "HORN*".into()], ..spec() }), "AMP 3");
    // The way out that the note names.
    let own = CountSpec { same_device: vec![("AMP-LEFT".into(), vec!["AMP-LEFT".into()])], blocks: vec!["AMP*".into()], ..spec() };
    assert_eq!(counts(&own), "AMP 2, AMP-LEFT 2");
    // Inside a reference, whose blocks say nothing about others when they are left out.
    let linked = Arc::new(Block::new("PLAN", DVec2::ZERO, d.clone(), Vec::new()).linked(Link { path: "plan.dwg".into(), ..Link::default() }));
    let mut host = Drawing::default();
    let layer = host.layer(Layer::new("XREF", 7, Linetype::Continuous, 25));
    host.push(layer, Shape::Insert(Insert::new(linked, DVec2::ZERO)));
    put(&mut host, "AV", &Arc::new(device("SPEAKER-LEFT")), &[(0.0, -1000.0, "")]);
    let totals = |s: &CountSpec| count(&host, s).lines.iter().map(|l| format!("{} {}", l.name, l.quantity)).collect::<Vec<_>>().join(", ");
    assert_eq!(totals(&spec()), "SPEAKER-LEFT 1");
    assert_eq!(totals(&CountSpec { in_references: true, blocks: vec!["SPEAKER*".into()], ..spec() }), "Speaker 2");
}

#[test]
fn numbers_that_were_never_filled_in_are_none() {
    let mut own = device("AMP");
    own.attributes[0].default = "AMP-1".into();
    let amp = Arc::new(own);
    let mut d = Drawing::default();
    put(&mut d, "AV", &amp, &[(0.0, 0.0, "")]);
    assert_eq!(count(&d, &spec()).lines[0].ids, ["AMP-1"]);
    put(&mut d, "AV", &amp, &[(1000.0, 0.0, ""), (2000.0, 0.0, "ID=AMP-2")]);
    let list = count(&d, &spec());
    assert_eq!((list.total(), list.lines[0].ids.join(" ")), (3, "AMP-2".into()));
    // The same number given twice is one device, and a remark.
    put(&mut d, "AV", &amp, &[(3000.0, 0.0, "ID=AMP-2")]);
    let list = count(&d, &spec());
    assert_eq!(list.total(), 3);
    assert!(list.notes.iter().any(|n| n.contains("AMP AMP-2 is on the plans more than once")), "{:?}", list.notes);
}

#[test]
fn descriptions_set_the_words_and_the_order() {
    let (speaker, camera) = (seen_from("SPEAKER", "top"), seen_from("CAMERA", "top"));
    let mut d = Drawing::default();
    put(&mut d, "AV", &speaker, &[(0.0, 0.0, "MODEL=B"), (1000.0, 0.0, "")]);
    put(&mut d, "AV", &camera, &[(2000.0, 0.0, "")]);
    let say = |s: &[(&str, &str)]| CountSpec { descriptions: s.iter().map(|(n, w)| (n.to_string(), w.to_string())).collect(), ..spec() };
    let said = |s: &CountSpec| count(&d, s).lines.iter().map(|l| l.description.clone()).collect::<Vec<_>>();
    assert_eq!(said(&say(&[("CAMERA", "Camera, \"PTZ\""), ("SPEAKER", "Speaker <MODEL>")])), ["Camera, \"PTZ\"", "Speaker B", "Speaker M1"]);
    assert_eq!(said(&say(&[("SPEAKER", "Speaker")])), ["Speaker, B", "Speaker, M1", "CAMERA"]);
    let list = count(&d, &say(&[("SCREEN", "Screen")]));
    assert!(list.notes[0].contains("description for SCREEN"), "{:?}", list.notes);
}

#[test]
fn the_same_model_with_other_sheets_counts_once() {
    let top = seen_from("SPEAKER", "top");
    let mut d = Drawing { plot_scale: 50.0, ..Drawing::default() };
    put(&mut d, "AV", &top, &[(0.0, 0.0, ""), (1000.0, 0.0, "")]);
    let (mut a, mut b) = (d.clone(), d.clone());
    sheet(&mut a, "A", &[(0.0, 0.0)], "");
    sheet(&mut b, "B", &[(0.0, 0.0)], "");
    let list = equipment_list(&[&a, &b], &spec()).unwrap();
    assert_eq!((list.total(), list.sheets.join(" ")), (2, "A B".into()));
    // Drawings without sheets are plans and elevations of their own.
    assert_eq!(equipment_list(&[&d, &d], &spec()).unwrap().total(), 4);
    let framed = Drawing { page: Some((DVec2::ZERO, DVec2::new(420.0, 297.0))), ..d.clone() };
    let err = equipment_list(&[&framed], &spec()).unwrap_err().to_string();
    assert!(err.contains("framed on paper already"), "{err}");
}

#[test]
fn blocks_of_blocks_without_end_are_refused_in_time() {
    let mut inner = seen_from("SPEAKER", "top");
    for level in 0..40 {
        let mut d = Drawing::default();
        put(&mut d, "0", &inner, &[(0.0, 0.0, ""), (1.0, 0.0, "")]);
        inner = Arc::new(Block::new(format!("L{level}"), DVec2::ZERO, d, Vec::new()));
    }
    let mut d = Drawing::default();
    put(&mut d, "0", &inner, &[(0.0, 0.0, "")]);
    assert_eq!(count(&d, &spec()).total(), 1);
    let err = equipment_list(&[&d], &CountSpec { blocks: vec!["SPEAKER".into()], ..spec() }).unwrap_err().to_string();
    assert!(err.contains("too many blocks inside each other"), "{err}");
}
