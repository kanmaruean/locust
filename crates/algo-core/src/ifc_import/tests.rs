use std::f64::consts::PI;

use super::*;
use crate::building::{Building, BuildingMember, Material, MaterialKind, MemberKind};
use crate::ifc::write_ifc;

/// A file with these lines after a unit (#1), a placement at the origin (#2) and an axis placement
/// there (#3).
fn file(unit: &str, lines: &str) -> String {
    format!(
        "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\nFILE_NAME('','',(''),(''),'','','');\n\
         FILE_SCHEMA(('IFC4'));\nENDSEC;\nDATA;\n#1={unit};\n#2=IFCLOCALPLACEMENT($,#3);\n\
         #3=IFCAXIS2PLACEMENT3D(#4,$,$);\n#4=IFCCARTESIANPOINT((0.,0.,0.));\n#5=IFCUNITASSIGNMENT((#1));\n\
         #6=IFCPROJECT('p',$,'P',$,$,$,$,$,#5);\n#7=IFCDIRECTION((0.,0.,1.));\n{lines}\nENDSEC;\nEND-ISO-10303-21;\n"
    )
}

const MM: &str = "IFCSIUNIT(*,.LENGTHUNIT.,.MILLI.,.METRE.)";
const METRE: &str = "IFCSIUNIT(*,.LENGTHUNIT.,$,.METRE.)";

/// A proxy (#20) at #2 whose body is #10.
const PROXY: &str = "#20=IFCBUILDINGELEMENTPROXY('id20',$,'Thing',$,$,#2,#21,$,$);\n#21=IFCPRODUCTDEFINITIONSHAPE($,$,(#22));\n\
                     #22=IFCSHAPEREPRESENTATION($,'Body','Any',(#10));\n";

fn read(text: &str) -> IfcImport {
    read_ifc(text, &IfcOptions::default()).unwrap()
}

/// The one object whose body is #10 of these lines, in millimetres.
fn body(lines: &str) -> IfcObject {
    let mut r = read(&file(MM, &format!("{PROXY}{lines}")));
    assert!(r.notes.is_empty(), "{:?}", r.notes);
    assert_eq!(r.objects.len(), 1);
    r.objects.remove(0)
}

/// Volume of a mesh that must be closed.
fn volume(mesh: &Mesh) -> f64 {
    let s = mesh.stats();
    assert_eq!((s.open_boundary_edges, s.non_manifold_edges), (0, 0));
    faces::volume(mesh)
}

fn near(a: f64, b: f64, share: f64) {
    assert!((a - b).abs() <= share * b.abs().max(1e-9), "{a} is not {b}");
}

/// A block of the given size, #`from` and up, its corner at a point.
fn block(from: usize, [x, y, z]: [f64; 3], [a, b, c]: [f64; 3]) -> String {
    format!(
        "#{from}=IFCBLOCK(#{},{a:?},{b:?},{c:?});\n#{}=IFCAXIS2PLACEMENT3D(#{},$,$);\n#{}=IFCCARTESIANPOINT(({x:?},{y:?},{z:?}));\n",
        from + 1,
        from + 1,
        from + 2,
        from + 2
    )
}

#[test]
fn units_become_millimetres() {
    let foot = "IFCCONVERSIONBASEDUNIT(#8,.LENGTHUNIT.,'FOOT',#9);\n#8=IFCDIMENSIONALEXPONENTS(1,0,0,0,0,0,0);\n\
                #9=IFCMEASUREWITHUNIT(IFCLENGTHMEASURE(0.3048),#30);\n#30=IFCSIUNIT(*,.LENGTHUNIT.,$,.METRE.)";
    for (unit, mm) in [(MM, 1.0), (METRE, 1000.0), (foot, 304.8)] {
        let r = read(&file(
            unit,
            &format!("{PROXY}{}", block(10, [1.0, 2.0, 3.0], [2.0, 3.0, 4.0])),
        ));
        near(r.mm_per_unit, mm, 1e-12);
        let o = &r.objects[0];
        assert!(
            o.size.abs_diff_eq(DVec3::new(2.0, 3.0, 4.0) * mm, 1e-6),
            "{}",
            o.size
        );
        assert!(
            DVec3::from(o.mesh.bbox().unwrap().min)
                .abs_diff_eq(DVec3::new(1.0, 2.0, 3.0) * mm, 1e-6)
        );
    }
    let twice = IfcOptions {
        scale: 2.0,
        ..Default::default()
    };
    let r = read_ifc(
        &file(
            MM,
            &format!("{PROXY}{}", block(10, [0.0; 3], [2.0, 3.0, 4.0])),
        ),
        &twice,
    )
    .unwrap();
    near(volume(&r.objects[0].mesh), 24.0 * 8.0, 1e-9);
    assert_eq!(r.objects[0].size, DVec3::new(4.0, 6.0, 8.0));
}

#[test]
fn a_product_comes_with_what_the_file_says_of_it() {
    let r = read(&file(
        MM,
        &format!(
            "#20=IFCAUDIOVISUALAPPLIANCE('id20',$,'Speaker 1',$,$,#40,#21,$,.SPEAKER.);\n#21=IFCPRODUCTDEFINITIONSHAPE($,$,(#22));\n\
             #22=IFCSHAPEREPRESENTATION($,'Body','CSG',(#10));\n#40=IFCLOCALPLACEMENT($,#41);\n#41=IFCAXIS2PLACEMENT3D(#42,#7,#43);\n\
             #42=IFCCARTESIANPOINT((100.,0.,0.));\n#43=IFCDIRECTION((0.,1.,0.));\n\
             #50=IFCAUDIOVISUALAPPLIANCETYPE('id50',$,'Maker\\X2\\00B0\\X0\\ 6',$,$,$,$,$,$,.SPEAKER.);\n#51=IFCRELDEFINESBYTYPE('r1',$,$,$,(#20),#50);\n\
             #52=IFCMATERIAL('Steel, white',$,$);\n#53=IFCRELASSOCIATESMATERIAL('r2',$,$,$,(#20),#52);\n\
             #54=IFCPROPERTYSINGLEVALUE('Weight',$,IFCMASSMEASURE(2.5),$);\n#55=IFCPROPERTYSET('s',$,'Pset_Maker',$,(#54));\n\
             #56=IFCRELDEFINESBYPROPERTIES('r3',$,$,$,(#20),#55);\n\
             #57=IFCSTYLEDITEM(#10,(#58),$);\n#58=IFCSURFACESTYLE('w',.BOTH.,(#59));\n#59=IFCSURFACESTYLERENDERING(#60,0.,$,$,$,$,$,$,.FLAT.);\n\
             #60=IFCCOLOURRGB($,1.,0.5,0.);\n{}",
            block(10, [0.0; 3], [30.0, 20.0, 10.0])
        ),
    ));
    let o = &r.objects[0];
    assert_eq!(
        (o.id.as_str(), o.name.as_str(), o.kind.as_str()),
        ("id20", "Speaker 1", "IfcAudioVisualAppliance")
    );
    assert_eq!(
        (o.type_name.as_str(), &o.materials[..]),
        ("Maker\u{b0} 6", &["Steel, white".to_string()][..])
    );
    assert!(
        o.properties["Pset_Maker.Weight"].starts_with("2.5"),
        "{:?}",
        o.properties
    );
    assert!(
        o.mesh
            .face_colors()
            .unwrap()
            .iter()
            .all(|c| *c == [255, 128, 0]),
        "{:?}",
        o.mesh.face_colors().unwrap()[0]
    );
    // Its own x runs along the world's y; the size stays its own.
    assert!(
        o.place.x_axis().abs_diff_eq(DVec3::Y, 1e-12)
            && o.place.origin() == DVec3::new(100.0, 0.0, 0.0)
    );
    assert_eq!(o.size, DVec3::new(30.0, 20.0, 10.0));
    assert!(
        DVec3::from(o.mesh.bbox().unwrap().size()).abs_diff_eq(DVec3::new(20.0, 30.0, 10.0), 1e-9)
    );
}

#[test]
fn profiles_are_swept_to_their_volume() {
    let extruded = |profile: &str| {
        volume(
            &body(&format!(
                "#10=IFCEXTRUDEDAREASOLID(#11,$,#7,100.);\n#11={profile};\n"
            ))
            .mesh,
        )
    };
    near(
        extruded("IFCRECTANGLEPROFILEDEF(.AREA.,$,$,40.,20.)"),
        40.0 * 20.0 * 100.0,
        1e-9,
    );
    near(
        extruded("IFCRECTANGLEHOLLOWPROFILEDEF(.AREA.,$,$,40.,20.,2.,$,$)"),
        (800.0 - 36.0 * 16.0) * 100.0,
        1e-9,
    );
    near(
        extruded("IFCCIRCLEHOLLOWPROFILEDEF(.AREA.,$,$,50.,5.)"),
        PI * (2500.0 - 2025.0) * 100.0,
        5e-3,
    );
    near(
        extruded("IFCISHAPEPROFILEDEF(.AREA.,$,$,100.,200.,6.,10.,$,$,$)"),
        (2000.0 + 180.0 * 6.0) * 100.0,
        1e-9,
    );
    let round = extruded("IFCISHAPEPROFILEDEF(.AREA.,$,$,100.,200.,6.,10.,12.,$,$)");
    near(
        round,
        (2000.0 + 180.0 * 6.0 + (4.0 - PI) * 144.0) * 100.0,
        2e-3,
    );
    near(
        extruded("IFCLSHAPEPROFILEDEF(.AREA.,$,$,80.,60.,8.,$,$,$)"),
        (80.0 * 8.0 + 52.0 * 8.0) * 100.0,
        1e-9,
    );
    // Two arcs that use up the whole side between them.
    near(
        extruded("IFCROUNDEDRECTANGLEPROFILEDEF(.AREA.,$,$,20.,20.,10.)"),
        PI * 100.0 * 100.0,
        2e-2,
    );

    // An arch: a line and the half circle over it, whose ends are given as angles.
    let arch = body(
        "#10=IFCEXTRUDEDAREASOLID(#11,$,#7,10.);\n#11=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#12);\n#12=IFCCOMPOSITECURVE((#13,#14),.F.);\n\
         #13=IFCCOMPOSITECURVESEGMENT(.CONTINUOUS.,.T.,#15);\n#14=IFCCOMPOSITECURVESEGMENT(.CONTINUOUS.,.T.,#16);\n#15=IFCPOLYLINE((#17,#18));\n\
         #16=IFCTRIMMEDCURVE(#19,(IFCPARAMETERVALUE(0.)),(IFCPARAMETERVALUE(3.14159265358979)),.T.,.PARAMETER.);\n\
         #17=IFCCARTESIANPOINT((-50.,0.));\n#18=IFCCARTESIANPOINT((50.,0.));\n#19=IFCCIRCLE(#23,50.);\n#23=IFCAXIS2PLACEMENT2D(#24,$);\n\
         #24=IFCCARTESIANPOINT((0.,0.));\n",
    );
    near(volume(&arch.mesh), PI * 2500.0 / 2.0 * 10.0, 5e-3);
}

#[test]
fn turned_and_piped_solids_have_their_volume() {
    let ring = body(
        "#10=IFCREVOLVEDAREASOLID(#11,$,#12,6.28318530717959);\n#11=IFCCIRCLEPROFILEDEF(.AREA.,$,#13,5.);\n#12=IFCAXIS1PLACEMENT(#14,#15);\n\
         #13=IFCAXIS2PLACEMENT2D(#16,$);\n#14=IFCCARTESIANPOINT((0.,0.,0.));\n#15=IFCDIRECTION((0.,1.,0.));\n#16=IFCCARTESIANPOINT((40.,0.));\n",
    );
    near(volume(&ring.mesh), 2.0 * PI * 40.0 * PI * 25.0, 3e-2);
    let pipe = "#11=IFCPOLYLINE((#12,#13,#14));\n#12=IFCCARTESIANPOINT((0.,0.,0.));\n#13=IFCCARTESIANPOINT((100.,0.,0.));\n\
                #14=IFCCARTESIANPOINT((100.,60.,0.));\n";
    let length = |ends: &str| {
        volume(&body(&format!("#10=IFCSWEPTDISKSOLID(#11,4.,3.,{ends});\n{pipe}")).mesh)
            / (PI * 7.0)
    };
    near(length("$,$"), 160.0, 3e-2);
    // From the middle of the first piece to the middle of the second.
    near(length("0.5,1.5"), 80.0, 3e-2);
    // Programs also write nought to one, or numbers past the end, for the whole.
    near(length("0.,1."), 160.0, 3e-2);
    near(length("0.,160."), 160.0, 3e-2);
}

/// A wall 1000 x 200 x 500 that starts at the origin.
const WALL: [f64; 3] = [1000.0, 200.0, 500.0];

#[test]
fn cuts_and_openings_take_their_volume_away() {
    let clipped = body(&format!(
        "#10=IFCBOOLEANCLIPPINGRESULT(.DIFFERENCE.,#30,#11);\n#11=IFCHALFSPACESOLID(#12,.F.);\n#12=IFCPLANE(#13);\n\
         #13=IFCAXIS2PLACEMENT3D(#14,#7,$);\n#14=IFCCARTESIANPOINT((0.,0.,300.));\n{}",
        block(30, [0.0; 3], WALL)
    ));
    near(volume(&clipped.mesh), 1000.0 * 200.0 * 300.0, 1e-9);
    // Cutting leaves no splinters: a box is a box.
    assert_eq!(
        clipped.mesh.faces().len(),
        12,
        "{:?}",
        clipped.mesh.vertices()
    );

    // An opening that ends just where the wall does, and one that rounding left a hair short.
    for (from, depth) in [(0.0, 200.0), (0.05, 199.9)] {
        let lines = format!(
            "#20=IFCWALL('w',$,'Wall',$,$,#2,#21,$,$);\n#21=IFCPRODUCTDEFINITIONSHAPE($,$,(#22));\n#22=IFCSHAPEREPRESENTATION($,'Body','CSG',(#10));\n\
             #23=IFCOPENINGELEMENT('o',$,'Hole',$,$,#2,#24,$,.OPENING.);\n#24=IFCPRODUCTDEFINITIONSHAPE($,$,(#25));\n\
             #25=IFCSHAPEREPRESENTATION($,'Body','CSG',(#30));\n#26=IFCRELVOIDSELEMENT('v',$,$,$,#20,#23);\n{}{}",
            block(10, [0.0; 3], WALL),
            block(30, [300.0, from, 100.0], [200.0, depth, 200.0]),
        );
        let r = read(&file(MM, &lines));
        assert_eq!(r.objects.len(), 1);
        near(
            volume(&r.objects[0].mesh),
            1e8 - 200.0 * 200.0 * 200.0,
            1e-9,
        );
        assert!(r.notes[0].contains("1 IfcOpeningElement"), "{:?}", r.notes);
        let only = IfcOptions {
            only: vec!["openingelement".into()],
            ..Default::default()
        };
        let r = read_ifc(&file(MM, &lines), &only).unwrap();
        assert_eq!(
            (r.objects[0].name.as_str(), r.objects[0].kind.as_str()),
            ("Hole", "IfcOpeningElement")
        );
    }
}

#[test]
fn many_holes_close_and_stay_small() {
    let plate = Mesh::box_centered(DVec3::ZERO, DVec3::new(1000.0, 1000.0, 20.0)).unwrap();
    let mut left = 1000.0 * 1000.0 * 20.0;
    let mut tools = Vec::new();
    for i in 0..100 {
        let at = DVec3::new(
            (i % 10) as f64 * 90.0 - 405.0,
            (i / 10) as f64 * 90.0 - 405.0,
            -10.0,
        );
        let hole = Mesh::cylinder(at, 20.0, 20.0, 16).unwrap();
        left -= faces::volume(&hole);
        tools.push(hole);
    }
    let (out, failed) = booleans::take_away(plate, &tools);
    let out = out.unwrap();
    assert_eq!(failed, 0);
    near(volume(&out), left, 1e-9);
    // Two rims of 16 for each hole, and as many sides.
    assert!(
        out.faces().len() <= 100 * 16 * 6 + 12,
        "{}",
        out.faces().len()
    );
}

#[test]
fn copies_are_placed_scaled_and_mirrored() {
    let copy = body(&format!(
        "#10=IFCMAPPEDITEM(#30,#40);\n#30=IFCREPRESENTATIONMAP(#3,#31);\n#31=IFCSHAPEREPRESENTATION($,'Body','CSG',(#32));\n\
         #40=IFCCARTESIANTRANSFORMATIONOPERATOR3DNONUNIFORM(#41,$,#42,2.,$,1.,3.);\n#41=IFCDIRECTION((-1.,0.,0.));\n#42=IFCCARTESIANPOINT((10.,0.,0.));\n{}",
        block(32, [0.0; 3], [5.0, 6.0, 7.0])
    ));
    // Twice as wide and three times as high.
    near(volume(&copy.mesh), 5.0 * 6.0 * 7.0 * 6.0, 1e-9);
    let b = copy.mesh.bbox().unwrap();
    assert!(
        (b.min[0] - 0.0).abs() < 1e-9 && (b.max[0] - 10.0).abs() < 1e-9,
        "{b:?}"
    );
}

/// A cylinder of radius 10 and height 30 as an `IfcAdvancedBrep` (#10), its side in two halves.
const CYLINDER: &str = "#10=IFCADVANCEDBREP(#11);\n#11=IFCCLOSEDSHELL((#12,#13,#14,#15));\n\
    #12=IFCADVANCEDFACE((#16),#80,.T.);\n#13=IFCADVANCEDFACE((#17),#80,.T.);\n#14=IFCADVANCEDFACE((#18),#81,.F.);\n#15=IFCADVANCEDFACE((#19),#82,.T.);\n\
    #16=IFCFACEOUTERBOUND(#30,.T.);\n#17=IFCFACEOUTERBOUND(#31,.T.);\n#18=IFCFACEOUTERBOUND(#32,.T.);\n#19=IFCFACEOUTERBOUND(#33,.T.);\n\
    #30=IFCEDGELOOP((#40,#41,#42,#43));\n#31=IFCEDGELOOP((#44,#45,#46,#47));\n#32=IFCEDGELOOP((#48,#49));\n#33=IFCEDGELOOP((#50,#51));\n\
    #40=IFCORIENTEDEDGE(*,*,#60,.T.);\n#41=IFCORIENTEDEDGE(*,*,#65,.T.);\n#42=IFCORIENTEDEDGE(*,*,#62,.F.);\n#43=IFCORIENTEDEDGE(*,*,#64,.F.);\n\
    #44=IFCORIENTEDEDGE(*,*,#61,.T.);\n#45=IFCORIENTEDEDGE(*,*,#64,.T.);\n#46=IFCORIENTEDEDGE(*,*,#63,.F.);\n#47=IFCORIENTEDEDGE(*,*,#65,.F.);\n\
    #48=IFCORIENTEDEDGE(*,*,#61,.F.);\n#49=IFCORIENTEDEDGE(*,*,#60,.F.);\n#50=IFCORIENTEDEDGE(*,*,#62,.T.);\n#51=IFCORIENTEDEDGE(*,*,#63,.T.);\n\
    #60=IFCEDGECURVE(#70,#71,#83,.T.);\n#61=IFCEDGECURVE(#71,#70,#83,.T.);\n#62=IFCEDGECURVE(#72,#73,#84,.T.);\n#63=IFCEDGECURVE(#73,#72,#84,.T.);\n\
    #64=IFCEDGECURVE(#70,#72,#85,.T.);\n#65=IFCEDGECURVE(#71,#73,#86,.T.);\n\
    #70=IFCVERTEXPOINT(#74);\n#71=IFCVERTEXPOINT(#75);\n#72=IFCVERTEXPOINT(#76);\n#73=IFCVERTEXPOINT(#77);\n\
    #74=IFCCARTESIANPOINT((10.,0.,0.));\n#75=IFCCARTESIANPOINT((-10.,0.,0.));\n#76=IFCCARTESIANPOINT((10.,0.,30.));\n#77=IFCCARTESIANPOINT((-10.,0.,30.));\n\
    #80=IFCCYLINDRICALSURFACE(#3,10.);\n#81=IFCPLANE(#3);\n#82=IFCPLANE(#87);\n#83=IFCCIRCLE(#3,10.);\n#84=IFCCIRCLE(#87,10.);\n\
    #85=IFCLINE(#74,#89);\n#86=IFCLINE(#75,#89);\n#87=IFCAXIS2PLACEMENT3D(#88,$,$);\n#88=IFCCARTESIANPOINT((0.,0.,30.));\n#89=IFCVECTOR(#7,1.);\n";

#[test]
fn curved_faces_close_and_can_come_as_exact_solids() {
    let exact_volume = PI * 100.0 * 30.0;
    let text = file(MM, &format!("{PROXY}{CYLINDER}"));
    for (tolerance, share) in [(0.1, 2e-2), (0.001, 2e-4)] {
        let r = read_ifc(
            &text,
            &IfcOptions {
                tolerance,
                exact: true,
                ..Default::default()
            },
        )
        .unwrap();
        near(volume(&r.objects[0].mesh), exact_volume, share);
        assert_eq!(r.objects[0].solids.len(), 1, "{:?}", r.notes);
        near(
            volume(&r.objects[0].solids[0].to_mesh(tolerance).unwrap()),
            exact_volume,
            share,
        );
    }
    // A face written the wrong way round changes nothing.
    let turned = text.replace(
        "#17=IFCFACEOUTERBOUND(#31,.T.)",
        "#17=IFCFACEOUTERBOUND(#31,.F.)",
    );
    near(volume(&read(&turned).objects[0].mesh), exact_volume, 2e-2);
}

#[test]
fn a_face_round_a_ball_needs_no_seam() {
    // Half a ball: a flat disc, and a dome with nothing but its rim for an edge.
    let dome = body(
        "#10=IFCADVANCEDBREP(#11);\n#11=IFCCLOSEDSHELL((#12,#13));\n#12=IFCADVANCEDFACE((#14),#30,.T.);\n#13=IFCADVANCEDFACE((#15),#31,.F.);\n\
         #14=IFCFACEOUTERBOUND(#16,.T.);\n#15=IFCFACEOUTERBOUND(#17,.T.);\n#16=IFCEDGELOOP((#18));\n#17=IFCEDGELOOP((#19));\n\
         #18=IFCORIENTEDEDGE(*,*,#32,.T.);\n#19=IFCORIENTEDEDGE(*,*,#32,.F.);\n#30=IFCSPHERICALSURFACE(#3,10.);\n#31=IFCPLANE(#3);\n\
         #32=IFCEDGECURVE(#33,#33,#34,.T.);\n#33=IFCVERTEXPOINT(#35);\n#34=IFCCIRCLE(#3,10.);\n#35=IFCCARTESIANPOINT((10.,0.,0.));\n",
    );
    near(volume(&dome.mesh), 2.0 / 3.0 * PI * 1000.0, 3e-2);
    near(dome.mesh.bbox().unwrap().max[2], 10.0, 1e-9);
}

#[test]
fn what_is_not_read_is_named() {
    let lines = format!(
        "{PROXY}#30=IFCBUILDINGELEMENTPROXY('id30',$,'Bent rail',$,$,#2,#31,$,$);\n#31=IFCPRODUCTDEFINITIONSHAPE($,$,(#32));\n\
         #32=IFCSHAPEREPRESENTATION($,'Body','Any',(#33));\n#33=IFCSECTIONEDSPINE($,$,$);\n{}",
        block(10, [0.0; 3], [1.0; 3])
    );
    let r = read(&file(MM, &lines));
    assert_eq!(r.objects.len(), 1);
    assert!(
        r.notes[0].contains("'Bent rail'") && r.notes[0].contains("IfcSectionedSpine"),
        "{:?}",
        r.notes
    );

    let why = |text: &str| {
        read_ifc(text, &IfcOptions::default())
            .unwrap_err()
            .to_string()
    };
    assert!(why("hello").contains("ISO-10303-21"));
    assert!(why("<ifcXML/>").contains("XML"));
    assert!(why("PK\u{3}\u{4}").contains("unpack"));
    assert!(
        why(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\nENDSEC;\n"
        )
        .contains("import_step")
    );
    assert!(why(&file(MM, "")).contains("no objects"));
    assert!(
        !is_ifc("ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));")
            && is_ifc(&file(MM, ""))
    );
    for bad in [0.0, f64::NAN] {
        assert!(
            read_ifc(
                &file(MM, ""),
                &IfcOptions {
                    tolerance: bad,
                    ..Default::default()
                }
            )
            .is_err()
        );
    }
}

#[test]
fn broken_files_end_in_an_error_or_a_note() {
    let whole = file(MM, &format!("{PROXY}{CYLINDER}"));
    // Cut short anywhere, with a reference turned to another line, or one that points to itself.
    for cut in (0..whole.len()).step_by(97) {
        let _ = read_ifc(&whole[..cut], &IfcOptions::default());
    }
    for id in 10..90 {
        for other in [2, 11, 60, 999] {
            let text = whole
                .replace(&format!("#{id})"), &format!("#{other})"))
                .replace(&format!("#{id},"), &format!("#{other},"));
            let _ = read_ifc(&text, &IfcOptions::default());
        }
    }
    let _ = read_ifc(
        &file(
            MM,
            &format!("{PROXY}#10=IFCBOOLEANRESULT(.UNION.,#10,#10);\n"),
        ),
        &IfcOptions::default(),
    );
    let _ = read_ifc(
        &file(
            MM,
            &format!("{PROXY}#10=IFCMAPPEDITEM(#30,#30);\n#30=IFCREPRESENTATIONMAP(#3,#22);\n"),
        ),
        &IfcOptions::default(),
    );
    // Cyclic oriented edges and trimmed curves on a curved face stop cleanly rather than looping.
    let cyclic_edge = format!(
        "{PROXY}#10=IFCADVANCEDBREP(#11);\n#11=IFCCLOSEDSHELL((#12));\n\
         #12=IFCADVANCEDFACE((#13),#14,.T.);\n#13=IFCFACEOUTERBOUND(#15,.T.);\n\
         #14=IFCPLANE(#3);\n#15=IFCEDGELOOP((#16));\n#16=IFCORIENTEDEDGE(*,*,#16,.T.);\n"
    );
    let _ = read_ifc(
        &file(MM, &cyclic_edge),
        &IfcOptions {
            exact: true,
            ..Default::default()
        },
    );
    let cyclic_curve = format!(
        "{PROXY}#10=IFCADVANCEDBREP(#11);\n#11=IFCCLOSEDSHELL((#12));\n\
         #12=IFCADVANCEDFACE((#13),#14,.T.);\n#13=IFCFACEOUTERBOUND(#15,.T.);\n\
         #14=IFCPLANE(#3);\n#15=IFCEDGELOOP((#16));\n#16=IFCORIENTEDEDGE(*,*,#17,.T.);\n\
         #17=IFCEDGECURVE(#18,#18,#19,.T.);\n#18=IFCVERTEXPOINT(#4);\n\
         #19=IFCTRIMMEDCURVE(#19,(IFCPARAMETERVALUE(0.)),(IFCPARAMETERVALUE(1.)),.T.,.PARAMETER.);\n"
    );
    let _ = read_ifc(
        &file(MM, &cyclic_curve),
        &IfcOptions {
            exact: true,
            ..Default::default()
        },
    );
}

#[test]
fn names_are_written_as_people_write_them() {
    for name in [
        "IfcBuildingElementProxy",
        "IfcAudioVisualAppliance",
        "IfcWallStandardCase",
        "IfcOpeningElement",
        "IfcSurfaceOfLinearExtrusion",
    ] {
        assert_eq!(proper_name(&name.to_uppercase()), name);
    }
}

#[test]
fn what_locust_writes_comes_back() {
    let steel = Material {
        name: "S355".into(),
        kind: MaterialKind::Steel,
        density_kg_m3: 7850.0,
        e_modulus_pa: Some(210e9),
        yield_pa: None,
    };
    let member = |key: &str, kind, a: [f64; 3], b: [f64; 3], shape: &str| BuildingMember {
        ends: [a.into(), b.into()],
        up: DVec3::Z,
        shape: shape.parse().unwrap(),
        material: steel.clone(),
        kind,
        name: None,
        key: key.into(),
    };
    let hall = Building {
        unit_m: 1.0,
        members: vec![
            member(
                "0",
                MemberKind::Column,
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 3.5],
                "box 150x150x6",
            ),
            member(
                "1",
                MemberKind::Beam,
                [0.0, 0.0, 3.5],
                [6.0, 0.0, 3.5],
                "i_beam 120x240x6.2x9.8",
            ),
            member(
                "2",
                MemberKind::Brace,
                [0.0, 0.0, 0.0],
                [6.0, 0.0, 3.5],
                "tube 60.3x4",
            ),
        ],
        ..Default::default()
    };
    let mut text = Vec::new();
    write_ifc(&hall, "Test hall", &mut text).unwrap();
    let r = read(std::str::from_utf8(&text).unwrap());
    let kinds: Vec<&str> = r.objects.iter().map(|o| o.kind.as_str()).collect();
    assert_eq!(kinds, ["IfcColumn", "IfcBeam", "IfcMember"]);
    assert!(r.objects.iter().all(|o| o.materials == ["S355"]));
    near(
        volume(&r.objects[0].mesh),
        (150.0 * 150.0 - 138.0 * 138.0) * 3500.0,
        1e-9,
    );
    near(
        volume(&r.objects[1].mesh),
        (2.0 * 120.0 * 9.8 + (240.0 - 19.6) * 6.2) * 6000.0,
        1e-9,
    );
    near(
        volume(&r.objects[2].mesh),
        PI * (30.15f64.powi(2) - 26.15f64.powi(2)) * 6000.0f64.hypot(3500.0),
        1e-2,
    );
}
