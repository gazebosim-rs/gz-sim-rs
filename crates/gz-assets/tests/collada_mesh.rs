// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_assets::mesh::{Material, MeshError, Painted, load, load_painted, load_visible};
use sdformat::{Mesh, MeshOptimization, Source};
use std::{fs, path::Path};

/// Before the effects, which may show the image.
const IMAGE: &str = "<library_images><image id='i'><init_from>steel.png</init_from></image></library_images><library_effects>";

const PLAIN: &str = "<library_effects><effect id='e'><profile_COMMON><technique sid='common'>\
    <SHADE><emission><color>0.1 0 0 1</color></emission><diffuse><color>0.2 0.4 0.6 1</color></diffuse>\
    <specular><color>0 0.5 2 1</color></specular></SHADE></technique></profile_COMMON></effect></library_effects>\
    <library_materials><material id='m' name='steel'><instance_effect url='#e'/></material></library_materials>";
const NODE: &str = "<node id='n' name='n'><matrix>1 0 0 1000 0 1 0 0 0 0 1 0 0 0 0 1</matrix><node>SHIFT\
    <instance_geometry url='#g'><bind_material><technique_common><instance_material symbol='s' target='#m'/>\
    </technique_common></bind_material></instance_geometry></node></node>";

/// A square of 1 m by 2 m in millimetres, 1 m along x, with a triangle 1 m above it.
fn document(shade: &str, nodes: &str) -> String {
    let effects = PLAIN.replace("SHADE", shade);
    format!(
        "<?xml version='1.0'?><COLLADA xmlns='http://www.collada.org/2005/11/COLLADASchema' version='1.4.1'>\
         <asset><unit name='millimeter' meter='0.001'/><up_axis>Y_UP</up_axis></asset>{effects}\
         <library_geometries><geometry id='g'><mesh><source id='p'><float_array id='a' count='21'>\
         0 0 0 1000 0 0 1000 2000 0 0 2000 0 0 0 1000 1000 0 1000 1000 2000 1000</float_array><technique_common>\
         <accessor source='#a' count='7' stride='3'><param name='X' type='float'/><param name='Y' type='float'/>\
         <param name='Z' type='float'/></accessor></technique_common></source><vertices id='v'>\
         <input semantic='POSITION' source='#p'/></vertices><polylist material='s' count='1'>\
         <input semantic='VERTEX' source='#v' offset='0'/><vcount>4</vcount><p>0 1 2 3</p></polylist>\
         <triangles count='1'><input semantic='VERTEX' source='#v' offset='0'/><p>4 5 6</p></triangles>\
         </mesh></geometry></library_geometries><library_visual_scenes><visual_scene id='scene'>{nodes}\
         </visual_scene></library_visual_scenes><scene><instance_visual_scene url='#scene'/></scene></COLLADA>"
    )
}

fn scene(shift: &str) -> String {
    document("phong", &NODE.replace("SHIFT", shift))
}

struct File(tempfile::TempDir);

impl File {
    fn new(text: &str) -> Self {
        let root = tempfile::tempdir().expect("fixture");
        fs::write(root.path().join("shape.dae"), text).expect("Collada");
        Self(root)
    }
    fn path(&self) -> std::path::PathBuf {
        self.0.path().join("shape.dae")
    }
    fn solid(&self, scale: [f64; 3]) -> Result<Vec<[[f64; 3]; 3]>, MeshError> {
        let source = url::Url::from_file_path(self.0.path().join("world.sdf")).expect("URL");
        let mesh = load(&Mesh {
            uri: "shape.dae".into(),
            source: Source {
                uri: source.into(),
                line: 1,
                column: 1,
            },
            scale,
            submesh: String::new(),
            center_submesh: false,
            optimization: MeshOptimization::None,
            convex_decomposition: None,
        })?;
        let corner = |index: u32| mesh.vertices[index as usize];
        Ok(mesh.triangles.iter().map(|face| face.map(corner)).collect())
    }
}

fn near(actual: &[[[f64; 3]; 3]], expected: &[[[f64; 3]; 3]]) {
    assert_eq!(actual.len(), expected.len(), "{actual:?}");
    let values = |faces: &[[[f64; 3]; 3]]| faces.as_flattened().as_flattened().to_vec();
    for (a, b) in values(actual).iter().zip(values(expected)) {
        assert!((a - b).abs() < 1e-6, "{actual:?} {expected:?}");
    }
}

/// The unit scales the whole scene, and the up axis changes nothing.
#[test]
fn a_collision_has_the_triangles_of_every_node() {
    let square = [
        [[1., 0., 0.], [2., 0., 0.], [2., 2., 0.]],
        [[1., 0., 0.], [2., 2., 0.], [1., 2., 0.]],
        [[1., 0., 1.], [2., 0., 1.], [2., 2., 1.]],
    ];
    near(
        &File::new(&scene("")).solid([1.; 3]).expect("mesh"),
        &square,
    );
    let half = square.map(|face| face.map(|[x, y, z]| [0.5 * x, y, 3.0 * z]));
    near(
        &File::new(&scene("")).solid([0.5, 1., 3.]).expect("mesh"),
        &half,
    );
    // A mirrored one keeps its outside.
    let mirrored = square.map(|face| {
        let [a, b, c] = face.map(|[x, y, z]| [x, -y, z]);
        [a, c, b]
    });
    let file = File::new(&scene("<scale>1 -1 1</scale>"));
    near(&file.solid([1.; 3]).expect("mesh"), &mirrored);
    // Twice in the scene is twice there.
    let nodes = NODE.replace("SHIFT", "")
        + &NODE
            .replace("SHIFT", "<translate>0 0 500</translate>")
            .replace("'n'", "'o'");
    let both = File::new(&document("phong", &nodes))
        .solid([1.; 3])
        .expect("mesh");
    near(&both[..3], &square);
    near(
        &both[3..],
        &square.map(|face| face.map(|[x, y, z]| [x, y, z + 0.5])),
    );
}

#[test]
fn an_image_shows_each_material_of_the_scene() {
    let paint = |shade: &str| {
        let file = File::new(&document(shade, &NODE.replace("SHIFT", "")));
        let painted = load_painted(&file.path());
        painted.map(|painted| {
            painted
                .parts
                .into_iter()
                .map(|part| (part.material, part.mesh.triangles.len()))
                .collect::<Vec<_>>()
        })
    };
    // Gazebo shows a surface without a material in a white that glows.
    let white = Material {
        diffuse: [1.; 3],
        specular: [0.; 3],
        emissive: [1.; 3],
        roughness: 0.5,
    };
    let steel = Material {
        diffuse: [0.2, 0.4, 0.6],
        specular: [0., 0.5, 1.],
        emissive: [0.1, 0., 0.],
        roughness: 0.5,
    };
    assert_eq!(paint("phong").expect("parts"), [(white, 1), (steel, 2)]);
    assert_eq!(paint("blinn").expect("parts"), [(white, 1), (steel, 2)]);
    // It reads no specular color there.
    let matte = Material {
        specular: [0.; 3],
        ..steel
    };
    assert_eq!(paint("lambert").expect("parts"), [(white, 1), (matte, 2)]);
    let error = paint("constant").expect_err("constant");
    assert!(
        error.0.contains("steel") && error.0.contains("constant"),
        "{error}"
    );
}

/// Two nodes with one geometry give it different materials.
#[test]
fn each_instance_has_its_own_materials() {
    let node = NODE.replace("SHIFT", "");
    let other = NODE
        .replace("SHIFT", "<translate>0 0 5000</translate>")
        .replace("'n'", "'o'")
        .replace("#m", "#m2");
    let text = document("phong", &(node + &other))
        .replace(
            "</library_effects>",
            "<effect id='e2'><profile_COMMON><technique sid='common'><lambert><diffuse><color>1 0 0 1</color>\
             </diffuse></lambert></technique></profile_COMMON></effect></library_effects>",
        )
        .replace(
            "</library_materials>",
            "<material id='m2'><instance_effect url='#e2'/></material></library_materials>",
        );
    let painted = load_painted(&File::new(&text).path()).expect("parts");
    let seen: Vec<_> = painted
        .parts
        .iter()
        .map(|Painted { material, mesh, .. }| {
            let mut heights: Vec<_> = mesh.vertices.iter().map(|[_, _, z]| z.round()).collect();
            heights.dedup();
            (material.diffuse, mesh.triangles.len(), heights)
        })
        .collect();
    let expected = [
        ([1.; 3], 2, vec![1., 6.]),
        ([0.2, 0.4, 0.6], 2, vec![0.]),
        ([1., 0., 0.], 2, vec![5.]),
    ];
    assert_eq!(seen, expected);
}

#[test]
fn what_an_image_cannot_show_is_refused_but_collides() {
    let refuse = |text: &str, from: &str, to: &str, why: &str| {
        assert!(text.contains(from));
        let file = File::new(&text.replace(from, to));
        let error = load_painted(&file.path()).expect_err(why);
        assert!(error.0.contains(why), "{error}");
        assert_eq!(file.solid([1.; 3]).expect(why).len(), 3);
        assert_eq!(load_visible(&file.path()).expect(why).triangles.len(), 3);
    };
    refuse(
        &scene(""),
        "</phong>",
        "<transparent opaque='A_ONE'><color>1 1 1 0.5</color></transparent></phong>",
        "transparency",
    );
    let cutout =
        "<transparent opaque='A_ONE'><texture texture='i' texcoord='UV'/></transparent></phong>";
    let text = scene("").replace("<library_effects>", IMAGE);
    refuse(
        &text,
        "<color>0.2 0.4 0.6 1</color>",
        "<texture texture='i' texcoord='UV'/>",
        "no coordinates",
    );
    refuse(&text, "</phong>", cutout, "transparency");
    refuse(&text, "0.2 0.4 0.6 1", "nan 0.4 0.6 1", "not finite");
}

/// It shows alone, without the diffuse color, and up in the file is up in the image.
#[test]
fn a_texture_has_the_place_of_each_corner() {
    let places = "<source id='t'><float_array id='b' count='8'>0 0 1 0 1 0.75 0 0.75</float_array><technique_common>\
        <accessor source='#b' count='4' stride='2'><param name='S' type='float'/><param name='T' type='float'/></accessor>\
        </technique_common></source><vertices id='v'>";
    let paint = |shift: &str, places: &str| {
        let text = scene(shift)
            .replace("<library_effects>", IMAGE)
            .replace("<color>0.2 0.4 0.6 1</color>", "<texture texture='i' texcoord='UV'/>")
            .replace("<vertices id='v'>", places)
            .replace(
                "<vcount>4</vcount><p>0 1 2 3</p>",
                "<input semantic='TEXCOORD' source='#t' offset='1'/><vcount>4</vcount><p>0 0 1 1 2 2 3 3</p>",
            );
        let file = File::new(&text);
        image::RgbaImage::from_pixel(1, 1, image::Rgba([1, 2, 3, 255]))
            .save(file.0.path().join("steel.png"))
            .expect("image");
        load_painted(&file.path())
    };
    let error = paint("", &places.replace("0.75", "1e40")).expect_err("infinite");
    assert!(error.0.contains("coordinate must be finite"), "{error}");
    for (shift, mirrored) in [("", false), ("<scale>1 -1 1</scale>", true)] {
        let painted = paint(shift, places).expect("parts");
        let [white, steel] = &painted.parts[..] else {
            panic!("two materials")
        };
        assert!(white.texture.is_none());
        assert_eq!(steel.material.diffuse, [1.0; 3]);
        let texture = steel.texture.as_ref().expect("texture");
        assert_eq!(painted.images[texture.image].rgba, [1, 2, 3, 255]);
        assert_eq!(texture.coordinates.len(), 4);
        for ([x, y, _], place) in steel.mesh.vertices.iter().zip(&texture.coordinates) {
            let up = if mirrored { -y } else { *y };
            let expected = [x - 1.0, 1.0 - 0.375 * up];
            for (actual, expected) in place.iter().zip(expected) {
                assert!((f64::from(*actual) - expected).abs() < 1e-6, "{place:?}");
            }
        }
    }
}

#[test]
fn a_scene_that_cannot_be_read_whole_is_refused() {
    let refuse = |text: &str, why: &str| {
        let file = File::new(text);
        let errors = [file.solid([1.; 3]).err(), load_painted(&file.path()).err()];
        for error in errors.map(|error| error.expect(why)) {
            assert!(error.0.contains(why), "{error}");
        }
    };
    refuse("not XML", "Collada");
    refuse(&document("phong", ""), "no triangles");
    let flat = scene("<scale>1 1 0</scale>");
    refuse(&flat, "nonsingular");
    let skinned = scene("").replace(
        "<instance_geometry",
        "<instance_controller url='#c'/><instance_geometry",
    );
    refuse(&skinned, "skinned");
    // Few bytes ask for many triangles.
    let mut library = NODE.replace("SHIFT", "").replace("'n'", "'n0'");
    for level in 1..16 {
        let below = format!("<instance_node url='#n{}'/>", level - 1).repeat(2);
        library += &format!("<node id='n{level}'>{below}</node>");
    }
    let many = document("phong", "<instance_node url='#n15'/>")
        .replace(
            "<library_visual_scenes>",
            &format!("<library_nodes>{library}</library_nodes><library_visual_scenes>"),
        )
        .replace(
            "<instance_node url='#n15'/></visual_scene>",
            "<node><instance_node url='#n15'/></node></visual_scene>",
        )
        .replace("material='s' count='1'", "material='s' count='8'")
        .replace(
            "<vcount>4</vcount><p>0 1 2 3</p>",
            &format!(
                "<vcount>{}</vcount><p>{}</p>",
                "4 ".repeat(8),
                "0 1 2 3 ".repeat(8)
            ),
        );
    let error = File::new(&many).solid([1.; 3]).expect_err("many");
    assert!(error.0.contains("exceeds 262144 triangles"), "{error}");
}

/// An STL has none, and must not be read as another format.
#[test]
fn only_files_with_materials_are_painted() {
    let error = load_painted(Path::new("/shape.stl")).expect_err("no file");
    assert!(error.0.contains("No such file"), "{error}");
    let file = File::new("solid s\nendsolid s\n");
    let path = file.0.path().join("shape.stl");
    fs::rename(file.path(), &path).expect("STL");
    let error = load_painted(&path).expect_err("no materials");
    assert!(error.0.contains("no materials"), "{error}");
}
