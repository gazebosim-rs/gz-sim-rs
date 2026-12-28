// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_assets::mesh::{
    Material, decode_obj, decode_stl, load, load_painted, obj_visual_glb, stl_visual_glb,
};
use sdformat::{Mesh, MeshOptimization, Source};
use std::fs;

const OBJ: &[u8] = include_bytes!("../../../examples/meshes/m16-asymmetric.obj");
const STL: &[u8] = include_bytes!("../../../examples/meshes/m14-asymmetric-ascii.stl");
const TRIANGLE: &str = "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n";
fn input(root: &std::path::Path, uri: &str, scale: [f64; 3]) -> Mesh {
    Mesh {
        uri: uri.into(),
        scale,
        submesh: String::new(),
        center_submesh: false,
        optimization: MeshOptimization::None,
        convex_decomposition: None,
        source: Source {
            uri: url::Url::from_file_path(root.join("world.sdf"))
                .expect("absolute fixture")
                .into(),
            line: 1,
            column: 1,
        },
    }
}

#[test]
fn obj_indices_groups_and_attributes_preserve_geometry_without_importing_shading() {
    let expected = decode_stl(STL).expect("accepted tetrahedron");
    let actual = decode_obj(OBJ).expect("OBJ tetrahedron");
    assert_eq!(actual.vertices, expected.vertices);
    assert_eq!(actual.triangles, expected.triangles);
    assert_eq!(
        obj_visual_glb(OBJ).expect("OBJ visual"),
        stl_visual_glb(STL).expect("STL visual unchanged")
    );
    let alternate = b"  # inline comments and CRLF are admitted\r\nv -0 0 0\nv 0 2 0\nv 1 0 0\nv 0 0 3\nvt 0 0\nvt 1 0\nvt 0 1\nvt 1 1\nvn 1 0 0\ng first\ns 1\nf -4//-1 -3//-1 -2//-1 # base\nf 1/1/1 3/3/1 4/4/1\ng second\nf 1/1 4/4 2/2\nf 3 2 4\n";
    let actual = decode_obj(alternate).expect("relative and all approved corner forms");
    assert_eq!(actual.vertices, expected.vertices);
    assert_eq!(actual.triangles, expected.triangles);
    assert_eq!(
        obj_visual_glb(alternate).expect("recomputed visual"),
        obj_visual_glb(OBJ).expect("same geometry")
    );
    assert_eq!(actual.vertices[0][0].to_bits(), 0.0_f64.to_bits());
}

#[test]
fn obj_visual_round_trip_and_nonuniform_scale_use_one_f32_backed_geometry() {
    let root = tempfile::tempdir().expect("fixture");
    fs::write(root.path().join("shape.obj"), OBJ).expect("OBJ");
    let glb = obj_visual_glb(OBJ).expect("generated GLB");
    let document = gltf::Gltf::from_slice(&glb).expect("maintained glTF reader");
    let primitive = document
        .meshes()
        .next()
        .expect("mesh")
        .primitives()
        .next()
        .expect("primitive");
    let reader = primitive.reader(|_| document.blob.as_deref());
    assert_eq!(
        reader
            .read_positions()
            .expect("positions")
            .collect::<Vec<_>>(),
        vec![[0., 0., 0.], [0., 0., -2.], [1., 0., 0.], [0., 3., 0.]]
    );
    for n in reader.read_normals().expect("geometric normals") {
        assert!((n.into_iter().map(|v| f64::from(v).powi(2)).sum::<f64>() - 1.).abs() < 1e-6);
    }
    fs::write(root.path().join("visual.glb"), glb).expect("GLB");
    let obj = load(&input(root.path(), "shape.obj", [2., 3., 5.])).expect("scaled OBJ");
    let visual =
        load(&input(root.path(), "visual.glb", [2., 3., 5.])).expect("existing visual basis");
    assert_eq!(obj.triangles, visual.triangles);
    for (a, b) in obj
        .vertices
        .iter()
        .flatten()
        .zip(visual.vertices.iter().flatten())
    {
        assert!((a - b).abs() < 1e-12);
    }
    let original = decode_obj(OBJ).expect("unscaled");
    for (point, base) in obj.vertices.iter().zip(original.vertices) {
        assert_eq!(*point, [base[0] * 2., base[1] * 3., base[2] * 5.]);
    }
    for scale in [
        [-1., 1., 1.],
        [0., 1., 1.],
        [f64::NAN; 3],
        [f64::MAX; 3],
        [f64::MIN_POSITIVE; 3],
    ] {
        assert!(load(&input(root.path(), "shape.obj", scale)).is_err());
    }
    assert!(
        decode_obj(b"v 16777216 0 0\nv 16777217 0 0\nv 16777216 1 0\nf 1 2 3\n").is_err(),
        "f32 rounding must not collapse a face silently"
    );
    assert!(decode_obj(b"v 0 0 0\nv 1e-50 0 0\nv 0 1e-50 0\nf 1 2 3\n").is_err());
}

/// Exporters name materials, which do not change the shape of a collision.
#[test]
fn collisions_ignore_the_materials_that_an_obj_names() {
    let root = tempfile::tempdir().expect("fixture");
    let load = |text: &str| {
        fs::write(root.path().join("shape.obj"), text).expect("OBJ");
        load(&input(root.path(), "shape.obj", [1.; 3]))
    };
    let plain = "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 2 3\nf 1 3 4\n";
    let expected = load(plain).expect("plain");
    // There is no such file, and names may have spaces.
    let named = "mtllib ../no such.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nusemtl Red steel\nf 1 2 3\nusemtl\nusemtl#x\nf 1 3 4\n";
    let actual = load(named).expect("materials");
    assert_eq!(actual.vertices, expected.vertices);
    assert_eq!(actual.triangles, expected.triangles);
    assert!(load(&format!("{plain}maplib a.map\n")).is_err());
    // The limits hold for lines that are left out too.
    let long = format!("{plain}usemtl {}\n", "m".repeat(2048));
    assert!(load(&long).is_err());
    let error = obj_visual_glb(named.as_bytes()).expect_err("a visual shows materials");
    assert!(error.0.contains("material"), "{error}");
}

/// Exporters round thin triangles until two corners are one point.
#[test]
fn collisions_leave_out_triangles_without_area_on_edges() {
    let root = tempfile::tempdir().expect("fixture");
    let load = |text: &str| {
        fs::write(root.path().join("shape.obj"), text).expect("OBJ");
        load(&input(root.path(), "shape.obj", [1.; 3]))
    };
    // The last two are the first one after rounding.
    let shape = "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 9\nv -0 0 0\nv 1e-50 0 0\n";
    for thin in ["f 1 5 2", "f 2 1 1", "f 6 2 1", "f 1 1 1"] {
        let text = format!("{shape}{thin}\nf 1 2 3\n");
        let mesh = load(&text).expect(thin);
        assert_eq!(mesh.vertices, [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]]);
        assert_eq!(mesh.triangles, [[0, 1, 2]]);
        assert!(decode_obj(text.as_bytes()).is_err(), "{thin} in a visual");
        assert!(load(&format!("{shape}{thin}\n")).is_err(), "only {thin}");
    }
    // A line that leaves the surface, or a post that coordinates like those of a map
    // round away, would vanish.
    let post = "v 4500000.1 0 0\nv 4500000.2 0 0\nv 4500000.1 0 3\nf 7 8 9\n";
    for lost in ["f 1 5 4\n", post] {
        let error = load(&format!("{shape}{lost}f 1 2 3\n")).expect_err(lost);
        assert!(error.0.contains("not on the surface"), "{error}");
    }
    // Three points in a row are on the surface with their longest side or both others.
    let row = "v 0 0 0\nv 1 0 0\nv 2 0 0\nv 0 1 0\n";
    for on in ["f 1 3 4\n", "f 1 2 4\nf 2 3 4\n"] {
        let expected = load(&format!("{row}{on}")).expect(on);
        for thin in ["f 1 2 3\n", "f 2 3 1\n", "f 3 2 1\n"] {
            let mesh = load(&format!("{row}{on}{thin}")).expect(thin);
            assert_eq!(mesh.vertices, expected.vertices);
            assert_eq!(mesh.triangles, expected.triangles);
        }
    }
    let error = load(&format!("{row}f 1 2 4\nf 1 2 3\n")).expect_err("half a side");
    assert!(error.0.contains("not on the surface"), "{error}");
}

#[test]
fn obj_malformed_and_external_or_nontriangle_syntax_fails_closed() {
    for bytes in [
        b"".as_slice(),
        b"\xff",
        b"# no geometry\n",
        b"v 0\nf 1 1 1\n",
        b"v 0 0 0\0\n",
        b"v 0 0 0\\\n",
    ] {
        assert!(decode_obj(bytes).is_err());
    }
    for directive in [
        "mtllib ../../outside.mtl",
        "mtllib https://example.invalid/model.mtl",
        "usemtl material",
        "l 1 2",
        "p 1",
        "curv 1 2 3",
        "vp 0 0 0",
        "unknown data",
        "v 0 0 0 1",
        "v 0 0 0 1 0 0",
        "vt 0 0 1",
        "vn 0 0 1 extra",
        "s nonsense",
        "s",
        "g",
        "o a b",
        "g ../outside",
    ] {
        let value = format!("{TRIANGLE}{directive}\n");
        assert!(decode_obj(value.as_bytes()).is_err(), "refuse {directive}");
    }
    for face in [
        "f",
        "f 1",
        "f 1 2",
        "f 1 2 3 1",
        "f 0 2 3",
        "f -4 2 3",
        "f 4 2 3",
        "f 9999999999999 2 3",
        "f bad 2 3",
        "f 1/ 2 3",
        "f 1// 2 3",
        "f 1///1 2 3",
        "f /1/1 2 3",
        "f 1/0/1 2/1/1 3/1/1",
        "f 1/2/1 2/1/1 3/1/1",
        "f 1/1/0 2/1/1 3/1/1",
        "f 1/1/-2 2/1/1 3/1/1",
    ] {
        let value = format!("v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0 0\nvn 0 0 1\n{face}\n");
        assert!(decode_obj(value.as_bytes()).is_err(), "refuse {face}");
    }
    assert!(
        decode_obj(b"f 1 2 3\nv 0 0 0\nv 1 0 0\nv 0 1 0\n").is_err(),
        "forward references"
    );
    assert!(decode_obj(b"v 0 0 0\nv 1 0 0\nv 2 0 0\nf 1 2 3\n").is_err());
    for declaration in ["v NaN 0 0", "vt inf 0", "vn 0 1e40 0"] {
        assert!(
            decode_obj(format!("{TRIANGLE}{declaration}\n").as_bytes()).is_err(),
            "even unused {declaration}"
        );
    }
}

#[test]
fn obj_envelopes_bound_eager_parser_input_without_reducing_face_capacity() {
    assert!(decode_obj(&vec![b' '; 16 * 1024 * 1024 + 1]).is_err());
    assert!(decode_obj(format!("#{}\n{TRIANGLE}", "x".repeat(2048)).as_bytes()).is_err());
    assert!(decode_obj(format!("o {}\n{TRIANGLE}", "x".repeat(256)).as_bytes()).is_err());
    for directive in ["v 0 0 0\n", "vt 0 0\n", "vn 0 0 1\n"] {
        let excessive = format!("{}{TRIANGLE}", directive.repeat(131073));
        assert!(decode_obj(excessive.as_bytes()).is_err());
    }
    let prefix = "v 0 0 0\nv 1 0 0\nv 0 1 0\n";
    let at_limit = format!("{prefix}{}", "f 1 2 3\n".repeat(262144));
    let mesh =
        decode_obj(at_limit.as_bytes()).expect("full face budget and only three unique vertices");
    assert_eq!((mesh.vertices.len(), mesh.triangles.len()), (3, 262144));
    assert!(decode_obj(format!("{at_limit}f 1 2 3\n").as_bytes()).is_err());
    let groups = format!("{TRIANGLE}{}", "g x\n".repeat(129));
    assert!(decode_obj(groups.as_bytes()).is_err());
    let grouped = format!(
        "{prefix}{}",
        (0..128)
            .map(|i| format!("g part{i}\nf 1 2 3\n"))
            .collect::<String>()
    );
    assert_eq!(
        decode_obj(grouped.as_bytes())
            .expect("128 bounded models")
            .triangles
            .len(),
        128
    );
    let model_excess = format!(
        "{prefix}f 1 2 3\n{}",
        (0..128)
            .map(|i| format!("g part{i}\nf 1 2 3\n"))
            .collect::<String>()
    );
    assert!(
        decode_obj(model_excess.as_bytes()).is_err(),
        "initial unnamed model counts too"
    );
    let mut vertices = String::new();
    for i in 0..131072 {
        vertices.push_str(&format!("v {i} {} 0\n", i % 2));
    }
    for i in 1..131071 {
        vertices.push_str(&format!("f 1 {} {}\n", i + 1, i + 2));
    }
    let mesh = decode_obj(vertices.as_bytes()).expect("full unique position budget");
    assert_eq!(mesh.vertices.len(), 131072);
}

#[test]
fn obj_local_resource_admission_preserves_options_and_symlink_boundary() {
    let root = tempfile::tempdir().expect("fixture");
    fs::write(root.path().join("shape.obj"), OBJ).expect("OBJ");
    let mut mesh = input(root.path(), "shape.obj", [1.; 3]);
    mesh.submesh = "part".into();
    assert!(load(&mesh).is_err());
    mesh.submesh.clear();
    mesh.center_submesh = true;
    assert!(load(&mesh).is_err());
    mesh.center_submesh = false;
    mesh.optimization = MeshOptimization::ConvexHull;
    assert!(load(&mesh).is_err());
    let mut mesh = input(root.path(), "https://example.invalid/a.obj", [1.; 3]);
    assert!(load(&mesh).is_err());
    mesh.uri = "shape.obj?x=1".into();
    assert!(load(&mesh).is_err());
    fs::create_dir(root.path().join("folder.obj")).expect("directory");
    assert!(load(&input(root.path(), "folder.obj", [1.; 3])).is_err());
    #[cfg(unix)]
    {
        let other = tempfile::tempdir().expect("outside");
        fs::write(other.path().join("shape.obj"), OBJ).expect("outside OBJ");
        std::os::unix::fs::symlink(
            other.path().join("shape.obj"),
            root.path().join("escape.obj"),
        )
        .expect("symlink");
        assert!(load(&input(root.path(), "escape.obj", [1.; 3])).is_err());
    }
}

#[test]
fn an_obj_is_painted_in_the_materials_of_its_file() {
    let root = tempfile::tempdir().expect("fixture");
    fs::create_dir(root.path().join("paint")).expect("directory");
    let shape = root.path().join("shape.obj");
    let paint = |obj: &str, mtl: &str| {
        fs::write(&shape, obj).expect("OBJ");
        fs::write(root.path().join("paint/a.mtl"), mtl).expect("MTL");
        load_painted(&shape).map(|painted| painted.parts)
    };
    let corners = "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\n";
    // The first face has no area and no material, nor has the third any area, and the last is
    // of the first material again.
    let obj = format!(
        "mtllib paint/none.mtl paint/a.mtl\n{corners}o one\nf 1 1 2\nusemtl Red steel\nf 1 2 3\nf 1 1 2\nusemtl glow\nf 2 4 3\no two\nusemtl Red steel\nf 1 3 4\n"
    );
    let mtl = "newmtl unused\nmap_Kd a.png\nnewmtl glow\nKe 0 0.25 3\nPr 0.5\nnewmtl Red steel\nNs 250\nKa 1 1 1\nKd 1 0.5 0\nKs 0.5 0.5 0.25\nd 1\nillum 3\n";
    let parts = paint(&obj, mtl).expect("painted");
    let [glow, steel] = &parts[..] else {
        panic!("{parts:?}")
    };
    let expected = Material {
        diffuse: [1.0, 0.5, 0.0],
        specular: [0.5, 0.5, 0.25],
        emissive: [0.0; 3],
        roughness: 0.0,
    };
    assert_eq!(steel.material, expected);
    let expected = Material {
        diffuse: [0.0; 3],
        specular: [0.0; 3],
        emissive: [0.0, 0.25, 1.0],
        roughness: 0.5,
    };
    assert_eq!(glow.material, expected);
    let origin = [0.0; 3];
    let [x, y, z] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    assert_eq!(glow.mesh.vertices, [x, z, y]);
    assert_eq!(glow.mesh.triangles, [[0, 1, 2]]);
    assert_eq!(steel.mesh.vertices, [origin, x, y, z]);
    assert_eq!(steel.mesh.triangles, [[0, 1, 2], [0, 2, 3]]);

    let one = |material: &str, lines: &str| {
        let obj =
            format!("mtllib paint/none.mtl paint/a.mtl\n{corners}usemtl {material}\nf 1 2 3\n");
        paint(&obj, &format!("newmtl a\n{lines}\n"))
    };
    for lines in [
        "Kd 1 1 1\nTr 0\nPm 0\nKa 0",
        "Tr 1\nd 1",
        "d 1\nTr 1",
        "Pr 0.5 # rough",
        "Kd 1 0 0 # red",
        "map_Kd\nmap_Ka a.png\nillum 2.0\nNs",
        "# caf\u{e9}",
        // No new material.
        "newmtl\nKd 1 1 1",
    ] {
        assert!(one("a", lines).is_ok(), "{lines}");
    }
    // Of materials of one name the first, and names may have `#`, tabs before and spaces.
    let colors = "newmtl a\nKd 0 1 0\nnewmtl a #2\nKd 0 0 1\nnewmtl b\nKd 1";
    for name in ["a", "\ta", "a #2"] {
        let [part] = &one(name, &format!("Kd 1 0 0\n{colors}")).expect(name)[..] else {
            panic!("{name}")
        };
        let blue = f32::from(u8::from(name.contains('#')));
        assert_eq!(part.material.diffuse, [1.0 - blue, 0.0, blue], "{name}");
    }
    for (lines, reason) in [
        ("map_Kd a.png", "no coordinates"),
        ("map_Kd -s 1 1 a.png", "no coordinates"),
        ("map_Pr a.png", "only a diffuse texture"),
        ("norm a.png", "only a diffuse texture"),
        ("d 0.5", "transparency"),
        ("Tr 0.5", "transparency"),
        ("Pm 1", "metal"),
        ("Pr 2", "roughness"),
        ("Pr x", "Pr lacks"),
        ("Kd NaN 0 0", "Kd lacks"),
        ("Kd 1", "Kd lacks"),
        ("Ke a b c", "Ke lacks"),
        ("Pr -0.5", "roughness"),
    ] {
        let error = one("a", lines).expect_err(lines);
        assert!(error.0.contains(reason), "{lines}: {error}");
    }
    let error = one("other", "Kd 1 1 1").expect_err("no such material");
    assert!(error.0.contains("no material \"other\""), "{error}");
    let error = paint(TRIANGLE, "").expect_err("no material");
    assert!(error.0.contains("without a material"), "{error}");

    let library = |name: &str| {
        let obj = format!("mtllib {name}\n{corners}usemtl a\nf 1 2 3\n");
        paint(&obj, "newmtl a\n").expect_err(name).0
    };
    let error = library("none.mtl");
    assert!(error.contains("none.mtl"), "{error}");
    let outside = tempfile::NamedTempFile::new().expect("file");
    let error = library(outside.path().to_str().expect("path"));
    assert!(error.contains("outside its directory"), "{error}");

    let names = format!("mtllib {}\n", "none.mtl ".repeat(200)).repeat(21);
    let error = paint(&format!("{names}{TRIANGLE}"), "").expect_err("too many files");
    assert!(error.0.contains("4096 material files"), "{error}");
    let many = "newmtl a\n".repeat(4097);
    let error = one("a", &many).expect_err("too many materials");
    assert!(error.0.contains("4096 materials"), "{error}");
    // A file counts once, and all of them together are bounded.
    let filler = format!("newmtl a\n#{}\n", " ".repeat(9 << 20));
    let twice = format!("mtllib paint/a.mtl\nmtllib paint/a.mtl\n{corners}usemtl a\nf 1 2 3\n");
    assert!(paint(&twice, &filler).is_ok());
    fs::write(root.path().join("b.mtl"), &filler).expect("MTL");
    let error = paint(&format!("mtllib b.mtl\n{twice}"), &filler).expect_err("two large files");
    assert!(error.0.contains("exceed 16 MiB"), "{error}");
}

#[test]
fn an_obj_has_the_texture_of_its_material() {
    let model = tempfile::tempdir().expect("fixture");
    let root = model.path().join("meshes");
    let textures = model.path().join("materials/textures");
    fs::create_dir_all(&root).expect("directory");
    fs::create_dir_all(&textures).expect("directory");
    let image = |path: std::path::PathBuf, size: [u32; 2], color: [u8; 4]| {
        image::RgbaImage::from_pixel(size[0], size[1], image::Rgba(color))
            .save(path)
            .expect("image");
    };
    image(root.join("a b.png"), [2, 1], [9, 8, 7, 6]);
    image(textures.join("shared.png"), [1, 1], [1, 2, 3, 255]);
    fs::write(root.join("text.png"), "text").expect("file");
    fs::write(root.join("a.gif"), b"GIF89a\x01\0\x01\0\0\0\0;").expect("file");
    image(root.join("wide.png"), [8193, 1], [0; 4]);

    let paint = |faces: &str, lines: &str| {
        let obj = format!(
            "mtllib a.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nvt 0 0\nvt 1.5 0.25\nvt 0 1\nusemtl a\n{faces}\n"
        );
        fs::write(root.join("shape.obj"), obj).expect("OBJ");
        fs::write(root.join("a.mtl"), format!("newmtl a\n{lines}\n")).expect("MTL");
        load_painted(&root.join("shape.obj"))
    };
    let face = "f 1/1 2/2 3/3";
    let painted = paint(
        &format!("{face}\nf 1/3 3/3 4/1"),
        "Kd 1 0 0\nmap_Kd a b.png",
    )
    .expect("OBJ");
    let [part] = &painted.parts[..] else {
        panic!("{painted:?}")
    };
    assert_eq!(part.material.diffuse, [1.0, 0.0, 0.0]);
    let texture = part.texture.as_ref().expect("texture");
    let image = &painted.images[texture.image];
    assert_eq!((image.width, image.height), (2, 1));
    assert_eq!(image.rgba, [9, 8, 7, 6, 9, 8, 7, 6]);
    // The first corner is at two places of the image. Down there is up in the file.
    let places = [[0.0, 1.0], [1.5, 0.75], [0.0, 0.0], [0.0, 0.0], [0.0, 1.0]];
    assert_eq!(texture.coordinates, places);
    assert_eq!(part.mesh.triangles, [[0, 1, 2], [3, 2, 4]]);
    assert_eq!(part.mesh.vertices[0], part.mesh.vertices[3]);

    for (lines, diffuse) in [
        ("map_Kd shared.png", 0.6),
        ("map_Kd shared.png\nKd 0 0 0", 0.0),
        ("map_Kd ../materials/textures/shared.png\nKd 1 1 1", 1.0),
    ] {
        let painted = paint(face, lines).expect(lines);
        assert_eq!(painted.parts[0].material.diffuse, [diffuse; 3], "{lines}");
        assert_eq!(painted.images[0].rgba, [1, 2, 3, 255]);
    }

    // Each file once.
    let twice = "Kd 1 0 0\nmap_Kd shared.png\nnewmtl b\nmap_Kd ../materials/textures/shared.png";
    let painted = paint(&format!("{face}\nusemtl b\nf 1/1 3/3 4/1"), twice).expect("two");
    assert_eq!((painted.parts.len(), painted.images.len()), (2, 1));
    // One that names no file changes nothing.
    let painted = paint(face, "map_Kd").expect("no file");
    assert_eq!(painted.parts[0].material.diffuse, [0.0; 3]);
    assert!(painted.parts[0].texture.is_none() && painted.images.is_empty());
    // A flat triangle shows nothing, so it needs no coordinates.
    let painted = paint(&format!("{face}\nf 1 1 2"), "map_Kd shared.png").expect("flat");
    assert_eq!(painted.parts[0].mesh.triangles.len(), 1);
    // Half of the light, which is 188 in sRGB.
    let grey = image::DynamicImage::from(image::GrayImage::from_pixel(1, 1, image::Luma([128])));
    for (image, expected) in [
        (grey.clone(), 188),
        (grey.to_luma16().into(), 188),
        (grey.to_luma_alpha16().into(), 188),
        (grey.to_rgb16().into(), 188),
        (grey.to_rgba16().into(), 188),
        (grey.to_luma_alpha8().into(), 128),
        (grey.to_rgb8().into(), 128),
    ] {
        let kind = image.color();
        image.save(root.join("grey.png")).expect("image");
        let painted = paint(face, "map_Kd grey.png").expect("grey");
        let expected = [expected, expected, expected, 255];
        assert_eq!(painted.images[0].rgba, expected, "{kind:?}");
    }
    // The second would exceed what all may have, so it is not decoded.
    let mut large = fs::read(textures.join("shared.png")).expect("image");
    large[16..24].copy_from_slice(&[0, 0, 32, 0, 0, 0, 32, 0]);
    let sum = large[12..29].iter().fold(u32::MAX, |sum, byte| {
        (0..8).fold(sum ^ u32::from(*byte), |sum, _| {
            (sum >> 1) ^ (0xedb8_8320 * (sum & 1))
        })
    });
    large[29..33].copy_from_slice(&(!sum).to_be_bytes());
    fs::write(root.join("large.png"), large).expect("image");
    let two = "map_Kd shared.png\nnewmtl b\nmap_Kd large.png";
    let error = paint(&format!("{face}\nusemtl b\nf 1/1 3/3 4/1"), two).expect_err("too much");
    assert!(error.0.contains("64 Mi pixels"), "{error}");

    // A model has its images in any of its directories.
    let deep = root.join("deep/er");
    fs::create_dir_all(&deep).expect("directory");
    let material = "newmtl a\nmap_Kd ../../../materials/textures/shared.png\n";
    fs::write(deep.join("a.mtl"), material).expect("MTL");
    let obj = "mtllib a.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0 0\nusemtl a\nf 1/1 2/1 3/1\n";
    fs::write(deep.join("shape.obj"), obj).expect("OBJ");
    let error = load_painted(&deep.join("shape.obj")).expect_err("no model");
    assert!(error.0.contains("outside its model"), "{error}");
    for file in ["model.config", "package.xml"] {
        let file = model.path().join(file);
        fs::write(&file, "").expect("model");
        load_painted(&deep.join("shape.obj")).expect("in the model");
        fs::remove_file(file).expect("model");
    }

    let outside = tempfile::NamedTempFile::new().expect("file");
    let outside = format!("map_Kd {}", outside.path().display());
    for (faces, lines, reason) in [
        // Whatever the others have.
        (
            &*format!("{face}\nf 1/1 2 3/3"),
            "map_Kd a b.png",
            "no coordinates",
        ),
        ("f 1 2 3", "map_Kd a b.png", "no coordinates"),
        (face, "map_Kd -s 2 2 a b.png", "without options"),
        (face, "map_Kd none.png", "No such file"),
        (face, "map_Kd text.png", "only PNG and JPEG"),
        (face, "map_Kd a.gif", "only PNG and JPEG"),
        (face, "map_Kd wide.png", "wide.png"),
        (face, &*outside, "outside its model"),
    ] {
        let error = paint(faces, lines).expect_err(lines);
        assert!(error.0.contains(reason), "{lines}: {error}");
    }
}
