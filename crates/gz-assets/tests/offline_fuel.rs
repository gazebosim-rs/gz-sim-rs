// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_assets::{AssetError, LocalResources};
use gz_fuel_tools::{ClientConfig, FuelClient, ResourceKind, ServerConfig};
use std::{
    fs,
    io::{Read, Write},
    net::TcpListener,
    path::Path,
};
use tempfile::TempDir;

fn cached_model(cache: &Path, port: u16, version: u32, value: &str) {
    let path = cache.join(format!("127.0.0.1%3A{port}/alice/models/robot/{version}"));
    fs::create_dir_all(&path).unwrap();
    fs::write(
        path.join("model.config"),
        "<model><name>robot</name><sdf version='1.12'>model.sdf</sdf></model>",
    )
    .unwrap();
    fs::write(path.join("model.sdf"), value).unwrap();
}

#[test]
fn actual_fuel_cache_api_selects_exact_and_tip_without_network_on_hit_or_miss() {
    let temp = TempDir::new().unwrap();
    let cache = temp.path().join("cache");
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    listener.set_nonblocking(true).unwrap();
    let port = listener.local_addr().unwrap().port();
    cached_model(&cache, port, 1, "one");
    cached_model(&cache, port, 2, "two");
    let mut config = ClientConfig {
        cache_location: cache,
        servers: vec![ServerConfig {
            url: format!("http://127.0.0.1:{port}"),
            ..Default::default()
        }],
        ..Default::default()
    };
    config.limits.request_timeout_ms = Some(100);
    let client = FuelClient::new(config);
    let base = format!("http://127.0.0.1:{port}/1.0/ALICE/models/ROBOT");
    let id = client
        .parse(&format!("{base}/1"), ResourceKind::Model)
        .unwrap();
    assert_eq!(
        (id.owner.as_str(), id.name.as_str(), id.version),
        ("alice", "robot", 1)
    );
    assert!(
        client
            .cached(ResourceKind::Model, &id)
            .unwrap()
            .ends_with("1")
    );
    let resolver = LocalResources::new(temp.path().into(), vec![], 4096)
        .unwrap()
        .with_cached_fuel(client);
    assert_eq!(resolver.load_uri(&format!("{base}/1")).unwrap().xml, "one");
    assert_eq!(resolver.load_uri(&base).unwrap().xml, "two");
    assert_eq!(
        resolver.load_uri(&format!("{base}/tip")).unwrap().xml,
        "two"
    );
    assert!(matches!(
        resolver.load_uri(&format!("{base}/3")),
        Err(AssetError::CacheMiss)
    ));
    assert!(matches!(
        resolver.load_uri(&format!("{base}/invalid")),
        Err(AssetError::Fuel(_))
    ));
    assert!(matches!(
        resolver.load_uri("model://missing-local-model"),
        Err(AssetError::NotFound(_))
    ));
    assert!(matches!(listener.accept(),Err(error) if error.kind()==std::io::ErrorKind::WouldBlock));
}

#[test]
fn local_candidates_precede_cached_fuel_and_missing_files_do_not_trigger_downloads() {
    let temp = TempDir::new().unwrap();
    let cache = temp.path().join("cache");
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    listener.set_nonblocking(true).unwrap();
    let port = listener.local_addr().unwrap().port();
    cached_model(&cache, port, 1, "cached");
    let mut config = ClientConfig {
        cache_location: cache.clone(),
        servers: vec![ServerConfig {
            url: format!("http://127.0.0.1:{port}"),
            ..Default::default()
        }],
        ..Default::default()
    };
    config.limits.request_timeout_ms = Some(100);
    let resolver = LocalResources::new(temp.path().into(), vec![], 4096)
        .unwrap()
        .with_cached_fuel(FuelClient::new(config));
    let suffix = format!("127.0.0.1:{port}/1.0/alice/models/robot/1");
    let shadow = temp.path().join(&suffix);
    fs::create_dir_all(shadow.parent().unwrap()).unwrap();
    fs::write(&shadow, "local").unwrap();
    let uri = format!("http://{suffix}");
    assert_eq!(resolver.load_uri(&uri).unwrap().xml, "local");
    fs::remove_file(shadow).unwrap();
    fs::remove_file(cache.join(format!("127.0.0.1%3A{port}/alice/models/robot/1/model.sdf")))
        .unwrap();
    assert!(
        matches!(resolver.load_uri(&uri),Err(AssetError::Io{source,..}) if source.kind()==std::io::ErrorKind::NotFound)
    );
    assert!(matches!(listener.accept(),Err(error) if error.kind()==std::io::ErrorKind::WouldBlock));
}

#[test]
fn cached_resource_selection_preserves_xml_budgets_and_metadata_only_errors() {
    let temp = TempDir::new().unwrap();
    let directory = temp.path().join("fuel.gazebosim.org/alice/models/robot/1");
    fs::create_dir_all(&directory).unwrap();
    fs::write(directory.join("metadata.pbtxt"), "name: 'robot'").unwrap();
    let client = FuelClient::new(ClientConfig {
        cache_location: temp.path().into(),
        ..Default::default()
    });
    let uri = "https://fuel.gazebosim.org/1.0/alice/models/robot/1";
    let id = client.parse(uri, ResourceKind::Model).unwrap();
    assert_eq!(client.cached(ResourceKind::Model, &id).unwrap(), directory);
    let resolver = LocalResources::new(temp.path().into(), vec![], 128)
        .unwrap()
        .with_cached_fuel(client);
    assert!(
        matches!(resolver.load_uri(uri), Err(AssetError::Io { source, .. }) if source.kind() == std::io::ErrorKind::NotFound)
    );
    fs::write(
        directory.join("model.config"),
        "<model><sdf version='1.12'>model.sdf</sdf></model>",
    )
    .unwrap();
    fs::write(directory.join("model.sdf"), "x".repeat(129)).unwrap();
    assert!(matches!(
        resolver.load_uri(uri),
        Err(AssetError::TooLarge(_))
    ));
    fs::write(directory.join("model.sdf"), [0xff]).unwrap();
    assert!(matches!(resolver.load_uri(uri), Err(AssetError::Utf8(_))));
}

#[cfg(unix)]
#[test]
fn producer_rejects_symlinked_cache_entry_without_treating_it_as_a_download_request() {
    let temp = TempDir::new().unwrap();
    let versions = temp.path().join("fuel.gazebosim.org/alice/models/robot");
    fs::create_dir_all(&versions).unwrap();
    let target = temp.path().join("target");
    fs::create_dir(&target).unwrap();
    fs::write(target.join("model.config"), "<model/>").unwrap();
    std::os::unix::fs::symlink(target, versions.join("1")).unwrap();
    let client = FuelClient::new(ClientConfig {
        cache_location: temp.path().into(),
        ..Default::default()
    });
    let resolver = LocalResources::new(temp.path().into(), vec![], 4096)
        .unwrap()
        .with_cached_fuel(client);
    assert!(matches!(
        resolver.load_uri("https://fuel.gazebosim.org/1.0/alice/models/robot/1"),
        Err(AssetError::CacheMiss)
    ));
}

const DOWNLOADED: &str = "<sdf version='1.12'><model name='robot'/></sdf>";

/// A resource's archive, as a Fuel server sends it.
fn archive(files: [(&str, &str); 2]) -> Vec<u8> {
    let mut zip = zip::ZipWriter::new(std::io::Cursor::new(Vec::new()));
    let stored =
        zip::write::SimpleFileOptions::default().compression_method(zip::CompressionMethod::Stored);
    for (name, body) in files {
        zip.start_file(name, stored).unwrap();
        zip.write_all(body.as_bytes()).unwrap();
    }
    zip.finish().unwrap().into_inner()
}

/// Answer one request with `body`, and give back its first line.
fn serve_once(
    listener: TcpListener,
    body: Vec<u8>,
) -> std::thread::JoinHandle<(String, TcpListener)> {
    std::thread::spawn(move || {
        let (mut stream, _) = listener.accept().unwrap();
        let mut request = [0; 4096];
        let n = stream.read(&mut request).unwrap();
        let line = String::from_utf8_lossy(&request[..n])
            .lines()
            .next()
            .unwrap()
            .to_owned();
        write!(
            stream,
            "HTTP/1.1 200 OK\r\nContent-Type: application/zip\r\n\
             X-Ign-Resource-Version: 2\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
            body.len()
        )
        .unwrap();
        stream.write_all(&body).unwrap();
        listener.set_nonblocking(true).unwrap();
        (line, listener)
    })
}

fn client_config(cache: &Path, port: u16) -> ClientConfig {
    let mut config = ClientConfig {
        cache_location: cache.into(),
        servers: vec![ServerConfig {
            url: format!("http://127.0.0.1:{port}"),
            ..Default::default()
        }],
        ..Default::default()
    };
    config.limits.request_timeout_ms = Some(5000);
    config
}

#[test]
fn downloading_fuel_fetches_a_missed_model_once_then_reads_it_from_the_cache() {
    let temp = TempDir::new().unwrap();
    let cache = temp.path().join("cache");
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = listener.local_addr().unwrap().port();
    let config_file = "<model><name>robot</name><sdf version='1.12'>model.sdf</sdf></model>";
    let files = [("model.config", config_file), ("model.sdf", DOWNLOADED)];
    let server = serve_once(listener, archive(files));
    let config = client_config(&cache, port);
    let resolver = LocalResources::new(temp.path().into(), vec![], 4096)
        .unwrap()
        .with_downloading_fuel(FuelClient::new(config));
    let uri = format!("http://127.0.0.1:{port}/1.0/alice/models/robot");

    assert_eq!(resolver.load_uri(&uri).unwrap().xml, DOWNLOADED);
    let (line, listener) = server.join().unwrap();
    assert!(line.starts_with("GET /1.0/alice/models/robot/"), "{line}");
    assert!(
        cache
            .join(format!("127.0.0.1%3A{port}/alice/models/robot/2/model.sdf"))
            .is_file()
    );
    assert_eq!(resolver.load_uri(&uri).unwrap().xml, DOWNLOADED);
    assert!(matches!(listener.accept(),Err(error) if error.kind()==std::io::ErrorKind::WouldBlock));
}

#[test]
fn a_fuel_world_is_read_from_the_cache_and_downloaded_only_when_allowed() {
    const WORLD: &str = "<sdf version='1.12'><world name='yard'/></sdf>";
    let temp = TempDir::new().unwrap();
    let cache = temp.path().join("cache");
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = listener.local_addr().unwrap().port();
    let config = client_config(&cache, port);
    let resolver = || LocalResources::new(temp.path().into(), vec![], 4096).unwrap();
    let offline = resolver().with_cached_fuel(FuelClient::new(config.clone()));
    let online = resolver().with_downloading_fuel(FuelClient::new(config));
    let url = format!("http://127.0.0.1:{port}/1.0/alice/worlds/yard");
    let url = Path::new(&url);

    assert!(matches!(
        offline.read_world(url),
        Err(AssetError::WorldCacheMiss(missing)) if Path::new(&missing) == url
    ));
    let files = [("readme.txt", "not a world"), ("yard.sdf", WORLD)];
    let server = serve_once(listener, archive(files));
    assert_eq!(online.read_world(url).unwrap().xml, WORLD);
    let (line, listener) = server.join().unwrap();
    assert!(line.starts_with("GET /1.0/alice/worlds/yard"), "{line}");
    // Named like a world, and first.
    let directory = cache.join(format!("127.0.0.1%3A{port}/alice/worlds/yard/2/a.sdf"));
    std::fs::create_dir(directory).unwrap();
    let cached = offline.read_world(url).unwrap();
    assert_eq!(cached.xml, WORLD);
    assert!(
        cached.canonical_uri.ends_with("/2/yard.sdf"),
        "{}",
        cached.canonical_uri
    );
    assert!(
        matches!(listener.accept(), Err(error) if error.kind() == std::io::ErrorKind::WouldBlock)
    );

    let directory = cache.join(format!("127.0.0.1%3A{port}/alice/worlds/yard/2"));
    fs::remove_file(directory.join("yard.sdf")).unwrap();
    assert!(matches!(
        offline.read_world(url),
        Err(AssetError::NoWorldFile(empty)) if empty == directory
    ));
    // A model's URL names no world, and a path is still a path.
    let model = format!("http://127.0.0.1:{port}/1.0/alice/models/yard");
    assert!(matches!(
        offline.read_world(Path::new(&model)),
        Err(AssetError::Fuel(_))
    ));
    fs::write(temp.path().join("local.sdf"), WORLD).unwrap();
    assert_eq!(
        offline.read_world(Path::new("local.sdf")).unwrap().xml,
        WORLD
    );
}

#[test]
fn meshes_of_a_cached_fuel_model_are_local_files() {
    let temp = TempDir::new().unwrap();
    let cache = temp.path().join("cache");
    cached_model(&cache, 9, 1, "");
    let model = cache.join("127.0.0.1%3A9/alice/models/robot/1");
    fs::create_dir(model.join("meshes")).unwrap();
    fs::write(model.join("meshes/arm.stl"), "").unwrap();
    let client = FuelClient::new(ClientConfig {
        cache_location: cache,
        servers: vec![ServerConfig {
            url: "http://127.0.0.1:9".into(),
            ..Default::default()
        }],
        ..Default::default()
    });
    let resolver = LocalResources::new(temp.path().into(), vec![], 4096)
        .unwrap()
        .with_cached_fuel(client);
    let files = "http://127.0.0.1:9/1.0/alice/models/robot/1/files/meshes";
    let missing = format!("{files}/leg.stl");
    let uris = located(&resolver, [&format!("{files}/arm.stl"), &missing]);
    let arm = model.canonicalize().unwrap().join("meshes/arm.stl");
    assert_eq!(
        uris,
        [url::Url::from_file_path(arm).unwrap().into(), missing]
    );
}

#[cfg(unix)]
#[test]
fn located_meshes_keep_symlinks_and_other_uris() {
    let temp = TempDir::new().unwrap();
    let robot = temp.path().join("robot");
    fs::create_dir(&robot).unwrap();
    fs::write(temp.path().join("secret.stl"), "").unwrap();
    std::os::unix::fs::symlink("../secret.stl", robot.join("arm.stl")).unwrap();
    let resolver = LocalResources::new(temp.path().into(), vec![], 4096).unwrap();
    let link = robot.parent().unwrap().canonicalize().unwrap();
    let link = format!("file://{}/robot/arm.stl", link.display());
    for uri in ["MODEL://robot/arm.stl", "package://robot/arm.stl"] {
        let uris = located(&resolver, [uri, "robot/arm.stl"]);
        assert_eq!(uris, [link.clone(), "robot/arm.stl".into()], "{uri}");
    }
}

/// The URIs, once located, of a collision mesh and of a visual mesh in a nested model.
fn located(resolver: &LocalResources, [collision, visual]: [&str; 2]) -> [String; 2] {
    let mesh = |uri| format!("<geometry><mesh><uri>{uri}</uri></mesh></geometry>");
    let xml = format!(
        "<sdf version='1.12'><model name='outer'>
        <link name='a'><collision name='c'>{}</collision></link>
        <model name='inner'><link name='b'><visual name='v'>{}</visual></link></model>
        </model></sdf>",
        mesh(collision),
        mesh(visual)
    );
    let sdf = sdformat::load_str(&xml, "file:///w.sdf", &sdformat::NoResources).unwrap();
    let mut models = sdf.models;
    resolver.locate_meshes(&mut models);
    let uri = |geometry: &sdformat::Geometry| match geometry {
        sdformat::Geometry::Mesh(mesh) => mesh.uri.clone(),
        other => panic!("expected a mesh, got {other:?}"),
    };
    [
        uri(&models[0].links[0].collisions[0].geometry),
        uri(models[0].models[0].links[0].visuals[0]
            .geometry
            .as_ref()
            .unwrap()),
    ]
}
