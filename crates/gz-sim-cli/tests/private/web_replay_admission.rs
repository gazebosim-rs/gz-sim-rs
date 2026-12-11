// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
fn admit(query: &str, replay_enabled: bool) -> bool {
    let callback = LocalViewer {
        origins: OriginPolicy::default(),
        operator: None,
        scan: Arc::new(AtomicBool::new(false)),
        lifecycle: Arc::new(AtomicBool::new(false)),
        lifecycle_enabled: true,
        replay_enabled,
        credit: Arc::new(AtomicBool::new(false)),
    };
    let request = Request::builder()
        .uri(format!("/?{query}"))
        .body(())
        .unwrap();
    callback.on_request(&request, Response::new(())).is_ok()
}
#[test]
fn explicit_replay_and_scan_domains_preserve_live_defaults() {
    assert!(admit("", false));
    assert!(admit("recovery=1", false));
    assert!(!admit("recovery=1&recovery=1", false));
    assert!(!admit("recovery=0", false));
    assert!(admit("operator=1&scan=1&recovery=1", false));
    assert!(!admit("operator=1&operator=1", false));
    assert!(!admit("operator=0", false));
    assert!(admit("scan=1", false));
    assert!(admit("lifecycle=1&lifecycle_credit=1&scan=1", false));
    for query in [
        "replay=1",
        "replay=0",
        "lifecycle=1&lifecycle_credit=1&replay=1",
    ] {
        assert!(!admit(query, false));
    }
    let replay = "replay=1&lifecycle=1&lifecycle_credit=1";
    assert!(admit(replay, true));
    for query in [
        "",
        "replay=1",
        "replay=1&lifecycle=1",
        "lifecycle=1&lifecycle_credit=1",
        "replay=0&lifecycle=1&lifecycle_credit=1",
        "replay=1&replay=1&lifecycle=1&lifecycle_credit=1",
    ] {
        assert!(!admit(query, true), "{query}");
    }
    for scan in ["scan=1", "scan=0", "scan=", "operator=1"] {
        assert!(!admit(&format!("{replay}&{scan}"), true));
    }
}

fn real_origin_handshake(origin: Option<&str>, origins: OriginPolicy, replay: bool) -> bool {
    use tungstenite::client::IntoClientRequest;
    let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    let address = listener.local_addr().unwrap();
    let worker = thread::spawn(move || {
        let (stream, _) = listener.accept().unwrap();
        handshake_mode(
            stream,
            &AtomicBool::new(false),
            replay,
            replay,
            None,
            origins,
        )
        .is_some()
    });
    let path = if replay {
        "/?replay=1&lifecycle=1&lifecycle_credit=1"
    } else {
        "/?operator=1"
    };
    let mut request = format!("ws://{address}{path}")
        .into_client_request()
        .unwrap();
    if let Some(origin) = origin {
        request
            .headers_mut()
            .insert("origin", origin.parse().unwrap());
    }
    let stream = TcpStream::connect(address).unwrap();
    stream
        .set_read_timeout(Some(Duration::from_secs(2)))
        .unwrap();
    stream
        .set_write_timeout(Some(Duration::from_secs(2)))
        .unwrap();
    let client = tungstenite::client(request, stream).is_ok();
    assert_eq!(client, worker.join().unwrap());
    client
}

#[test]
fn selected_http_origin_real_live_and_replay_handshakes_are_exact() {
    for replay in [false, true] {
        let selected = OriginPolicy::selected(18081).unwrap();
        for origin in [
            None,
            Some("http://127.0.0.1:18081"),
            Some("http://localhost:18081"),
        ] {
            assert!(
                real_origin_handshake(origin, selected, replay),
                "{origin:?}"
            );
        }
        for origin in [
            "http://127.0.0.1:8080",
            "http://localhost:8081",
            "http://127.0.0.1:8082",
            "http://127.0.0.1:18082",
            "https://localhost:18081",
            "http://foreign:18081",
            "http://localhost.example:18081",
            "http://127.0.0.1:18081/",
            "http://localhost:18081/path",
            "http://localhost:18081?query",
            "null",
            "",
            "not an origin",
            "http://user@localhost:18081",
        ] {
            assert!(
                !real_origin_handshake(Some(origin), selected, replay),
                "{origin}"
            );
        }
        for origin in [
            "http://127.0.0.1:8080",
            "http://localhost:8080",
            "http://127.0.0.1:8081",
            "http://localhost:8081",
            "http://127.0.0.1:8082",
            "http://localhost:8082",
        ] {
            assert!(
                real_origin_handshake(Some(origin), OriginPolicy::default(), replay),
                "{origin}"
            );
        }
        assert!(!real_origin_handshake(
            Some("http://127.0.0.1:18081"),
            OriginPolicy::default(),
            replay
        ));
    }
    assert!(OriginPolicy::selected(1023).is_err());
}

#[test]
fn selected_replay_archive_preserves_origin_assets_credit_and_readonly_lifecycle() {
    use bytes::Bytes;
    use serde_json::{Value, json};
    use std::{
        collections::BTreeMap,
        io::{self, Read, Write},
        net::SocketAddr,
        sync::mpsc,
    };
    use tungstenite::client::IntoClientRequest;

    const QUERY: &str = "/?replay=1&lifecycle=1&lifecycle_credit=1";
    const ROUTE: &str = "/assets/5/shape.gltf";
    const MESH: &[u8] = br#"{"asset":{"version":"2.0"},"scene":0,"scenes":[{"nodes":[]}]}"#;
    fn connect(
        address: SocketAddr,
        origin: Option<&str>,
        query: &str,
    ) -> Result<
        WebSocket<TcpStream>,
        Box<tungstenite::HandshakeError<tungstenite::ClientHandshake<TcpStream>>>,
    > {
        let mut request = format!("ws://{address}{query}")
            .into_client_request()
            .unwrap();
        if let Some(origin) = origin {
            request
                .headers_mut()
                .insert("origin", origin.parse().unwrap());
        }
        let stream = TcpStream::connect_timeout(&address, Duration::from_secs(2)).unwrap();
        stream
            .set_read_timeout(Some(Duration::from_secs(2)))
            .unwrap();
        stream
            .set_write_timeout(Some(Duration::from_secs(2)))
            .unwrap();
        tungstenite::client(request, stream)
            .map(|(socket, _)| socket)
            .map_err(Box::new)
    }
    fn tuple(socket: &mut WebSocket<TcpStream>, last: &str) -> [Value; 4] {
        let values: [Value; 4] = std::array::from_fn(|_| {
            let Message::Text(raw) = socket.read().unwrap() else {
                panic!("expected replay tuple")
            };
            serde_json::from_str(&raw).unwrap()
        });
        for (value, kind) in
            values
                .iter()
                .zip(["scene", "lifecycle_catalog", "replay_status", last])
        {
            assert_eq!(value["kind"], kind);
        }
        assert_eq!(values[0]["sequence"], values[1]["scene_sequence"]);
        assert_eq!(values[0]["sequence"], values[2]["scene_sequence"]);
        assert_eq!(values[0]["epoch"], values[2]["epoch"]);
        assert_eq!(values[0]["nanoseconds"], values[2]["recorded_nanoseconds"]);
        values
    }
    fn send(socket: &mut WebSocket<TcpStream>, value: Value) {
        socket
            .send(Message::Text(value.to_string().into()))
            .unwrap();
    }
    fn close(mut socket: WebSocket<TcpStream>) {
        socket.close(None).unwrap();
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            assert!(
                Instant::now() < deadline,
                "replay close acknowledgement timed out"
            );
            match socket.read() {
                Ok(Message::Close(_)) | Err(tungstenite::Error::ConnectionClosed) => break,
                Ok(_) => {}
                Err(error) => panic!("replay close failed: {error}"),
            }
        }
    }
    fn asset(uri: &url::Url, origin: Option<&str>) -> String {
        let address = SocketAddr::from((Ipv4Addr::LOCALHOST, uri.port().unwrap()));
        let mut stream = TcpStream::connect_timeout(&address, Duration::from_secs(2)).unwrap();
        stream
            .set_read_timeout(Some(Duration::from_secs(2)))
            .unwrap();
        stream
            .set_write_timeout(Some(Duration::from_secs(2)))
            .unwrap();
        let origin = origin.map_or(String::new(), |value| format!("Origin: {value}\r\n"));
        write!(
            stream,
            "GET {} HTTP/1.1\r\nHost: localhost\r\n{origin}\r\n",
            uri.path()
        )
        .unwrap();
        let mut bytes = Vec::new();
        stream.take(65537).read_to_end(&mut bytes).unwrap();
        assert!(bytes.len() <= 65536);
        String::from_utf8(bytes).unwrap()
    }
    struct Stop(Arc<AtomicBool>);
    impl Drop for Stop {
        fn drop(&mut self) {
            self.0.store(true, Ordering::Release);
        }
    }

    let directory = tempfile::tempdir().unwrap();
    let path = directory.path().join("capture");
    let positions = [2.9998468750000002_f64, 1.25, 0.5];
    let frames = positions.iter().enumerate().map(|(sequence, height)| {
        let scene = json!({"version":2,"kind":"scene","world":"default","world_id":1,
            "epoch":0,"seconds":0,"nanoseconds":sequence*1_000_000,"sequence":sequence,"paused":true,
            "visuals":[{"id":5,"name":"default::box::visual","translation":[0.0,0.0,height],
                "rotation":[0.0,0.0,0.0,1.0],"color":[1.0,1.0,1.0,1.0],
                "shape":{"kind":"mesh","uri":format!("{}{ROUTE}",crate::web::recording::EXPORT_ASSET_PREFIX),"scale":[1.0,1.0,1.0]}}]});
        let catalog = json!({"version":1,"kind":"lifecycle_catalog","world_id":1,"epoch":0,
            "scene_sequence":sequence,"templates":[],"models":[{"model_id":2,"name":"default::box",
                "visual_ids":[5],"can_remove":true,"can_set_state":true}]});
        (scene.to_string(), catalog.to_string())
    });
    crate::web::recording::export_archive(
        &path,
        BTreeMap::from([(ROUTE.into(), Bytes::from_static(MESH))]),
        frames,
    )
    .unwrap();
    let originals: Vec<_> = ["manifest.json", "frames.jsonl", &ROUTE[1..]]
        .into_iter()
        .map(|name| (path.join(name), std::fs::read(path.join(name)).unwrap()))
        .collect();
    let reservation = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    let address = reservation.local_addr().unwrap();
    let http = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    let http_port = http.local_addr().unwrap().port();
    assert!(http_port >= 1024 && ![8080, 8081, 8082, 9013, 9014, 7449].contains(&http_port));
    let selected = [
        format!("http://127.0.0.1:{http_port}"),
        format!("http://localhost:{http_port}"),
    ];
    let stop = Arc::new(AtomicBool::new(false));
    let (done, completed) = mpsc::channel();
    let mut asset_address = None;
    // Release this listening reservation before a probe can mistake it for the
    // real replay endpoint or race its close. The worker binds the real endpoint.
    drop(reservation);
    thread::scope(|scope| {
        let worker_stop = stop.clone();
        let archive = &path;
        let worker = scope.spawn(move || {
            let result =
                crate::web::replay_with_http_port(archive, address.port(), &worker_stop, http_port);
            let _ = done.send(());
            result
        });
        let _stop = Stop(stop.clone());
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            match TcpStream::connect_timeout(&address, Duration::from_millis(100)) {
                Ok(stream) => {
                    drop(stream);
                    break;
                }
                Err(error) => {
                    assert_eq!(error.kind(), io::ErrorKind::ConnectionRefused);
                    assert!(Instant::now() < deadline, "replay startup timed out");
                    thread::sleep(Duration::from_millis(5));
                }
            }
        }
        for origin in [
            "http://127.0.0.1:8080",
            "http://localhost:8080",
            "http://127.0.0.1:8081",
            "http://localhost:8081",
            "http://127.0.0.1:8082",
            "http://localhost:8082",
        ]
        .into_iter()
        .map(str::to_owned)
        .chain([format!("http://foreign:{http_port}")])
        {
            assert!(
                connect(address, Some(&origin), QUERY).is_err_and(|error| matches!(*error,
                    tungstenite::HandshakeError::Failure(tungstenite::Error::Http(reply)) if reply.status().as_u16()==403)),
                "{origin}"
            );
        }
        let mut socket = connect(address, Some(&selected[0]), QUERY).unwrap();
        let initial = tuple(&mut socket, "publication_credit");
        assert_eq!(initial[2]["frames"], 3);
        assert_eq!(initial[2]["frame"], 1);
        assert_eq!(
            initial[0]["visuals"][0]["translation"][2]
                .as_f64()
                .unwrap()
                .to_bits(),
            positions[0].to_bits()
        );
        assert_eq!(initial[0]["paused"], true);
        assert_eq!(initial[1]["models"][0]["can_remove"], false);
        let uri =
            url::Url::parse(initial[0]["visuals"][0]["shape"]["uri"].as_str().unwrap()).unwrap();
        assert_eq!(uri.host_str(), Some("127.0.0.1"));
        assert_eq!(uri.path(), ROUTE);
        assert_ne!(uri.port(), Some(crate::web::recording::EXPORT_ASSET_PORT));
        asset_address = Some(SocketAddr::from((Ipv4Addr::LOCALHOST, uri.port().unwrap())));
        let foreign = format!("http://foreign:{http_port}");
        for origin in [
            None,
            Some(selected[0].as_str()),
            Some(selected[1].as_str()),
            Some("http://localhost:8081"),
            Some(foreign.as_str()),
        ] {
            let allowed =
                origin.is_none() || origin.is_some_and(|value| selected.iter().any(|s| s == value));
            let response = asset(&uri, origin);
            let (headers, body) = response.split_once("\r\n\r\n").unwrap();
            assert!(
                headers.starts_with(if allowed {
                    "HTTP/1.1 200"
                } else {
                    "HTTP/1.1 400"
                }),
                "{response}"
            );
            assert!(headers.contains("cache-control: no-store"));
            assert!(headers.contains("x-content-type-options: nosniff"));
            assert!(headers.contains("content-type: model/gltf+json"));
            assert_eq!(
                body.as_bytes(),
                if allowed {
                    MESH
                } else {
                    b"Unsupported local asset request"
                }
            );
            if let Some(origin) = origin.filter(|_| allowed) {
                assert!(
                    headers
                        .lines()
                        .any(|line| line == format!("access-control-allow-origin: {origin}"))
                );
                assert!(headers.contains("vary: Origin"));
            } else {
                assert!(!headers.contains("access-control-allow-origin"));
            }
        }
        send(
            &mut socket,
            json!({"version":1,"kind":"control","request_id":1,"action":"resume"}),
        );
        let playing = tuple(&mut socket, "ack");
        assert_eq!(playing[3]["ok"], true);
        assert_eq!(playing[2]["playing"], true);
        assert_eq!(playing[2]["frame"], 1);
        send(
            &mut socket,
            json!({"version":1,"kind":"publication_ready","token":initial[3]["token"]}),
        );
        let advanced = tuple(&mut socket, "publication_credit");
        assert_eq!(advanced[2]["frame"], 2);
        assert_eq!(advanced[0]["nanoseconds"], 1_000_000);
        assert_eq!(
            advanced[0]["visuals"][0]["translation"][2]
                .as_f64()
                .unwrap()
                .to_bits(),
            positions[1].to_bits()
        );
        send(
            &mut socket,
            json!({"version":1,"kind":"control","request_id":2,"action":"pause"}),
        );
        let paused = tuple(&mut socket, "ack");
        assert_eq!(paused[3]["ok"], true);
        assert_eq!(paused[0]["paused"], true);
        assert_eq!(paused[2]["frame"], 2);
        send(
            &mut socket,
            json!({"version":1,"kind":"control","request_id":3,"action":"reset"}),
        );
        let reset = tuple(&mut socket, "ack");
        assert_eq!(reset[3]["ok"], true);
        assert_eq!(reset[0]["epoch"], 1);
        assert_eq!(reset[0]["nanoseconds"], 0);
        assert_eq!(reset[0]["visuals"], initial[0]["visuals"]);
        assert_eq!(reset[2]["frame"], 1);
        send(
            &mut socket,
            json!({"version":1,"kind":"lifecycle","request_id":4,"world_id":1,"epoch":1,"action":"remove","model_id":2}),
        );
        let readonly = tuple(&mut socket, "lifecycle_ack");
        assert_eq!(readonly[3]["ok"], false);
        assert_eq!(readonly[3]["error"], "recorded playback is read-only");
        assert_eq!(readonly[0]["visuals"], initial[0]["visuals"]);
        close(socket);
        for origin in [Some(selected[1].as_str()), None] {
            let mut socket = connect(address, origin, QUERY).unwrap();
            let resumed = tuple(&mut socket, "publication_credit");
            assert_eq!(resumed[0]["epoch"], 1);
            assert_eq!(resumed[2]["frame"], 1);
            assert_eq!(resumed[0]["visuals"], initial[0]["visuals"]);
            close(socket);
        }
        assert!(
            connect(address, None, &format!("{QUERY}&operator=1")).is_err_and(|error| matches!(*error,
                tungstenite::HandshakeError::Failure(tungstenite::Error::Http(reply)) if reply.status().as_u16()==400))
        );
        stop.store(true, Ordering::Release);
        completed.recv_timeout(Duration::from_secs(5)).unwrap();
        worker.join().unwrap().unwrap();
    });
    assert!(TcpStream::connect_timeout(&address, Duration::from_millis(100)).is_err());
    assert!(
        TcpStream::connect_timeout(&asset_address.unwrap(), Duration::from_millis(100)).is_err()
    );
    for (file, bytes) in originals {
        assert_eq!(std::fs::read(file).unwrap(), bytes);
    }
}
