// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Selected viewer origins must survive the public CLI, live loop and owned assets worker.
use super::{Network, Process, candidate_port, listen_line};
use serde_json::{Value, json};
use std::{
    io::{Read, Write},
    net::{Ipv4Addr, SocketAddr, TcpListener, TcpStream},
    path::Path,
    process::Command,
    time::{Duration, Instant},
};
use tungstenite::{Message, WebSocket, client::IntoClientRequest};

const TIMEOUT: Duration = Duration::from_secs(5);

fn stream(address: SocketAddr) -> TcpStream {
    let stream = TcpStream::connect_timeout(&address, TIMEOUT).unwrap();
    stream.set_read_timeout(Some(TIMEOUT)).unwrap();
    stream.set_write_timeout(Some(TIMEOUT)).unwrap();
    stream
}

fn read(socket: &mut WebSocket<TcpStream>, kind: &str) -> Value {
    let deadline = Instant::now() + TIMEOUT;
    while Instant::now() < deadline {
        if let Message::Text(text) = socket.read().unwrap() {
            let value: Value = serde_json::from_str(&text).unwrap();
            if value["kind"] == kind {
                return value;
            }
        }
    }
    panic!("missing live {kind}");
}

fn close(socket: &mut WebSocket<TcpStream>) {
    socket.close(None).unwrap();
    let deadline = Instant::now() + TIMEOUT;
    while Instant::now() < deadline {
        match socket.read() {
            Ok(Message::Close(_)) | Err(tungstenite::Error::ConnectionClosed) => return,
            Ok(_) => {}
            Err(error) => panic!("live close handshake failed: {error}"),
        }
    }
    panic!("live close handshake exceeded its deadline");
}

fn asset(uri: &url::Url, origin: Option<&str>) -> (String, Vec<u8>) {
    assert_eq!(uri.scheme(), "http");
    assert_eq!(uri.host_str(), Some("127.0.0.1"));
    let mut connection = stream((Ipv4Addr::LOCALHOST, uri.port().unwrap()).into());
    let header = origin.map_or(String::new(), |origin| format!("Origin: {origin}\r\n"));
    write!(
        connection,
        "GET {} HTTP/1.1\r\nHost: 127.0.0.1\r\n{header}\r\n",
        uri.path()
    )
    .unwrap();
    let mut bytes = Vec::new();
    connection
        .take(1024 * 1024 + 1)
        .read_to_end(&mut bytes)
        .unwrap();
    assert!(bytes.len() <= 1024 * 1024, "unbounded mesh response");
    let boundary = bytes.windows(4).position(|w| w == b"\r\n\r\n").unwrap();
    (
        String::from_utf8(bytes[..boundary].to_vec()).unwrap(),
        bytes[boundary + 4..].to_vec(),
    )
}

#[test]
fn selected_http_origin_crosses_real_live_cli_lifecycle_assets_and_clean_shutdown() {
    // Keep an ordinary ephemeral port reserved for the frontend origin. This test
    // starts no frontend and never takes over an existing preview's HTTP port.
    let http = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    let http_port = http.local_addr().unwrap().port();
    assert!(http_port >= 1024);
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/m10_world_lifecycle.sdf");
    let mut network = Network::new();
    let mut launched = None;
    for _ in 0..4 {
        let port = candidate_port();
        let mut command = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"));
        command
            .arg(&path)
            .args([
                "--server",
                "--web-viewer",
                &port.to_string(),
                "--web-http-port",
                &http_port.to_string(),
                "--web-lifecycle",
            ])
            .env_remove("SDF_PATH")
            .env_remove("GZ_SIM_RESOURCE_PATH");
        let mut process = Process(Some(network.spawn_server(&mut command)));
        let mut line = listen_line(&mut process);
        if line.contains("Address already in use") {
            assert!(!process.wait(TIMEOUT).status.success());
            continue;
        }
        assert!(line.starts_with("gzweb-rs local glTF resources:"), "{line}");
        line = listen_line(&mut process);
        if line.contains("Address already in use") {
            assert!(!process.wait(TIMEOUT).status.success());
            continue;
        }
        assert!(
            line.contains(&format!("WebSocket: ws://127.0.0.1:{port}/")),
            "{line}"
        );
        assert!(
            line.contains(&format!("viewer HTTP ports [{http_port}]")),
            "{line}"
        );
        launched = Some((process, SocketAddr::from((Ipv4Addr::LOCALHOST, port))));
        break;
    }
    let (mut process, address) = launched.expect("ephemeral viewer port remained occupied");
    let selected_ip = format!("http://127.0.0.1:{http_port}");
    let selected_host = format!("http://localhost:{http_port}");
    let foreign_host = format!("http://localhost.example:{http_port}");
    let foreign_port = format!("http://localhost:{}", address.port());
    let https = format!("https://localhost:{http_port}");
    let path_origin = format!("http://localhost:{http_port}/");
    let cases = [
        (None, true),
        (Some(selected_ip.as_str()), true),
        (Some(selected_host.as_str()), true),
        (Some("http://127.0.0.1:8081"), false),
        (Some("http://localhost:8082"), false),
        (Some(foreign_host.as_str()), false),
        (Some(foreign_port.as_str()), false),
        (Some(https.as_str()), false),
        (Some(path_origin.as_str()), false),
        (Some("null"), false),
    ];
    let (mut initial, mut mesh) = (None, None);
    for (origin, allowed) in cases {
        let mut request = format!("ws://{address}/?lifecycle=1")
            .into_client_request()
            .unwrap();
        if let Some(origin) = origin {
            request
                .headers_mut()
                .insert("origin", origin.parse().unwrap());
        }
        let result = tungstenite::client(request, stream(address));
        if !allowed {
            match result {
                Err(tungstenite::HandshakeError::Failure(tungstenite::Error::Http(response))) => {
                    assert_eq!(response.status(), tungstenite::http::StatusCode::FORBIDDEN);
                }
                other => panic!("unexpected live origin result for {origin:?}: {other:?}"),
            }
            continue;
        }
        let (mut socket, _) = result.unwrap();
        let scene = read(&mut socket, "scene");
        let catalog = read(&mut socket, "lifecycle_catalog");
        assert_eq!(scene["paused"], true);
        assert_eq!(scene["epoch"], 0);
        assert_eq!(scene["seconds"], 0);
        assert_eq!(scene["nanoseconds"], 0);
        assert_eq!(catalog["world_id"], scene["world_id"]);
        assert_eq!(catalog["scene_sequence"], scene["sequence"]);
        assert_eq!(catalog["models"].as_array().unwrap().len(), 4);
        let visuals = scene["visuals"].as_array().unwrap();
        assert_eq!(visuals.len(), 4);
        let uri = visuals
            .iter()
            .find(|v| v["shape"]["kind"] == "mesh")
            .unwrap()["shape"]["uri"]
            .as_str()
            .unwrap();
        let uri = url::Url::parse(uri).unwrap();
        if let Some(previous) = &initial {
            assert_eq!(
                &scene["visuals"], previous,
                "origin must not mutate the paused scene"
            );
            assert_eq!(mesh.as_ref(), Some(&uri));
        } else {
            initial = Some(scene["visuals"].clone());
            mesh = Some(uri);
        }
        close(&mut socket);
    }

    let mesh = mesh.unwrap();
    for (origin, allowed) in cases {
        let (headers, body) = asset(&mesh, origin);
        assert!(
            headers.starts_with(if allowed {
                "HTTP/1.1 200"
            } else {
                "HTTP/1.1 400"
            }),
            "{origin:?}: {headers}"
        );
        if allowed {
            assert!(headers.contains("content-type: model/gltf+json"));
            if let Some(origin) = origin {
                assert!(
                    headers
                        .lines()
                        .any(|line| line == format!("access-control-allow-origin: {origin}"))
                );
                assert!(headers.contains("vary: Origin"));
            } else {
                assert!(!headers.contains("access-control-allow-origin"));
            }
            let document: Value = serde_json::from_slice(&body).unwrap();
            assert_eq!(document["asset"]["version"], "2.0");
            assert_eq!(
                body,
                include_bytes!("../../../../examples/assets/m2/pyramid.gltf")
            );
        } else {
            assert!(!headers.contains("access-control-allow-origin"));
            assert_eq!(body, b"Unsupported local asset request");
        }
    }

    // Native operators remain admitted without Origin, through the same live worker.
    let (mut operator, _) =
        tungstenite::client(format!("ws://{address}/?operator=1"), stream(address)).unwrap();
    assert_eq!(read(&mut operator, "scene")["visuals"], initial.unwrap());
    operator
        .send(Message::Text(
            json!({"version":1,"kind":"control","request_id":1,"action":"pause"})
                .to_string()
                .into(),
        ))
        .unwrap();
    let ack = read(&mut operator, "ack");
    assert_eq!(ack["ok"], true);
    assert_eq!(ack["request_id"], 1);
    assert_eq!(ack["paused"], true);
    assert_eq!(ack["nanoseconds"], 0);
    close(&mut operator);
    drop(operator);

    let pid = rustix::process::Pid::from_child(process.0.as_ref().unwrap());
    rustix::process::kill_process(pid, rustix::process::Signal::TERM).unwrap();
    let output = process.wait(TIMEOUT);
    assert!(output.status.success(), "{output:?}");
    assert!(output.stderr.is_empty(), "{output:?}");
    assert!(
        String::from_utf8(output.stdout)
            .unwrap()
            .starts_with("simulation_ns=0 iterations=0\n")
    );
    assert!(TcpStream::connect_timeout(&address, TIMEOUT).is_err());
    assert!(
        TcpStream::connect_timeout(&(Ipv4Addr::LOCALHOST, mesh.port().unwrap()).into(), TIMEOUT)
            .is_err()
    );
    assert_eq!(http.local_addr().unwrap().port(), http_port);
}
