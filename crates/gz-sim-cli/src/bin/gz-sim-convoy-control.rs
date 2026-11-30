// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Shared WebSocket operator for the local and legacy convoy command names.
use clap::{Parser, Subcommand};
use serde_json::{Value, json};
use std::{
    error::Error,
    io::{self, Write},
    net::{Ipv4Addr, SocketAddrV4, TcpStream},
    time::{Duration, Instant},
};
use tungstenite::{Message, WebSocket};

#[derive(Parser)]
struct Args {
    /// Loopback WebSocket port of a running Gazebo viewer server.
    #[arg(long)]
    port: u16,
    #[command(subcommand)]
    command: Command,
}
#[derive(Subcommand)]
enum Command {
    /// Print the received scene and available fence diagnosis without changing the session.
    Status,
    /// Request a verified rebuild at this fence. The reply acknowledges admission.
    Recover {
        epoch: u64,
        tick: u64,
        token: String,
    },
    /// Advance exactly one millisecond, only if the server is paused at this exact cut.
    Step { epoch: u64, tick: u64 },
    /// Start the live drive at its current cut.
    Play,
    /// Pause the live drive at its next boundary.
    Pause,
    /// Restore the initial world and pause at the beginning of the new epoch.
    Reset,
}
type Result<T> = std::result::Result<T, Box<dyn Error>>;
fn print_json(value: &Value) -> io::Result<()> {
    let mut output = io::stdout().lock();
    writeln!(output, "{value}")?;
    output.flush()
}

fn frame(ws: &mut WebSocket<TcpStream>, deadline: Instant) -> Result<Value> {
    loop {
        let timeout = deadline
            .checked_duration_since(Instant::now())
            .filter(|t| !t.is_zero())
            .ok_or_else(|| io::Error::from(io::ErrorKind::TimedOut))?;
        ws.get_ref().set_read_timeout(Some(timeout))?;
        match ws.read()? {
            Message::Text(s) => return Ok(serde_json::from_str(&s)?),
            Message::Ping(_) | Message::Pong(_) => ws.flush()?,
            Message::Close(_) => {
                // Reading Close queues the handshake reply. Deliver it before dropping this socket.
                ws.flush()?;
                return Err("connection closed before receipt".into());
            }
            _ => return Err("connection closed before receipt".into()),
        }
    }
}
fn send_and_receive(
    ws: &mut WebSocket<TcpStream>,
    request: &Value,
    deadline: Instant,
) -> Result<(Value, bool)> {
    ws.send(Message::Text(request.to_string().into()))?;
    let (kind, outcome) = if request["kind"] == "recover_workers" {
        ("operator_reply", "accepted")
    } else {
        ("ack", "ok")
    };
    loop {
        let message = frame(ws, deadline)?;
        if matches!(message["kind"].as_str(), Some("operator_reply" | "ack"))
            && message["request_id"] == request["request_id"]
        {
            if message["kind"] != kind || message["version"] != 1 {
                return Err("unexpected operator receipt type or version".into());
            }
            let accepted = message[outcome]
                .as_bool()
                .ok_or("operator receipt missing its outcome")?;
            if accepted && request["kind"] == "operator_step" {
                let end = request["tick"]
                    .as_u64()
                    .and_then(|tick| tick.checked_add(1))
                    .map(Duration::from_millis);
                if !end.is_some_and(|time| {
                    message["epoch"] == request["epoch"]
                        && message["seconds"] == time.as_secs()
                        && message["nanoseconds"] == time.subsec_nanos()
                        && message["paused"] == true
                }) {
                    return Err("step receipt does not match the requested paused interval".into());
                }
            }
            return Ok((message, accepted));
        }
    }
}

fn connect_operator(port: u16) -> Result<WebSocket<TcpStream>> {
    let addr = SocketAddrV4::new(Ipv4Addr::LOCALHOST, port);
    let url = format!("ws://{addr}/?operator=1&recovery=1");
    let deadline = Instant::now() + Duration::from_secs(5);
    let remaining = || {
        deadline
            .checked_duration_since(Instant::now())
            .filter(|t| !t.is_zero())
            .ok_or_else(|| io::Error::from(io::ErrorKind::TimedOut))
    };
    let mut delays = [20, 40, 80, 160].into_iter().map(Duration::from_millis);
    loop {
        let stream = TcpStream::connect_timeout(&addr.into(), remaining()?)?;
        stream.set_read_timeout(Some(remaining()?))?;
        stream.set_write_timeout(Some(remaining()?))?;
        let error = match tungstenite::client(url.as_str(), stream) {
            Ok((socket, _)) => return Ok(socket),
            Err(error) => error,
        };
        // The listener closes a newcomer while the old peer's disconnect is
        // waiting to be polled. At this point no operator command has been sent.
        use tungstenite::{Error, HandshakeError::Failure, error::ProtocolError};
        let closed = match &error {
            Failure(Error::Protocol(ProtocolError::HandshakeIncomplete)) => true,
            Failure(Error::Io(error)) => matches!(
                error.kind(),
                io::ErrorKind::ConnectionReset
                    | io::ErrorKind::ConnectionAborted
                    | io::ErrorKind::UnexpectedEof
                    | io::ErrorKind::BrokenPipe
            ),
            _ => false,
        };
        let Some(delay) = delays.next().filter(|_| closed) else {
            return Err(error.into());
        };
        std::thread::sleep(delay.min(remaining()?));
    }
}

pub(crate) fn main() -> Result<()> {
    let a = Args::parse();
    let mut ws = connect_operator(a.port)?;
    let until = Instant::now() + Duration::from_secs(60);
    let mut fence = None;
    let mut handoff = None;
    let scene = loop {
        let m = frame(&mut ws, until)?;
        match m["kind"].as_str() {
            Some("operator_fence") => fence = Some(m),
            Some("operator_restored") => handoff = Some(m),
            Some("scene") => break m,
            _ => {}
        }
    };
    let request = match a.command {
        Command::Status => {
            print_json(&json!({"scene":scene,"operator_fence":fence,"operator_restored":handoff}))?;
            return Ok(());
        }
        Command::Recover { epoch, tick, token } => {
            let f = fence
                .as_ref()
                .ok_or("server has no parked operator fence")?;
            if f["eligible"] != true
                || f["epoch"] != epoch
                || f["tick"] != tick
                || f["token"] != token
            {
                return Err("the observed fence does not authorize this request".into());
            }
            json!({"version":1,"kind":"recover_workers","request_id":1,"epoch":epoch,"tick":tick,"token":token})
        }
        _ if fence.is_some() => {
            return Err("parked workers cannot advance or change transport mode".into());
        }
        Command::Step { epoch, tick } => {
            json!({"version":1,"kind":"operator_step","request_id":1,"epoch":epoch,"tick":tick})
        }
        Command::Play => json!({"version":1,"kind":"control","request_id":1,"action":"resume"}),
        Command::Pause => json!({"version":1,"kind":"control","request_id":1,"action":"pause"}),
        Command::Reset => json!({"version":1,"kind":"control","request_id":1,"action":"reset"}),
    };
    let (reply, accepted) = send_and_receive(&mut ws, &request, until).map_err(|error| {
        format!(
            "Command outcome unknown. Reconnect with gz-sim-control --port {} status before issuing another command. ({error})",
            a.port
        )
    })?;
    print_json(&reply).map_err(|error| {
        let outcome = if accepted { "accepted" } else { "refused" };
        format!(
            "Server {outcome} the command. Could not write its receipt to stdout ({error}). Check gz-sim-control --port {} status before issuing another command.",
            a.port
        )
    })?;
    if accepted {
        Ok(())
    } else {
        Err("operator command refused".into())
    }
}
