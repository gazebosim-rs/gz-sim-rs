// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Relay the real child's framed protocol, including its exact bootstrap and request digest.
use super::*;
use std::os::fd::OwnedFd;

pub(crate) enum Delivery<A> {
    Reply(A),
    Close,
}

/// Intercept successful answers only. The child always handles the original command.
/// Closing the relay drops the real owner pipe after the native command has completed.
pub(crate) fn launch<C, A>(
    exe: &Path,
    flag: &str,
    magic: [u8; 8],
    slot: u8,
    lease: &Path,
    spec: &impl Serialize,
    mut deliver: impl FnMut(u64, &C, A) -> Delivery<A> + Send + 'static,
) -> Result<(Peer, std::thread::JoinHandle<io::Result<()>>)>
where
    C: DeserializeOwned + Send + 'static,
    A: Serialize + DeserializeOwned + Send + 'static,
{
    let (mut input, client_write) = io::pipe()?;
    let (client_read, mut output) = io::pipe()?;
    let mut child = lifetime::spawn(Peer::command(exe, slot, lease, flag))?;
    let mut child_in = child
        .stdin
        .replace(OwnedFd::from(client_write).into())
        .unwrap();
    let mut child_out = child
        .stdout
        .replace(OwnedFd::from(client_read).into())
        .unwrap();
    let relay = std::thread::spawn(move || {
        write_frame(&mut child_in, &read_frame(&mut input)?)?;
        write_frame(&mut output, &read_frame(&mut child_out)?)?;
        loop {
            let command = match read_frame(&mut input) {
                Ok(bytes) => bytes,
                Err(error) if error.kind() == io::ErrorKind::UnexpectedEof => return Ok(()),
                Err(error) => return Err(error),
            };
            let request: Request<C> = codec().deserialize(&command).map_err(io::Error::other)?;
            write_frame(&mut child_in, &command)?;
            let bytes = read_frame(&mut child_out)?;
            let mut receipt: Receipt<A> = codec().deserialize(&bytes).map_err(io::Error::other)?;
            if receipt.digest[..] != Sha256::digest(&command)[..] {
                return Err(io::Error::other(
                    "real worker returned an unrelated receipt",
                ));
            }
            if let Ok(answer) = receipt.answer {
                match deliver(request.tick, &request.cmd, answer) {
                    Delivery::Reply(answer) => receipt.answer = Ok(answer),
                    Delivery::Close => return Ok(()),
                }
            }
            write_frame(&mut output, &encode(&receipt)?)?;
        }
    });
    let peer = Peer::connect(child, slot, spec, magic, WorkerTransport::Pipe)?;
    Ok((peer, relay))
}
