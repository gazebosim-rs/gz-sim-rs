// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Capture the parcel's native rigid state independently of its browser geometry.
use super::{Result, rig};
use gz_physics::{BodyId, PhysicsBackend};
use gz_sim_cli::ArchiveVisuals;
use gz_sim_core::Simulation;
use gz_sim_scene::{BodyHandle, Name};
use serde::Serialize;
use std::{
    fs::File,
    io::{BufWriter, Write},
    path::Path,
};

#[derive(Serialize)]
struct Pose {
    time_ns: u64,
    link_xyz_m: [f64; 3],
    orientation_xyzw: [f64; 4],
}

pub(super) struct Recorder {
    body: BodyId,
    log: BufWriter<File>,
    visuals: ArchiveVisuals,
    frames: Vec<(String, String)>,
}

impl Recorder {
    pub(super) fn new(sim: &Simulation, dir: &Path) -> Result<Self> {
        let world = sim.world();
        let body = world
            .try_query::<(&Name, &BodyHandle)>()
            .and_then(|mut q| {
                q.iter(world)
                    .find(|(n, _)| n.0 == "default::parcel::body")
                    .map(|(_, h)| h.id())
            })
            .ok_or("missing moving parcel body")?;
        Ok(Self {
            body,
            log: BufWriter::new(File::create(dir.join("landing-poses.jsonl"))?),
            visuals: ArchiveVisuals::new(sim)?,
            frames: Vec::new(),
        })
    }

    pub(super) fn record(
        &mut self,
        sim: &Simulation,
        sdf: &sdformat::Sdf,
        tick: u32,
    ) -> Result<()> {
        let body = sim
            .world()
            .resource::<PhysicsBackend>()
            .state(self.body)
            .ok_or("parcel was removed during landing")?;
        let time_ns = u64::try_from(sim.elapsed().as_nanos())?;
        if sim.elapsed() != rig::DT * tick {
            return Err("landing recording tick differs from simulation clock".into());
        }
        serde_json::to_writer(
            &mut self.log,
            &Pose {
                time_ns,
                link_xyz_m: body.position,
                orientation_xyzw: body.orientation,
            },
        )?;
        self.log.write_all(b"\n")?;
        // First stand impact is near 525.5 ms. Preserve the public decision
        // clock there, then 1 ms during early tumbling and 10 ms elsewhere.
        if tick.is_multiple_of(50)
            || (2620..=2685).contains(&tick)
            || ((2686..=2800).contains(&tick) && tick.is_multiple_of(5))
        {
            self.frames.push(self.visuals.frame(
                sim,
                sdf,
                "default",
                self.frames.len() as u64 + 1,
            )?);
        }
        Ok(())
    }

    pub(super) fn finish(mut self, dir: &Path) -> Result<()> {
        self.log.flush()?;
        Ok(gz_sim_cli::export_archive(
            &dir.join("landing-replay"),
            self.visuals.files(),
            self.frames,
        )?)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use gz_sim_scene::{PhysicsEngine, load_world_with_sdf_step};

    #[test]
    fn recording_requires_live_parcel_correct_tick_and_writable_destination() -> Result<()> {
        let out = tempfile::tempdir()?;
        let xml = rig::world(0.2, false, 0.003, 0., 0.2875, false)?;
        let load = |source: &str| {
            load_world_with_sdf_step(
                source,
                "miss.sdf",
                "default",
                &sdformat::NoResources,
                PhysicsEngine::MultiFidelity,
            )
        };
        let sdf = sdformat::load_str(&xml, "miss.sdf", &sdformat::NoResources)?;
        let mut sim = load(&xml)?;
        assert!(Recorder::new(&sim, &out.path().join("absent")).is_err());
        let mut r = Recorder::new(&sim, out.path())?;
        assert!(r.record(&sim, &sdf, 1).is_err());
        r.record(&sim, &sdf, 0)?;
        std::fs::write(out.path().join("landing-replay"), b"occupied")?;
        assert!(r.finish(out.path()).is_err());
        let mut r = Recorder::new(&sim, out.path())?;
        sim.world_mut()
            .resource_mut::<PhysicsBackend>()
            .remove(r.body);
        assert!(r.record(&sim, &sdf, 0).is_err());
        let missing = load(
            &xml.replace("name=\"parcel\"", "name=\"lost\"")
                .replace("::parcel::", "::lost::"),
        )?;
        assert!(Recorder::new(&missing, out.path()).is_err());
        Ok(())
    }
}
