// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! `/world/<name>/create` and `/world/<name>/create_multiple`, upstream's UserCommands
//! services. Unlike upstream, a reply says whether the models were created.
use crate::{Error, Server, world_io::ControlRequest};
use gz_sim_core::Simulation;
use gz_sim_proto::{
    msgs::{Boolean, EntityFactory, EntityFactoryV, Header, entity_factory::From, header::Map},
    prost::Message,
};
use gz_sim_scene::{ModelResources, ModelSource, WorldPose};

pub(super) type Check = Box<dyn Fn(&Simulation, u64) -> Result<(), String> + Send>;

impl Server {
    /// Find what created models name with `resources`. Without it, they cannot name anything.
    pub fn set_resources(&mut self, resources: impl ModelResources + Send + 'static) {
        self.resources = Box::new(resources);
    }

    /// Remove a created model again, and refuse it, if `check` finds an error in the world with
    /// it. It gets the entity ID of the model. Every check that was added has to pass.
    pub fn add_create_check(
        &mut self,
        check: impl Fn(&Simulation, u64) -> Result<(), String> + Send + 'static,
    ) {
        self.create_checks.push(Box::new(check));
    }

    /// Create a model, as [`gz_sim_scene::create_model`].
    pub fn create_model(
        &mut self,
        model: ModelSource<'_>,
        name: Option<&str>,
        rename: bool,
        pose: Option<WorldPose>,
    ) -> Result<u64, Error> {
        self.admit_spawn()?;
        if crate::inputs::recording(&self.simulation) {
            return Err(Error::CreateRequest(
                "an input log cannot have created models",
            ));
        }
        let resources = &*self.resources;
        let id =
            gz_sim_scene::create_model(&mut self.simulation, model, name, rename, pose, resources)?;
        self.check_created(id)?;
        self.counters.models_created += 1;
        Ok(id)
    }

    pub(super) fn check_created(&mut self, id: u64) -> Result<u64, Error> {
        let mut checks = self.create_checks.iter();
        if let Err(why) = checks.try_for_each(|check| check(&self.simulation, id)) {
            gz_sim_scene::remove_model(&mut self.simulation, id)?;
            return Err(Error::CreateCheck(why));
        }
        Ok(id)
    }

    pub(super) fn poll_create(&mut self) -> Result<(), Error> {
        for _ in 0..self.command_budget.get() {
            let Some(request) = ControlRequest::next(&self.create_requests)? else {
                break;
            };
            let payload = request.payload.as_slice();
            let models = if request.service == 0 {
                EntityFactory::decode(payload).map(|model| vec![model])
            } else {
                EntityFactoryV::decode(payload).map(|models| models.data)
            };
            // As upstream, the models before one that cannot be created stay.
            let created = models
                .map_err(|_| Error::CreateRequest("the request cannot be decoded"))
                .and_then(|models| models.iter().try_for_each(|model| self.create(model)));
            let answer = match created {
                Ok(()) => Boolean {
                    data: true,
                    ..Default::default()
                },
                Err(error) => {
                    self.counters.create_requests_rejected += 1;
                    refusal(&error)
                }
            };
            if self.world_io.reply(request, &answer).is_err() {
                self.counters.response_failures += 1;
            }
        }
        Ok(())
    }

    fn create(&mut self, request: &EntityFactory) -> Result<(), Error> {
        let refuse = |why| Err(Error::CreateRequest(why));
        let model = match &request.from {
            Some(From::Sdf(sdf)) => ModelSource::Sdf(sdf),
            Some(From::SdfFilename(file)) => ModelSource::Uri(file),
            _ => return refuse("only a model in SDF can be created"),
        };
        if !matches!(request.relative_to.as_str(), "" | "world")
            || request.spherical_coordinates.is_some()
        {
            return refuse("the pose must be relative to the world");
        }
        if !request.entity_namespace.is_empty() {
            return refuse("namespaces are unsupported");
        }
        let pose = match request.pose.as_ref().map(crate::set_pose::world_pose) {
            Some(None) => return refuse("the orientation has no direction"),
            pose => pose.flatten(),
        };
        let name = (!request.name.is_empty()).then_some(request.name.as_str());
        self.create_model(model, name, request.allow_renaming, pose)?;
        Ok(())
    }
}

/// Says why in the header, which upstream's clients ignore or print.
fn refusal(error: &Error) -> Boolean {
    let why = error.to_string().chars().take(500).collect();
    Boolean {
        header: Some(Header {
            data: vec![Map {
                key: "error".into(),
                value: vec![why],
            }],
            ..Default::default()
        }),
        data: false,
    }
}

#[cfg(test)]
#[path = "../tests/private/create.rs"]
mod tests;
