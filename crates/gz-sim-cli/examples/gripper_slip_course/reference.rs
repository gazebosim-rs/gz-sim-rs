// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
// The archived CPU poses must come from the same independent Rapier world as the force trace.
include!("../../../gz-physics-gpu/examples/support/parallel_gripper/native.rs");

impl Native {
    pub(super) fn frame(&self, template: &(String, String)) -> super::Result<(String, String)> {
        use serde_json::{Value, json};
        let mut scene: Value = serde_json::from_str(&template.0)?;
        for visual in scene["visuals"].as_array_mut().ok_or("expected visuals")? {
            let (body, local) = match visual["name"].as_str() {
                Some("default::table::base::surface") => continue,
                Some("default::gripper::carriage::rail") => (self.sliders[0], Vector::ZERO),
                Some("default::gripper::left::pad") => (self.sliders[1], Vector::ZERO),
                Some("default::gripper::left::stem") => (self.sliders[1], Vector::Z * 0.044),
                Some("default::gripper::right::pad") => (self.sliders[2], Vector::ZERO),
                Some("default::gripper::right::stem") => (self.sliders[2], Vector::Z * 0.044),
                Some("default::parcel::ball::sphere") => (self.ball, Vector::ZERO),
                Some("default::parcel::ball::marker") => (self.ball, Vector::new(0.014, 0.015, 0.)),
                _ => return Err("unknown gripper visual".into()),
            };
            let rb = &self.world.bodies[body];
            visual["translation"] = json!((rb.translation() + rb.rotation() * local).to_array());
            visual["rotation"] = json!(rb.rotation().to_array());
        }
        Ok((serde_json::to_string(&scene)?, template.1.clone()))
    }
}
