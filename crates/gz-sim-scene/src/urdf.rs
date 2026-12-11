// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Explicit, bounded URDF input followed by the ordinary scene admission path.
use crate::{
    LoadError, PhysicsEngine, WorldLoadOptions, WorldRuntimeOptions, load_world_with_runtime,
    require,
};
use gz_sim_core::Simulation;
use sdformat::ResourceResolver;

/// Load an explicitly selected URDF model into one named world.
///
/// The R6 SDFormat contract admits one to 32 links in a continuous-joint tree,
/// with primitive geometry and its strict extension subset. Adoption of that
/// producer revision requires its independent qualification and immutable pin.
/// The selected CPU engine's existing scene guards still apply. SDF includes
/// and ordinary SDF loader entry points never perform this conversion.
pub fn load_urdf_world(
    xml: &str,
    source: &str,
    world_name: &str,
    resolver: &dyn ResourceResolver,
    options: WorldLoadOptions<'_>,
) -> Result<Simulation, LoadError> {
    load_urdf_world_with_runtime(
        xml,
        source,
        world_name,
        resolver,
        options,
        WorldRuntimeOptions::default(),
    )
}

/// Apply existing application-selected CPU policies to explicit URDF input.
/// The generated world uses normal SDF gravity and physics-step defaults;
/// `options.step` can override the step. Conversion performs no resource IO.
pub fn load_urdf_world_with_runtime(
    xml: &str,
    source: &str,
    world_name: &str,
    resolver: &dyn ResourceResolver,
    options: WorldLoadOptions<'_>,
    runtime: WorldRuntimeOptions<'_>,
) -> Result<Simulation, LoadError> {
    require(
        options.engine != PhysicsEngine::GpuBatch,
        world_name,
        "URDF loading supports CPU physics engines only",
    )?;
    let imported = sdformat::load_urdf_str(xml, source)?;
    // load_urdf_str has already parsed this exact generated document as SDF.
    // Its bounded conversion always emits exactly one top-level model.
    let converted = roxmltree::Document::parse(imported.converted_xml())
        .expect("SDFormat validated the generated URDF conversion");
    let model = converted
        .root_element()
        .first_element_child()
        .expect("the bounded URDF importer emits one model");
    let world_xml = format!(
        "<sdf version=\"{}\"><world name=\"{}\">{}</world></sdf>",
        imported.sdf.version,
        quick_xml::escape::escape(world_name),
        &imported.converted_xml()[model.range()],
    );
    load_world_with_runtime(
        &world_xml,
        &imported.converted_source().uri,
        world_name,
        resolver,
        options,
        runtime,
    )
}
