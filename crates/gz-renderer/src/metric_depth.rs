// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Correct raster subpixel depth without replacing GPU visibility or readback.
use super::*;
use bevy::{
    pbr::{ExtendedMaterial, MaterialExtension, MaterialPlugin},
    reflect::TypePath,
    render::render_resource::AsBindGroup,
    shader::ShaderRef,
};

pub(super) type PlainMaterial = ExtendedMaterial<StandardMaterial, MetricDepth>;

#[derive(Asset, AsBindGroup, TypePath, Debug, Clone, Default)]
pub(super) struct MetricDepth {}

impl MaterialExtension for MetricDepth {
    fn fragment_shader() -> ShaderRef {
        "embedded://gz_renderer/plain_depth.wesl".into()
    }
}

pub(super) fn add_plugin(app: &mut App) {
    bevy::shader::load_shader_library!(app, "metric_depth.wesl");
    bevy::asset::embedded_asset!(app, "plain_depth.wesl");
    app.add_plugins(MaterialPlugin::<PlainMaterial>::default());
}
