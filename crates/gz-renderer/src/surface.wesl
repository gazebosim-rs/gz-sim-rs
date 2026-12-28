// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Light on a surface as Ogre 2's default BRDF computes it for a Gazebo material.
import bevy_pbr::render::{
    forward_io::{FragmentOutput, VertexOutput},
    mesh_view_bindings::{lights as shadow_lights, view},
    shadows::fetch_directional_shadow,
};

const PI: f32 = 3.14159265;
// What Gazebo gives a material that is not physically based.
const REFLECTANCE: f32 = 0.03;

struct Light {
    position: vec3<f32>,
    range: f32,
    // The way the light goes.
    direction: vec3<f32>,
    // Zero for a directional light.
    has_position: u32,
    diffuse: vec3<f32>,
    linear: f32,
    specular: vec3<f32>,
    quadratic: f32,
    cos_outer: f32,
    cone_scale: f32,
    falloff: f32,
    casts_shadows: u32,
}

struct Surface {
    diffuse: vec3<f32>,
    light_count: u32,
    specular: vec3<f32>,
    roughness: f32,
    emissive: vec3<f32>,
    // Of the ambient light, what a white surface reflects.
    ambient: vec3<f32>,
    lights: array<Light, 16>,
}

@group(constants::MATERIAL_BIND_GROUP) @binding(0) var<uniform> surface: Surface;
@group(constants::MATERIAL_BIND_GROUP) @binding(1) var texture: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(2) var texture_sampler: sampler;

fn reflected(light: Light, color: vec3<f32>, normal: vec3<f32>, to_light: vec3<f32>, to_eye: vec3<f32>) -> vec3<f32> {
    let halfway = normalize(to_light + to_eye);
    let n_l = saturate(dot(normal, to_light));
    let n_v = saturate(dot(normal, to_eye));
    let n_h = saturate(dot(normal, halfway));
    let v_h = saturate(dot(to_eye, halfway));

    // As in Ogre, even a surface without roughness has a highlight.
    let width = pow(max(surface.roughness * surface.roughness, 0.001), 2.0);
    let f = (n_h * width - n_h) * n_h + 1.0;
    let distribution = width / (f * f);
    let masking = n_l * sqrt((n_v - n_v * width) * n_v + width)
        + n_v * sqrt((n_l - n_l * width) * n_l + width);
    let visibility = 0.5 / ((masking + 1e-6) * PI);
    let fresnel = REFLECTANCE + pow(1.0 - v_h, 5.0) * (1.0 - REFLECTANCE);
    let specular = fresnel * distribution * visibility * surface.specular * light.specular;

    let grazing = surface.roughness * 0.5 + 2.0 * v_h * v_h * surface.roughness - 1.0;
    let scatter = (1.0 + grazing * pow(1.0 - n_l, 5.0)) * (1.0 + grazing * pow(1.0 - n_v, 5.0));
    let energy = mix(1.0, 1.0 / 1.51, surface.roughness);
    let diffuse = scatter * energy * (1.0 - fresnel) / PI * color * light.diffuse;
    // Gazebo's lights are pi times as strong as their color.
    return n_l * PI * (specular + diffuse);
}

fn shadow(light: Light, in: VertexOutput, normal: vec3<f32>) -> f32 {
    let view_z = dot(
        vec4(view.view_from_world[0].z, view.view_from_world[1].z, view.view_from_world[2].z, view.view_from_world[3].z),
        in.world_position,
    );
    for (var i = 0u; i < shadow_lights.n_directional_lights; i++) {
        if (dot(shadow_lights.directional_lights[i].direction_to_light, light.direction) < -0.999999) {
            return fetch_directional_shadow(i, in.world_position, normal, view_z, in.position.xy);
        }
    }
    return 1.0;
}

@fragment
fn fragment(in: VertexOutput) -> FragmentOutput {
    var normal = in.world_normal;
    let position = in.world_position.xyz;
    // Not in the branch: derivatives need every fragment to take them.
    let flat_normal = normalize(cross(dpdy(position), dpdx(position)));
    if (dot(normal, normal) < 0.25) {
        normal = flat_normal;
    }
    normal = normalize(normal);
    let to_eye = normalize(view.world_position - position);
    var diffuse = surface.diffuse;
    @if(VERTEX_UVS_A) {
        diffuse *= textureSample(texture, texture_sampler, in.uv).rgb;
    }
    var color = surface.emissive + surface.ambient * diffuse;
    for (var i = 0u; i < surface.light_count; i++) {
        let light = surface.lights[i];
        if (light.has_position == 0u) {
            var received = reflected(light, diffuse, normal, -light.direction, to_eye);
            if (light.casts_shadows != 0u) {
                received *= shadow(light, in, normal);
            }
            color += received;
            continue;
        }
        let offset = light.position - position;
        let distance = length(offset);
        let to_light = offset / distance;
        let cosine = dot(-to_light, light.direction);
        if (distance > light.range || cosine < light.cos_outer) {
            continue;
        }
        let cone = pow(saturate((cosine - light.cos_outer) * light.cone_scale), light.falloff);
        // Ogre 2 has one half here for whatever the constant factor is.
        let attenuation = (1.0 - distance / light.range)
            / (0.5 + (light.linear + light.quadratic * distance) * distance);
        color += attenuation * cone * reflected(light, diffuse, normal, to_light, to_eye);
    }
    var out: FragmentOutput;
    out.color = vec4(color, 1.0);
    return out;
}
