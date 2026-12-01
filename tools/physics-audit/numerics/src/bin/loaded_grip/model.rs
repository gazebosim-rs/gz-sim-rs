// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::{Result, require};
use roxmltree::Node;

#[derive(Debug)]
pub(super) struct Model {
    pub mass: f64,
    pub moving_mass: f64,
    pub mu: f64,
    pub area: f64,
    pub gravity: f64,
    pub dt: f64,
}

fn element<'a>(parent: Node<'a, 'a>, tag: &str, name: Option<&str>) -> Result<Node<'a, 'a>> {
    let mut matches = parent.children().filter(|n| {
        n.has_tag_name(tag) && name.is_none_or(|name| n.attribute("name") == Some(name))
    });
    let node = matches
        .next()
        .ok_or_else(|| format!("missing SDF {tag} {name:?}"))?;
    require(matches.next().is_none(), "ambiguous SDF element")?;
    Ok(node)
}

fn child<'a>(node: Node<'a, 'a>, tag: &str) -> Result<Node<'a, 'a>> {
    element(node, tag, None)
}

fn values<const N: usize>(node: Node<'_, '_>) -> Result<[f64; N]> {
    let vals: Vec<f64> = node
        .text()
        .ok_or("empty physical quantity")?
        .split_whitespace()
        .map(str::parse)
        .collect::<std::result::Result<_, _>>()?;
    require(
        vals.iter().all(|x| x.is_finite()),
        "nonfinite physical quantity",
    )?;
    vals.try_into()
        .map_err(|_| "wrong physical quantity dimension".into())
}

fn scalar(node: Node<'_, '_>, tag: &str) -> Result<f64> {
    Ok(values::<1>(child(node, tag)?)?[0])
}

fn mass(link: Node<'_, '_>) -> Result<f64> {
    let value = scalar(child(link, "inertial")?, "mass")?;
    require(value > 0., "nonpositive rigid body mass")?;
    Ok(value)
}

fn surface(link: Node<'_, '_>) -> Result<(f64, [f64; 3])> {
    let c = child(link, "collision")?;
    let ode = child(child(child(c, "surface")?, "friction")?, "ode")?;
    let mu = scalar(ode, "mu")?;
    require(
        mu > 0. && mu == scalar(ode, "mu2")?,
        "expected positive isotropic friction",
    )?;
    let size = values(child(child(child(c, "geometry")?, "box")?, "size")?)?;
    require(size.iter().all(|&s| s > 0.), "nonpositive box dimension")?;
    Ok((mu, size))
}

pub(super) fn from_sdf(xml: &str) -> Result<Model> {
    let doc = roxmltree::Document::parse(xml)?;
    let world = child(doc.root_element(), "world")?;
    let [gx, gy, gz] = values(child(world, "gravity")?)?;
    let dt = scalar(child(world, "physics")?, "max_step_size")?;
    require(
        gx == 0. && gy == 0. && gz < 0. && dt > 0.,
        "expected downward gravity and positive timestep",
    )?;
    let gripper = element(world, "model", Some("gripper"))?;
    let wrist = element(gripper, "link", Some("wrist"))?;
    let left = element(gripper, "link", Some("left"))?;
    let right = element(gripper, "link", Some("right"))?;
    let parcel = element(
        element(world, "model", Some("parcel"))?,
        "link",
        Some("body"),
    )?;
    let inertial = child(parcel, "inertial")?;
    if let Some(pose) = inertial.children().find(|n| n.has_tag_name("pose")) {
        require(
            values::<6>(pose)?[..3] == [0.; 3],
            "force reference requires a centered payload",
        )?;
    }
    let (mu, box_size) = surface(parcel)?;
    for pad in [left, right] {
        let (pad_mu, pad_size) = surface(pad)?;
        require(
            mu == pad_mu && pad_size[1] >= box_size[1] && pad_size[2] >= box_size[2],
            "nominal parcel face must fit between matching friction pads",
        )?;
    }
    let payload_mass = mass(parcel)?;
    Ok(Model {
        mass: payload_mass,
        moving_mass: mass(wrist)? + mass(left)? + mass(right)? + payload_mass,
        mu,
        area: box_size[1] * box_size[2],
        gravity: -gz,
        dt,
    })
}
