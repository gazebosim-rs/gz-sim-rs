// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use crate::owner::{Error, Owner};
use roxmltree::{Document, Node, ParsingOptions};

pub(crate) const MAX_SDF_BYTES: usize = 16_384;

fn whitespace_or_comment(node: Node<'_, '_>) -> bool {
    node.is_comment()
        || node
            .text()
            .is_some_and(|value| node.is_text() && value.trim().is_empty())
}

/// Validate the raw document before typed defaults erase explicit configuration.
/// The maintained SDF parser still decides version/name validity; no resource IO occurs.
pub(crate) fn world_name(xml: &str) -> Result<String, Error> {
    if xml.len() > MAX_SDF_BYTES {
        return Err(Error::value("SDF string exceeds 16384 UTF-8 bytes"));
    }
    if xml.contains("<!DOCTYPE") {
        return Err(Error::value("DTD configuration is unsupported"));
    }
    let document = Document::parse_with_options(
        xml,
        ParsingOptions {
            allow_dtd: false,
            nodes_limit: 1024,
        },
    )
    .map_err(|error| Error::value(error.to_string()))?;
    let sdf = document.root_element();
    if sdf.tag_name().name() != "sdf"
        || sdf.namespaces().next().is_some()
        || sdf.attributes().len() != 1
        || sdf.attribute("version").is_none()
        || document
            .root()
            .children()
            .any(|node| node != sdf && !whitespace_or_comment(node))
    {
        return Err(Error::value(
            "expected an unqualified sdf root with only a version attribute",
        ));
    }
    let mut elements = sdf.children().filter(|node| !whitespace_or_comment(*node));
    let world = elements
        .next()
        .ok_or_else(|| Error::value("one empty named world is required"))?;
    if elements.next().is_some()
        || !world.is_element()
        || world.tag_name().name() != "world"
        || world.namespaces().next().is_some()
        || world.attributes().len() != 1
        || world.attribute("name").is_none()
        || world.children().any(|node| !whitespace_or_comment(node))
    {
        return Err(Error::value("only one empty named world is supported"));
    }
    let parsed = sdformat::load_str(xml, "python-sdf-string", &sdformat::NoResources)
        .map_err(|error| Error::value(error.to_string()))?;
    let [world] = parsed.worlds.as_slice() else {
        return Err(Error::value("one world is required"));
    };
    if !parsed.models.is_empty() || gz_sim_server::as_valid_topic(&world.name).is_empty() {
        return Err(Error::value("world has no usable endpoint name"));
    }
    Ok(world.name.clone())
}

pub(crate) struct Configuration(pub(crate) Owner<String>);

impl Configuration {
    pub(crate) fn new() -> Self {
        Self(Owner::new(String::new()))
    }
    pub(crate) fn snapshot(&self) -> Result<String, Error> {
        Ok(self.0.get()?.clone())
    }
    pub(crate) fn set(&self, xml: String) -> Result<(), Error> {
        self.0.check_thread()?;
        world_name(&xml)?;
        *self.0.get()? = xml;
        Ok(())
    }
}
