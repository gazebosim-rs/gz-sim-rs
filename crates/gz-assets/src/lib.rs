// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Bounded local and Fuel SDF loading before simulation construction.
pub mod mesh;

use gz_fuel_tools::{FuelClient, ResourceKind};
use sdformat::{ModelConfigWarning, Resource, ResourceResolver};
use std::{
    collections::BTreeMap,
    fs::{self, File},
    io::{self, Read},
    path::{Path, PathBuf},
    sync::Mutex,
};

#[derive(Debug, thiserror::Error)]
pub enum AssetError {
    #[error("resource was not found: {0}")]
    NotFound(String),
    #[error("{path}: {source}")]
    Io { path: PathBuf, source: io::Error },
    #[error("{0}: resource exceeds the configured XML byte limit")]
    TooLarge(PathBuf),
    #[error("{0}: XML must be UTF-8")]
    Utf8(PathBuf),
    #[error(transparent)]
    Config(#[from] sdformat::Diagnostic),
    #[error("resource diagnostic budget exceeded")]
    WarningLimit,
    #[error("resource diagnostic log was poisoned")]
    Poisoned,
    #[error("resource base directory must be absolute")]
    RelativeBase,
    #[error(transparent)]
    Fuel(#[from] gz_fuel_tools::Error),
    #[error("no usable cached Fuel model")]
    CacheMiss,
    #[error("no usable cached copy of Fuel world {0}")]
    WorldCacheMiss(String),
    #[error("Fuel world {0} has no .sdf file")]
    NoWorldFile(PathBuf),
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Warning {
    Config(ModelConfigWarning),
    LegacyManifest(PathBuf),
}

/// Snapshot of an explicit working directory and ordered lookup roots.
/// URI maps precede cwd; other roots follow it. Include lookup does not implicitly
/// search the including file's directory. URI suffixes retain native literal `%`.
/// Canonical file URLs are source identities, not a URL-decoding lookup policy.
#[derive(Debug)]
pub struct LocalResources {
    cwd: PathBuf,
    roots: Vec<PathBuf>,
    uri_paths: BTreeMap<String, Vec<PathBuf>>,
    max_bytes: u64,
    warnings: Mutex<Vec<Warning>>,
    max_warnings: usize,
    fuel: Option<FuelClient>,
    download: bool,
}

fn is_http(uri: &str) -> bool {
    let scheme = uri.split_once("://").map_or("", |(scheme, _)| scheme);
    scheme.eq_ignore_ascii_case("http") || scheme.eq_ignore_ascii_case("https")
}

impl LocalResources {
    pub fn new(cwd: PathBuf, roots: Vec<PathBuf>, max_bytes: u64) -> Result<Self, AssetError> {
        if !cwd.is_absolute() {
            return Err(AssetError::RelativeBase);
        }
        Ok(Self {
            cwd,
            roots,
            uri_paths: BTreeMap::new(),
            max_bytes,
            warnings: Mutex::new(Vec::new()),
            max_warnings: 1024,
            fuel: None,
            download: false,
        })
    }

    /// Enables cache-only Fuel lookup after local paths miss.
    /// Construction, URL parsing and cache lookup make no network request.
    pub fn with_cached_fuel(mut self, client: FuelClient) -> Self {
        self.fuel = Some(client);
        self.download = false;
        self
    }

    /// Like [`Self::with_cached_fuel`], but a cache miss downloads the resource
    /// and its dependencies into the client's cache instead of failing.
    pub fn with_downloading_fuel(mut self, client: FuelClient) -> Self {
        self.fuel = Some(client);
        self.download = true;
        self
    }

    pub fn add_uri_path(&mut self, prefix: String, root: PathBuf) {
        self.uri_paths.entry(prefix).or_default().push(root);
    }

    pub fn set_warning_limit(&mut self, limit: usize) {
        self.max_warnings = limit;
    }

    pub fn take_warnings(&self) -> Result<Vec<Warning>, AssetError> {
        Ok(std::mem::take(
            &mut *self.warnings.lock().map_err(|_| AssetError::Poisoned)?,
        ))
    }

    /// Reads an explicit path, selecting model.config (or legacy manifest.xml)
    /// once if it is a directory. Selection never downloads or retries another file.
    pub fn read_path(&self, path: &Path) -> Result<Resource, AssetError> {
        let path = self.cwd.join(path);
        let metadata = fs::metadata(&path).map_err(|source| AssetError::Io {
            path: path.clone(),
            source,
        })?;
        let path = if metadata.is_dir() {
            self.model_file(&path)?
        } else {
            path
        };
        let (canonical, canonical_uri) = canonical_source(&path)?;
        let xml = self.read_text(&canonical)?;
        Ok(Resource { canonical_uri, xml })
    }

    /// Reads a world file, or the world that a Fuel URL names: from the cache, or
    /// downloaded if [`Self::with_downloading_fuel`] allows it.
    pub fn read_world(&self, world: &Path) -> Result<Resource, AssetError> {
        let url = world.to_str().filter(|text| is_http(text));
        let (Some(url), Some(client)) = (url, &self.fuel) else {
            return self.read_path(world);
        };
        let directory = self
            .fuel_directory(client, ResourceKind::World, url)?
            .ok_or_else(|| AssetError::WorldCacheMiss(url.into()))?;
        let entries = fs::read_dir(&directory).map_err(|source| AssetError::Io {
            path: directory.clone(),
            source,
        })?;
        // As upstream, a world's file is known by its extension alone.
        let file = entries
            .filter_map(|entry| Some(entry.ok()?.path()))
            .filter(|path| path.extension().is_some_and(|extension| extension == "sdf"))
            .filter(|path| path.is_file())
            .min();
        self.read_path(&file.ok_or(AssetError::NoWorldFile(directory))?)
    }

    /// A Fuel resource's directory in the cache, downloaded first if that is allowed.
    fn fuel_directory(
        &self,
        client: &FuelClient,
        kind: ResourceKind,
        url: &str,
    ) -> Result<Option<PathBuf>, AssetError> {
        let id = client.parse(url, kind)?;
        Ok(match client.cached(kind, &id) {
            None if self.download => Some(client.download(kind, &id, &[])?.path),
            cached => cached,
        })
    }

    /// The local file or directory that a URI such as `model://robot/meshes/arm.stl` names.
    pub fn find(&self, uri: &str) -> Option<PathBuf> {
        // Native lookup treats every failed stat as a nonmatching candidate.
        for (prefix, roots) in &self.uri_paths {
            if let Some(suffix) = uri.strip_prefix(prefix) {
                for root in roots {
                    let path = append(&self.cwd.join(root), suffix);
                    if fs::metadata(&path).is_ok() {
                        return Some(path);
                    }
                }
            }
        }
        let suffix = uri.split_once("://").map_or(uri, |(_, suffix)| suffix);
        let direct = Path::new(suffix)
            .is_absolute()
            .then(|| PathBuf::from(suffix));
        std::iter::once(append(&self.cwd, suffix))
            .chain(direct)
            .chain(
                self.roots
                    .iter()
                    .map(|root| append(&self.cwd.join(root), suffix)),
            )
            .find(|path| fs::metadata(path).is_ok())
    }

    /// Point each mesh of these models that has a `model://` or `package://` URI, or the URL
    /// of a file in a cached Fuel model, to the local file. One that is not found stays as
    /// it is.
    pub fn locate_meshes(&self, models: &mut [sdformat::Model]) {
        for model in models {
            self.locate_meshes(&mut model.models);
            for link in &mut model.links {
                let collisions = link.collisions.iter_mut().map(|c| &mut c.geometry);
                let visuals = link.visuals.iter_mut().filter_map(|v| v.geometry.as_mut());
                for geometry in collisions.chain(visuals) {
                    if let sdformat::Geometry::Mesh(mesh) = geometry
                        && let Some(path) = self.mesh_file(&mesh.uri)
                        && let Some(uri) = unresolved_source(&path)
                    {
                        // The mesh is this file, whatever document names it, also one of no file.
                        mesh.source.uri.clone_from(&uri);
                        mesh.uri = uri;
                    }
                }
            }
        }
    }

    fn mesh_file(&self, uri: &str) -> Option<PathBuf> {
        if is_resource(uri) {
            return self.find(uri);
        }
        // Fuel gives a model it installs such URLs in place of its `model://` URIs.
        let (model, file) = uri.split_once("/files/")?;
        let client = self.fuel.as_ref()?;
        let id = client.parse(model, ResourceKind::Model).ok()?;
        let path = client.cached(ResourceKind::Model, &id)?.join(file);
        path.is_file().then_some(path)
    }

    pub fn load_uri(&self, uri: &str) -> Result<Resource, AssetError> {
        if let Some(path) = self.find(uri) {
            return self.read_path(&path);
        }
        if let Some(client) = &self.fuel
            && is_http(uri)
        {
            let path = self.fuel_directory(client, ResourceKind::Model, uri)?;
            return self.read_path(&path.ok_or(AssetError::CacheMiss)?);
        }
        Err(AssetError::NotFound(uri.into()))
    }

    fn read_text(&self, path: &Path) -> Result<String, AssetError> {
        let read = || -> Result<Vec<u8>, io::Error> {
            let mut bytes = Vec::new();
            File::open(path)?
                .take(self.max_bytes.saturating_add(1))
                .read_to_end(&mut bytes)?;
            Ok(bytes)
        };
        let bytes = read().map_err(|source| AssetError::Io {
            path: path.into(),
            source,
        })?;
        if bytes.len() as u64 > self.max_bytes {
            return Err(AssetError::TooLarge(path.into()));
        }
        String::from_utf8(bytes).map_err(|_| AssetError::Utf8(path.into()))
    }

    fn model_file(&self, directory: &Path) -> Result<PathBuf, AssetError> {
        let mut path = directory.join("model.config");
        let legacy = fs::metadata(&path).is_err();
        if legacy {
            path = directory.join("manifest.xml");
        }
        let (canonical, source) = canonical_source(&path)?;
        if legacy {
            self.record_warnings(vec![Warning::LegacyManifest(path)])?;
        }
        let xml = self.read_text(&canonical)?;
        let selection = sdformat::select_model_config(&xml, &source)?;
        let warnings: Vec<_> = selection
            .warnings
            .into_iter()
            .map(Warning::Config)
            .collect();
        self.record_warnings(warnings)?;
        Ok(append(directory, &selection.file_name))
    }

    fn record_warnings(&self, warnings: Vec<Warning>) -> Result<(), AssetError> {
        let mut log = self.warnings.lock().map_err(|_| AssetError::Poisoned)?;
        if warnings.len() > self.max_warnings.saturating_sub(log.len()) {
            return Err(AssetError::WarningLimit);
        }
        log.extend(warnings);
        Ok(())
    }
}

fn canonical_source(path: &Path) -> Result<(PathBuf, String), AssetError> {
    let canonical = fs::canonicalize(path).map_err(|source| AssetError::Io {
        path: path.into(),
        source,
    })?;
    let uri = url::Url::from_file_path(&canonical)
        .map_err(|_| AssetError::RelativeBase)?
        .into();
    Ok((canonical, uri))
}

/// Whether the resource paths are to have it: `model://`, or `package://` from ROS.
pub fn is_resource(uri: &str) -> bool {
    uri.split_once("://").is_some_and(|(scheme, _)| {
        scheme.eq_ignore_ascii_case("model") || scheme.eq_ignore_ascii_case("package")
    })
}

/// A file's URL that keeps a symlink in its place, for the checks on what it points to.
fn unresolved_source(path: &Path) -> Option<String> {
    let directory = fs::canonicalize(path.parent()?).ok()?;
    let url = url::Url::from_file_path(directory.join(path.file_name()?));
    Some(url.ok()?.into())
}

// Gazebo concatenates even absolute-looking suffixes; Path::join discards the root.
fn append(base: &Path, suffix: &str) -> PathBuf {
    let mut path = base.as_os_str().to_owned();
    path.push(std::path::MAIN_SEPARATOR_STR);
    path.push(suffix);
    path.into()
}

impl ResourceResolver for LocalResources {
    fn resolve(&self, uri: &str, _parent: &str) -> Result<Resource, String> {
        self.load_uri(uri).map_err(|error| error.to_string())
    }
}
