// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Place the warehouse on one shared data cache before Bevy starts its workers.
use rustix::thread::{CpuSet, sched_getaffinity, sched_setaffinity};
use std::{cmp::Reverse, collections::BTreeMap, error::Error, fs, path::Path};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

fn attribute(path: &Path, name: &str) -> Result<String> {
    let file = path.join(name);
    Ok(fs::read_to_string(&file)
        .map_err(|e| format!("cannot read {}: {e}", file.display()))?
        .trim()
        .to_owned())
}

// Linux exports canonical CPU lists (e.g. "0-7,16-23") as identities for
// the shared cache and the physical core. Only caller-allowed CPUs are used
// for placement; siblings outside the affinity mask merely identify a domain.
fn membership(path: &Path, name: &str, cpu: usize) -> Result<String> {
    let list = attribute(path, name)?;
    let mut present = false;
    for group in list.split(',') {
        let (first, last) = group.split_once('-').unwrap_or((group, group));
        let (lo, hi) = (first.parse::<usize>()?, last.parse::<usize>()?);
        if lo > hi {
            return Err(format!("invalid CPU range in {}", path.join(name).display()).into());
        }
        present |= (lo..=hi).contains(&cpu);
    }
    if !present {
        return Err(format!("CPU {cpu} is missing from {}", path.join(name).display()).into());
    }
    Ok(list)
}

fn select(root: &Path, allowed: CpuSet) -> Result<(Vec<usize>, u64)> {
    let mut caches = BTreeMap::new();
    for cpu in (0..CpuSet::MAX_CPU).filter(|&i| allowed.is_set(i)) {
        let node = root.join(format!("cpu{cpu}"));
        let core = membership(&node.join("topology"), "thread_siblings_list", cpu)?;
        let cache_dir = node.join("cache");
        let mut found = false;
        for entry in fs::read_dir(&cache_dir)
            .map_err(|e| format!("cannot list {}: {e}", cache_dir.display()))?
        {
            let entry = entry?;
            if !entry.file_name().to_string_lossy().starts_with("index") {
                continue;
            }
            let path = entry.path();
            if attribute(&path, "level")? != "3"
                || !matches!(attribute(&path, "type")?.as_str(), "Data" | "Unified")
            {
                continue;
            }
            if found {
                return Err(format!("ambiguous L3 data cache for CPU {cpu}").into());
            }
            found = true;
            let shared = membership(&path, "shared_cpu_list", cpu)?;
            let size = attribute(&path, "size")?;
            let kib = size
                .strip_suffix('K')
                .ok_or("expected Linux cache size in KiB")?
                .parse::<u64>()?;
            let (capacity, cores) = caches
                .entry(shared)
                .or_insert_with(|| (kib, BTreeMap::new()));
            if kib == 0 || kib != *capacity {
                return Err(format!("inconsistent L3 capacity for CPU {cpu}").into());
            }
            cores.entry(core.clone()).or_insert(cpu);
        }
        if !found {
            return Err(format!("no L3 data cache reported for allowed CPU {cpu}").into());
        }
    }
    caches
        .into_values()
        .map(|(kib, cores)| {
            let mut cpus: Vec<_> = cores.into_values().collect();
            cpus.sort_unstable();
            (cpus, kib)
        })
        .max_by_key(|(cpus, kib)| (cpus.len(), *kib, Reverse(cpus[0])))
        .ok_or_else(|| "empty CPU affinity mask".into())
}

pub(super) fn apply() -> Result<()> {
    let allowed = sched_getaffinity(None)?;
    let (cpus, kib) = select(Path::new("/sys/devices/system/cpu"), allowed)?;
    let mut selected = CpuSet::new();
    for &cpu in &cpus {
        selected.set(cpu);
    }
    sched_setaffinity(None, &selected)?;
    if sched_getaffinity(None)? != selected {
        return Err("kernel could not keep the requested CPU placement".into());
    }
    eprintln!("warehouse L3 placement: CPUs {cpus:?}, {kib} KiB shared");
    Ok(())
}

#[cfg(test)]
#[path = "cache_placement_tests.rs"]
mod tests;
