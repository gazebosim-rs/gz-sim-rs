// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

fn mask(cpus: &[usize]) -> CpuSet {
    let mut allowed = CpuSet::new();
    for &cpu in cpus {
        allowed.set(cpu);
    }
    allowed
}

fn cache(path: &Path, level: &str, kind: &str, members: &str, size: &str) {
    fs::create_dir_all(path).unwrap();
    for (k, v) in [
        ("level", level),
        ("type", kind),
        ("shared_cpu_list", members),
        ("size", size),
    ] {
        fs::write(path.join(k), v).unwrap();
    }
}

fn cpu(root: &Path, id: usize, siblings: &str, members: &str, kib: u64) {
    let node = root.join(format!("cpu{id}"));
    fs::create_dir_all(node.join("topology")).unwrap();
    fs::write(node.join("topology/thread_siblings_list"), siblings).unwrap();
    fs::create_dir_all(node.join("cache/power")).unwrap();
    cache(&node.join("cache/index0"), "1", "Data", siblings, "32K");
    cache(
        &node.join("cache/index2"),
        "3",
        "Instruction",
        members,
        "16K",
    );
    cache(
        &node.join("cache/index4"),
        "3",
        "Unified",
        members,
        &format!("{kib}K"),
    );
}

#[test]
fn placement_ranks_allowed_cores_then_cache_then_lowest_logical_cpu() {
    let tmp = tempfile::tempdir().unwrap();
    let root = tmp.path();
    for (id, core, l3, kib) in [
        (0, "0,4", "0-1,4-5", 32),
        (1, "1,5", "0-1,4-5", 32),
        (2, "2,6", "2-3,6-7", 96),
        (3, "3,7", "2-3,6-7", 96),
        (4, "0,4", "0-1,4-5", 32),
        (5, "1,5", "0-1,4-5", 32),
        (6, "2,6", "2-3,6-7", 96),
        (7, "3,7", "2-3,6-7", 96),
    ] {
        cpu(root, id, core, l3, kib);
    }
    assert_eq!(
        select(root, mask(&[0, 1, 2, 3, 4, 5, 6, 7])).unwrap(),
        (vec![2, 3], 96)
    );
    // Two hardware threads on the big cache share a single physical core.
    assert_eq!(select(root, mask(&[0, 5, 2, 6])).unwrap(), (vec![0, 5], 32));
    assert_eq!(select(root, mask(&[5, 6])).unwrap(), (vec![6], 96));
    // Equal capacity and core count choose the lowest eligible CPU.
    fs::write(root.join("cpu6/cache/index4/size"), "32K").unwrap();
    assert_eq!(select(root, mask(&[5, 6])).unwrap(), (vec![5], 32));
}

#[test]
fn incomplete_or_contradictory_topology_refuses_placement() {
    let tmp = tempfile::tempdir().unwrap();
    let root = tmp.path();
    let only = mask(&[3]);
    assert!(select(root, CpuSet::new()).is_err());
    assert!(select(root, only).is_err());
    cpu(root, 3, "3", "3-4", 32);
    cpu(root, 4, "4", "3-4", 64);
    assert!(select(root, mask(&[3, 4])).is_err());
    let cache_dir = root.join("cpu3/cache");
    let index = cache_dir.join("index4");
    for invalid in ["0K", "badK", "32"] {
        fs::write(index.join("size"), invalid).unwrap();
        assert!(select(root, only).is_err());
    }
    fs::write(index.join("size"), "64K").unwrap();
    for invalid in ["4,6-12", "3,foo", "3,9-8", "2-x"] {
        fs::write(index.join("shared_cpu_list"), invalid).unwrap();
        assert!(select(root, only).is_err());
    }
    fs::write(index.join("shared_cpu_list"), "3-4").unwrap();
    cache(&cache_dir.join("index7"), "3", "Data", "3-4", "64K");
    assert!(select(root, only).is_err());
    fs::remove_dir_all(index).unwrap();
    fs::remove_dir_all(cache_dir.join("index7")).unwrap();
    assert!(select(root, only).is_err());
    fs::remove_dir_all(cache_dir).unwrap();
    assert!(select(root, only).is_err());
}
