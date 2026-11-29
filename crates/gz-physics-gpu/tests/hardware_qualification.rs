// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Exercise the renderer graph’s Vulkan physics tests on identified implementations.
use serde_json::{Value, json};
use sha2::{Digest, Sha256};
use std::{
    collections::BTreeMap,
    env,
    error::Error,
    fs, io,
    path::{Path, PathBuf},
    process::Command,
};

type Result<T> = std::result::Result<T, Box<dyn Error>>;
const TARGETS: &[&str] = &[
    "gz-physics-gpu/src/lib.rs",
    "gz-physics-gpu/tests/contact_profile.rs",
    "gz-physics-gpu/tests/oblique_contact.rs",
    "gz-physics-gpu/tests/resident_observation.rs",
    "gz-physics-gpu/tests/scheduled_batch.rs",
    "gz-physics-gpu/tests/sphere_pair.rs",
    "gz-physics-gpu/tests/supported_pair.rs",
    "gz-sim-scene/tests/gpu_automatic.rs",
    "gz-sim-scene/tests/gpu_resident_sdf.rs",
    "gz-sim-scene/tests/gpu_sdf.rs",
    "gz-sim-scene/tests/gpu_sdf_tool.rs",
    "gz-sim-scene/tests/gpu_sensors.rs",
    "gz-sim-scene/tests/native_gpu.rs",
    "gz-sim-cli/tests/gpu_sensor_transport.rs",
    "gz-sim-server/src/lib.rs",
    "gz-sim-server/tests/gpu_commanded_tool.rs",
];

fn digest(path: &Path) -> Result<String> {
    let mut hash = Sha256::new();
    io::copy(&mut fs::File::open(path)?, &mut hash)?;
    Ok(format!("{:x}", hash.finalize()))
}

fn executables(
    artifacts: &[Value],
    targets: &[&str],
    root: &Path,
    target: &Path,
) -> Result<BTreeMap<String, PathBuf>> {
    let mut found = BTreeMap::new();
    for a in artifacts.iter().filter(|a| a["profile"]["test"] == true) {
        let Some(src) = a["target"]["src_path"]
            .as_str()
            .and_then(|s| Path::new(s).strip_prefix(root).ok())
            .and_then(Path::to_str)
        else {
            continue;
        };
        if !targets.contains(&src) {
            continue;
        }
        let path = PathBuf::from(a["executable"].as_str().ok_or("missing test executable")?);
        if !path.is_file() || path.is_symlink() || !path.canonicalize()?.starts_with(target) {
            return Err(format!("unexpected Cargo test executable {path:?}").into());
        }
        if found
            .insert(src.to_owned(), path.clone())
            .is_some_and(|previous| previous != path)
        {
            return Err(format!("ambiguous Cargo artifacts for {src}").into());
        }
    }
    for &name in targets {
        if !found.contains_key(name) {
            return Err(format!("missing Vulkan test target {name}").into());
        }
    }
    Ok(found)
}

#[test]
#[ignore = "requires an explicitly selected hardware f64 Vulkan adapter and an exact renderer build"]
fn selected_hardware_physics() -> Result<()> {
    let adapter = env::var("GZ_GPU_ADAPTER")?;
    qualify(&adapter, TARGETS, false)
}

#[test]
#[ignore = "requires the renderer build and Mesa llvmpipe with real f64 shader execution"]
fn selected_software_physics() -> Result<()> {
    qualify("llvmpipe", TARGETS, true)
}

fn qualify(adapter: &str, targets: &[&str], software: bool) -> Result<()> {
    let label = if software {
        "gpu-software"
    } else {
        "gpu-hardware"
    };
    let directory = PathBuf::from(
        env::var_os("GZ_GPU_PROFILE_EVIDENCE").ok_or("missing renderer evidence directory")?,
    );
    let target =
        PathBuf::from(env::var_os("CARGO_TARGET_DIR").ok_or("missing Cargo target directory")?)
            .canonicalize()?;
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .ancestors()
        .nth(1)
        .unwrap()
        .to_owned();
    let artifacts: Vec<Value> = serde_json::from_slice(&fs::read(
        directory.join(format!("{label}-artifacts.json")),
    )?)?;
    let binaries = executables(&artifacts, targets, &root, &target)?;
    let mut receipts = vec![];
    let identity = adapter_identity(adapter, software)?;
    for (source, exe) in binaries {
        let list = Command::new(&exe).args(["--ignored", "--list"]).output()?;
        let stdout = String::from_utf8(list.stdout)?;
        let cases: Vec<_> = stdout
            .lines()
            .filter_map(|s| s.strip_suffix(": test"))
            .collect();
        if !list.status.success() || cases.is_empty() {
            return Err(format!(
                "no runnable {label} cases in {source}: {}",
                String::from_utf8_lossy(&list.stderr)
            )
            .into());
        }
        let hash = digest(&exe)?;
        let mut command = Command::new(&exe);
        command
            .args(["--ignored", "--test-threads=1", "--nocapture"])
            .env_remove("GZ_GPU_QUALIFICATION_WORKER")
            .env_remove("GZ_GPU_TEST_SOFTWARE")
            .env("GZ_GPU_ADAPTER", adapter);
        if software {
            command.env("GZ_GPU_TEST_SOFTWARE", "llvmpipe");
        }
        let output = command.output()?;
        let name = exe.file_name().unwrap().to_string_lossy();
        let prefix = if software { "gpu-software" } else { "gpu" };
        fs::write(
            directory.join(format!("{prefix}-{name}.stdout")),
            &output.stdout,
        )?;
        fs::write(
            directory.join(format!("{prefix}-{name}.stderr")),
            &output.stderr,
        )?;
        let expected = format!(
            "test result: ok. {} passed; 0 failed; 0 ignored;",
            cases.len()
        );
        if !output.status.success()
            || !String::from_utf8_lossy(&output.stdout)
                .lines()
                .rev()
                .find(|s| s.starts_with("test result: "))
                .is_some_and(|s| s.starts_with(&expected))
            || digest(&exe)? != hash
        {
            return Err(format!(
                "{label} failed for {source}, see {prefix}-{name}.stdout and .stderr"
            )
            .into());
        }
        receipts.push(json!({"source":source,"executable":exe,"sha256":hash,"passed":cases}));
    }
    let receipt = json!({"adapter":adapter,"implementation":identity,"targets":receipts});
    fs::write(
        directory.join(format!("{label}.json")),
        serde_json::to_vec_pretty(&receipt)?,
    )?;
    Ok(())
}

fn adapter_identity(selector: &str, software: bool) -> Result<Value> {
    let mut descriptor = wgpu::InstanceDescriptor::new_without_display_handle();
    descriptor.backends = wgpu::Backends::VULKAN;
    let instance = wgpu::Instance::new(descriptor);
    let mut matches = pollster::block_on(instance.enumerate_adapters(wgpu::Backends::VULKAN))
        .into_iter()
        .filter(|a| {
            let info = a.get_info();
            if software {
                info.device_type == wgpu::DeviceType::Cpu
                    && info.driver == "llvmpipe"
                    && info.name.starts_with("llvmpipe (")
            } else {
                matches!(
                    info.device_type,
                    wgpu::DeviceType::DiscreteGpu | wgpu::DeviceType::IntegratedGpu
                ) && info
                    .name
                    .to_lowercase()
                    .contains(&selector.trim().to_lowercase())
            }
        });
    let adapter = matches
        .next()
        .ok_or("selected Vulkan implementation is unavailable")?;
    if matches.next().is_some() || !adapter.features().contains(wgpu::Features::SHADER_F64) {
        return Err(
            "selected Vulkan implementation must be unique and support native shader f64".into(),
        );
    }
    let info = adapter.get_info();
    Ok(
        json!({"name":info.name,"driver":info.driver,"driver_info":info.driver_info,"vendor":info.vendor,
              "backend":format!("{:?}",info.backend),"device_type":format!("{:?}",info.device_type),"shader_f64":true}),
    )
}

#[test]
#[ignore = "run against an ordinary Cargo build with the llvmpipe test environment enabled"]
fn ordinary_build_rejects_the_software_qualification_selector() -> Result<()> {
    assert_eq!(env::var("GZ_GPU_TEST_SOFTWARE").as_deref(), Ok("llvmpipe"));
    adapter_identity("llvmpipe", true)?;
    let lane = gz_physics_gpu::Lane {
        anchor_z: 0.1,
        anchor_v: 0.05,
        bob_z: 0.35,
        bob_v: 0.05,
        rigid_z: 0.5,
        rigid_v: -0.1,
        rest_length: 0.25,
        compliance: 0.0001,
        bob_inverse_mass: 1.5,
        rigid_inverse_mass: 0.8,
        combined_radius: 0.1,
        last_receiver_impulse_z: 0.0,
    };
    assert!(
        matches!(gz_physics_gpu::GpuBatch::new("llvmpipe", vec![lane]),
                     Err(gz_physics_gpu::GpuError::NoAdapter(name)) if name == "llvmpipe")
    );
    Ok(())
}
