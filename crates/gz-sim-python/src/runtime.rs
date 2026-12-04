// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use pyo3::{exceptions::PyImportError, prelude::*};
use std::io::Read;

pub(crate) fn supported(
    implementation: &str,
    major: u8,
    minor: u8,
    gil_disabled: bool,
    os: &str,
) -> bool {
    cfg!(all(target_os = "linux", target_arch = "x86_64"))
        && implementation == "cpython"
        && major == 3
        && minor == 12
        && !gil_disabled
        && os
            .lines()
            .any(|line| line == "ID=ubuntu" || line == "ID=\"ubuntu\"")
        && os
            .lines()
            .any(|line| line == "VERSION_ID=\"24.04\"" || line == "VERSION_ID=24.04")
}

/// Import admits the supported interpreter, not a transport or simulator.
pub(crate) fn admit(py: Python<'_>) -> PyResult<()> {
    let sys = py.import("sys")?;
    let implementation: String = sys.getattr("implementation")?.getattr("name")?.extract()?;
    let version = sys.getattr("version_info")?;
    let major: u8 = version.getattr("major")?.extract()?;
    let minor: u8 = version.getattr("minor")?.extract()?;
    let disabled: Option<i32> = py
        .import("sysconfig")?
        .call_method1("get_config_var", ("Py_GIL_DISABLED",))?
        .extract()?;
    let mut os = String::new();
    std::fs::File::open("/etc/os-release")
        .and_then(|file| file.take(16_385).read_to_string(&mut os))
        .map_err(|_| PyImportError::new_err("cannot admit Ubuntu 24.04 runtime"))?;
    if os.len() > 16_384
        || !supported(
            &implementation,
            major,
            minor,
            disabled.unwrap_or(0) != 0,
            &os,
        )
    {
        return Err(PyImportError::new_err(
            "requires Ubuntu 24.04 x86_64 GIL-enabled CPython 3.12",
        ));
    }
    Ok(())
}
