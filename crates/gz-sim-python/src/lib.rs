// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Focused real-Server Python workflow; other native Python APIs remain unsupported.
mod config;
mod owner;
mod runtime;
mod server;

use config::Configuration;
use owner::Error;
use pyo3::{
    exceptions::{PyRuntimeError, PyValueError},
    prelude::*,
    types::PyInt,
};
use server::ServerOwner;

fn python_error(error: Error) -> PyErr {
    match error {
        Error::Value(message) => PyValueError::new_err(message),
        Error::Runtime(message) => PyRuntimeError::new_err(message),
    }
}

/// Exact built-in integers only: no user __index__ callback or subclass coercion.
/// The caller checks creator ownership before this attached range admission.
fn unsigned_argument(value: &Bound<'_, PyAny>) -> PyResult<u64> {
    if !value.is_exact_instance_of::<PyInt>() {
        return Err(PyValueError::new_err(
            "expected an exact nonnegative built-in integer",
        ));
    }
    value
        .extract::<u64>()
        .map_err(|_| PyValueError::new_err("integer is outside the supported u64 range"))
}

#[pyclass(name = "ServerConfig", module = "gz.sim._gz_sim_rs", frozen)]
struct ServerConfig {
    core: Configuration,
}

#[pymethods]
impl ServerConfig {
    #[new]
    fn new() -> Self {
        Self {
            core: Configuration::new(),
        }
    }

    fn set_sdf_string(&self, xml: String) -> PyResult<()> {
        self.core.set(xml).map_err(python_error)
    }

    fn sdf_string(&self) -> PyResult<String> {
        self.core.snapshot().map_err(python_error)
    }

    fn sdf_file(&self) -> PyResult<&'static str> {
        self.core.0.check_thread().map_err(python_error)?;
        Ok("")
    }
}

#[pyclass(name = "Server", module = "gz.sim._gz_sim_rs", frozen)]
struct PythonServer {
    core: ServerOwner,
}

#[pymethods]
impl PythonServer {
    #[new]
    fn new(py: Python<'_>, config: &ServerConfig) -> PyResult<Self> {
        let xml = config.core.snapshot().map_err(python_error)?;
        py.detach(move || ServerOwner::new(xml))
            .map(|core| Self { core })
            .map_err(python_error)
    }

    fn run(
        &self,
        py: Python<'_>,
        blocking: bool,
        iterations: &Bound<'_, PyAny>,
        paused: bool,
    ) -> PyResult<bool> {
        let core = &self.core;
        core.0.check_thread().map_err(python_error)?;
        let iterations = unsigned_argument(iterations)?;
        py.detach(move || core.run(blocking, iterations, paused))
            .map_err(python_error)
    }

    fn has_entity(
        &self,
        py: Python<'_>,
        name: String,
        runner_id: &Bound<'_, PyAny>,
    ) -> PyResult<bool> {
        let core = &self.core;
        core.0.check_thread().map_err(python_error)?;
        let runner_id = unsigned_argument(runner_id)?;
        py.detach(move || core.has_entity(&name, runner_id))
            .map_err(python_error)
    }

    fn close(&self, py: Python<'_>) -> PyResult<()> {
        let core = &self.core;
        core.0.check_thread().map_err(python_error)?;
        py.detach(move || core.close()).map_err(python_error)
    }

    fn __enter__<'py>(slf: PyRef<'py, Self>, py: Python<'py>) -> PyResult<PyRef<'py, Self>> {
        let core = &slf.core;
        core.0.check_thread().map_err(python_error)?;
        py.detach(move || core.ensure_open())
            .map_err(python_error)?;
        Ok(slf)
    }

    fn __exit__(
        &self,
        py: Python<'_>,
        _exception_type: &Bound<'_, PyAny>,
        _exception: &Bound<'_, PyAny>,
        _traceback: &Bound<'_, PyAny>,
    ) -> PyResult<bool> {
        self.close(py)?;
        Ok(false)
    }
}

#[pymodule(gil_used = true)]
fn _gz_sim_rs(module: &Bound<'_, PyModule>) -> PyResult<()> {
    runtime::admit(module.py())?;
    module.add_class::<ServerConfig>()?;
    module.add_class::<PythonServer>()?;
    Ok(())
}

#[cfg(test)]
mod tests;
