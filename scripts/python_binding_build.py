# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Admit the closed CPython build inputs; never import the product or build it."""
import hashlib
import io
import json
import os
from pathlib import Path
import re
import stat
import tempfile

import profile_process

PROFILE = "planning/python-bindings-lock.json"
INTERPRETER = "/usr/bin/python3.12"
PACKAGES = frozenset(("libpython3.12-dev", "libpython3.12-minimal",
                      "libpython3.12-stdlib", "libpython3.12t64", "python3.12",
                      "python3.12-dev", "python3.12-minimal"))
VERSION = "3.12.3-1ubuntu0.18"
# Root replaces this only after authenticating the exact curated profile source.
PROFILE_SHA256 = "ee1c2a08ea1533885c8d571b6f29da93d2462901e42e0f84e1d431fee284f400"
PYTHON_PLATFORM = {"os": "ubuntu", "version": "24.04", "architecture": "amd64",
                   "ubuntu_snapshot": "20261201T150000Z"}
NATIVE_PLATFORM = {"os": "ubuntu", "version": "24.04", "architecture": "amd64",
                   "ubuntu_snapshot": "20261203T090000Z"}
PROFILE_CAP = 128 * 1024
APT_RELEASE_CAP = 1024 * 1024
APT_LIST_MEMBERS = 256
INPUTS = (PROFILE, "scripts/python_binding_build.py", "python/gz/sim/__init__.py",
          "crates/gz-sim-python/Cargo.toml", "crates/gz-sim-python/tests/fixtures/server_TEST.py",
          "crates/gz-sim-python/tests/consumer/test_sdf_string.py")
FILE_CAP = 32 * 1024**2
TOTAL_CAP = 96 * 1024**2
FILE_COUNT = 1024
PACKAGE_FILE_ROWS = 32768
# Only interpreter/stdlib metadata, in isolated mode. No extension/product import.
METADATA = """import json,platform,sys,sysconfig
v=sysconfig.get_config_vars()
print(json.dumps(dict(implementation=sys.implementation.name,version=list(sys.version_info[:3]),
 machine=platform.machine(),platform=sys.platform,executable=sys.executable,
 prefix=sys.prefix,base_prefix=sys.base_prefix,
 variables={k:v.get(k) for k in ['Py_GIL_DISABLED','Py_ENABLE_SHARED','LDLIBRARY','LIBDIR','INCLUDEPY','CONFINCLUDEPY','SOABI','EXT_SUFFIX','MULTIARCH']},
 config_h=sysconfig.get_config_h_filename(),makefile=sysconfig.get_makefile_filename(),
 sysconfig_data=sys.modules[sysconfig._get_sysconfigdata_name()].__file__),sort_keys=True))
"""


def require(condition, message):
    if not condition:
        raise ValueError(message)


def ordinary_bytes(path, maximum, *, directory_fd=None):
    """Bounded nofollow read; pin path and descriptor without comparing atime."""
    before = os.stat(path, dir_fd=directory_fd, follow_symlinks=False)
    require(stat.S_ISREG(before.st_mode) and 0 <= before.st_size <= maximum,
            "metadata input is not an ordinary bounded file")
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=directory_fd)
    try:
        opened = os.fstat(fd)
        require(signature(before) == signature(opened), "metadata input changed before open")
        parts = []
        count = 0
        while True:
            part = os.read(fd, min(65536, maximum + 1 - count))
            if not part:
                break
            count += len(part)
            require(count <= maximum, "metadata input grew beyond cap")
            parts.append(part)
        require(count == opened.st_size and signature(opened) == signature(os.fstat(fd))
                and signature(before) == signature(os.stat(path, dir_fd=directory_fd, follow_symlinks=False)),
                "metadata input changed while read")
        return b"".join(parts)
    finally:
        os.close(fd)


def load_profile(root):
    """Exact authenticated Python security source, independent of native snapshot."""
    root = Path(root)
    raw = ordinary_bytes(root / PROFILE, PROFILE_CAP)
    require(hashlib.sha256(raw).hexdigest() == PROFILE_SHA256,
            "exact Python source profile hash differs or is not yet bound")
    profile = json.loads(raw)
    native = json.loads((root / "planning/zenoh-native-lock.json").read_text())
    pins = json.loads((root / "planning/zenoh-native-packages.json").read_text())
    require(type(profile) is dict and set(profile) == {"schema_version", "profile", "platform",
            "interpreter", "pyo3", "abi", "packages", "releases", "records"}, "Python profile fields differ")
    require(type(profile["schema_version"]) is int and profile["schema_version"] == 2
            and profile["profile"] == "ubuntu-cpython312-binding-v2"
            and profile["platform"] == PYTHON_PLATFORM
            and native["platform"] == NATIVE_PLATFORM
            and pins["snapshot"] == NATIVE_PLATFORM["ubuntu_snapshot"]
            and len(native["packages"]) == 27
            and all(profile["platform"][key] == native["platform"][key]
                    for key in ("os", "version", "architecture"))
            and profile["interpreter"] == INTERPRETER
            and profile["pyo3"] == "0.30.1" and profile["abi"] == "abi3-py312",
            "Python binding platform/interpreter/profile differs")
    require(profile["packages"] == {name: VERSION for name in PACKAGES},
            "Python package version set differs")
    releases = profile["releases"]
    require(type(releases) is list and len(releases) == 1 and type(releases[0]) is dict,
            "Python security release set differs")
    release = releases[0]
    require(set(release) == {"suite", "sha256", "size", "index_path", "index_sha256", "index_size"}
            and release["suite"] == "noble-security"
            and release["index_path"] == "main/binary-amd64/Packages.xz"
            and type(release["size"]) is int and 0 < release["size"] <= APT_RELEASE_CAP
            and type(release["index_size"]) is int and 0 < release["index_size"] <= FILE_CAP
            and isinstance(release["sha256"], str) and re.fullmatch(r"[0-9a-f]{64}", release["sha256"])
            and isinstance(release["index_sha256"], str) and re.fullmatch(r"[0-9a-f]{64}", release["index_sha256"]),
            "Python security release/index identity differs")
    require(type(profile["records"]) is list and len(profile["records"]) == 7,
            "Python package records incomplete")
    seen = set()
    for row in profile["records"]:
        require(type(row) is dict and set(row) == {"suite", "fields", "stanza_sha256"}
                and type(row["fields"]) is dict, "Python record fields differ")
        fields = row["fields"]
        require(set(fields) == {"Package", "Version", "Architecture", "Filename", "Size",
                "SHA256", "Depends", "Pre-Depends"}
                and all(isinstance(value, str) for value in fields.values()), "Python package fields differ")
        name = fields["Package"]
        require(name not in seen and name in PACKAGES and row["suite"] == "noble-security"
                and fields["Version"] == VERSION and fields["Architecture"] == "amd64"
                and fields["Filename"] == f"pool/main/p/python3.12/{name}_{VERSION}_amd64.deb"
                and re.fullmatch(r"[0-9a-f]{64}", fields["SHA256"])
                and isinstance(row["stanza_sha256"], str) and re.fullmatch(r"[0-9a-f]{64}", row["stanza_sha256"])
                and fields["Size"].isdigit() and 0 < int(fields["Size"]) <= FILE_CAP
                and bool(fields["Depends"]), "Python package record differs")
        seen.add(name)
    require(seen == PACKAGES, "Python package record selection differs")
    # Full curated hashes, dependency text and original stanza digests are bound
    # by PROFILE_SHA256 above, not admitted merely because their syntax is valid.
    return profile


def verify_apt_release(root, lists_directory):
    """Compare CI's actual InRelease AFTER APT authentication; not a signature verifier."""
    profile = load_profile(root)
    release = profile["releases"][0]
    directory = Path(lists_directory).absolute()
    require(".." not in directory.parts, "APT lists path contains parent traversal")
    before = directory.lstat()
    require(stat.S_ISDIR(before.st_mode), "APT lists must be an ordinary directory")
    fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
        opened = os.fstat(fd)
        require(signature(before) == signature(opened), "APT lists changed before open")
        candidates = []
        count = 0
        suffix = "_dists_noble-security_InRelease"
        with os.scandir(fd) as members:
            for member in members:
                count += 1
                require(count <= APT_LIST_MEMBERS, "APT lists member cap exceeded")
                if member.name.endswith(suffix):
                    candidates.append(member.name)
                    require(len(candidates) <= 1, "duplicate Python security InRelease")
        require(len(candidates) == 1, "missing Python security InRelease")
        raw = ordinary_bytes(candidates[0], APT_RELEASE_CAP, directory_fd=fd)
        digest = hashlib.sha256(raw).hexdigest()
        require(len(raw) == release["size"] and digest == release["sha256"],
                "APT security InRelease differs from authenticated Python source")
        require(signature(opened) == signature(os.fstat(fd))
                and signature(before) == signature(directory.lstat()), "APT lists changed while read")
        return {"file": str(directory / candidates[0]), "bytes": len(raw), "sha256": digest}
    finally:
        os.close(fd)


def package_specs(root):
    return [f"{name}={version}" for name, version in sorted(load_profile(root)["packages"].items())]


def normal_environment(environment):
    """Fail closed on overrides; distribution-only linker mode is never inherited."""
    for name, value in environment.items():
        if name in {"PYTHONUNBUFFERED", "PYTHONDONTWRITEBYTECODE"}:
            continue  # Output/cache behavior only; preserve the caller's flags.
        if name == "PYO3_PYTHON":
            require(value == INTERPRETER, "foreign PYO3_PYTHON")
        elif (name.startswith(("PYO3_", "PYTHON"))
              or name in {"VIRTUAL_ENV", "CONDA_PREFIX", "CONDA_DEFAULT_ENV",
                          "_PYTHON_SYSCONFIGDATA_NAME", "_PYTHON_HOST_PLATFORM",
                          "LD_PRELOAD"}):
            raise ValueError(f"Python build override is not admitted: {name}")
    result = dict(environment)
    result["PYO3_PYTHON"] = INTERPRETER
    result["LC_ALL"] = "C"
    return result


def signature(info):
    return [info.st_dev, info.st_ino, info.st_mode, info.st_size,
            info.st_mtime_ns, info.st_ctime_ns]


def file_card(path, maximum=FILE_CAP):
    """Allow distro symlinks, pin both link and resolved ordinary-file custody."""
    path = Path(path)
    require(path.is_absolute() and ".." not in path.parts, "nonabsolute Python input")
    before = path.lstat()
    target = path.resolve(strict=True)
    require(target.is_relative_to("/usr") or path == Path("/etc/os-release"),
            "Python input resolves outside the closed system prefix")
    fd = os.open(target, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    try:
        opened = os.fstat(fd)
        require(stat.S_ISREG(opened.st_mode) and opened.st_size <= maximum,
                "Python input is nonregular or exceeds file cap")
        digest = hashlib.sha256()
        size = 0
        while True:
            part = os.read(fd, min(65536, maximum + 1 - size))
            if not part:
                break
            size += len(part)
            require(size <= maximum, "Python input grew beyond cap")
            digest.update(part)
        require(size == opened.st_size and signature(opened) == signature(os.fstat(fd))
                and signature(before) == signature(path.lstat())
                and target == path.resolve(strict=True)
                and signature(opened) == signature(target.stat()), "Python input changed while read")
    finally:
        os.close(fd)
    return {"path": str(path), "resolved": str(target), "bytes": size,
            "sha256": digest.hexdigest(), "identity": signature(before),
            "resolved_identity": signature(opened)}


def validate_metadata(data):
    require(data["implementation"] == "cpython" and data["version"][:2] == [3, 12]
            and data["machine"] == "x86_64" and data["platform"] == "linux"
            and data["executable"] == INTERPRETER
            and data["prefix"] == data["base_prefix"] == "/usr",
            "requires system GIL-enabled CPython3.12/Linux x86_64")
    v = data["variables"]
    require(v["Py_GIL_DISABLED"] in (None, 0) and v["Py_ENABLE_SHARED"] == 1
            and v["MULTIARCH"] == "x86_64-linux-gnu"
            and v["LDLIBRARY"] == "libpython3.12.so"
            and v["SOABI"] == "cpython-312-x86_64-linux-gnu"
            and v["EXT_SUFFIX"] == ".cpython-312-x86_64-linux-gnu.so",
            "Python GIL/ABI/shared-link configuration differs")
    for key in ("LIBDIR", "INCLUDEPY", "CONFINCLUDEPY"):
        require(isinstance(v[key], str) and Path(v[key]).is_absolute()
                and Path(v[key]).is_relative_to("/usr") and ".." not in Path(v[key]).parts,
                "Python include/link path is not a system path")


def package_files(output):
    """Bound the complete selected-package inventory before selecting headers."""
    require(len(output.encode()) <= 1024**2, "Python package inventory exceeds output cap")
    files = set()
    for number, line in enumerate(io.StringIO(output), 1):
        require(number <= PACKAGE_FILE_ROWS, "Python package inventory rows exceed cap")
        value = line.removesuffix("\n")
        if value == "":
            continue  # dpkg separates the seven package lists with empty lines.
        # dpkg lists the filesystem root as '/.'. Other names must already be
        # canonical absolute paths, not shell patterns or relative aliases.
        path = Path("/" if value == "/." else value)
        require(value and not any(c in value for c in "\x00\r\t")
                and path.is_absolute() and ".." not in path.parts
                and (value == "/." or str(path) == value),
                "Python package inventory path differs")
        files.add(str(path))
    require(files, "Python package inventory is empty")
    return sorted(files)


def metadata_files(data, inventory):
    validate_metadata(data)
    v = data["variables"]
    files = {Path(INTERPRETER), Path("/etc/os-release"),
             Path(v["LIBDIR"]) / v["LDLIBRARY"],
             *(Path(data[k]) for k in ("config_h", "makefile", "sysconfig_data"))}
    roots = {Path(v["INCLUDEPY"]), Path(v["CONFINCLUDEPY"]),
             Path("/usr/include") / v["MULTIARCH"] / "python3.12"}
    selected = {Path(name) for name in inventory}
    require(files - {Path("/etc/os-release")} <= selected,
            "required Python interpreter/config/library is missing from package inventory")
    headers = {path for path in selected if path.suffix == ".h"
               and any(path.is_relative_to(root) for root in roots)}
    require(len(files | headers) <= FILE_COUNT, "Python header count exceeds cap")
    require(Path(v["INCLUDEPY"]) / "Python.h" in headers,
            "Python.h is missing from package inventory")
    found = set()
    entries = 0
    pending = list(roots)  # At most the three fixed include roots, not filesystem names.
    for root in roots:
        require(root.is_dir() and not root.is_symlink(), "missing or linked Python include directory")
    while pending:
        current = pending.pop()
        # scandir is consumed one entry at a time. Both growth sites are checked
        # before admission; no os.walk/listdir child-name list precedes the cap.
        with os.scandir(current) as children:
            for entry in children:
                entries += 1
                require(entries <= 2048, "Python include directory entries exceed cap")
                if entry.is_dir(follow_symlinks=False):
                    require(len(pending) < 2048, "Python include worklist exceeds cap")
                    pending.append(Path(entry.path))
                elif entry.name.endswith(".h"):
                    path = Path(entry.path)
                    # Pillow/SIP may coexist in the include directory. They are
                    # not CPython inputs; every selected member still must exist
                    # and pass file custody and selected-package ownership below.
                    if path in headers:
                        found.add(path)
    require(found == headers, "selected Python header is missing from include directories")
    files.update(headers)
    return sorted(files)


def package_versions(output, profile):
    rows = [line.split("\t") for line in output.splitlines()]
    expected = {name: [name, VERSION, "amd64", "installed"] for name in PACKAGES}
    require(len(rows) == 7 and {row[0]: row for row in rows} == expected,
            "installed Python package versions/status differ")
    require(profile["packages"] == {name: row[1] for name, row in expected.items()},
            "installed Python profile differs")


def os_release(card):
    fd = os.open(card["resolved"], os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    try:
        require(signature(os.fstat(fd)) == card["resolved_identity"]
                and card["bytes"] <= 65536, "OS release input differs or exceeds cap")
        blob = os.read(fd, 65537)
        require(len(blob) == card["bytes"]
                and hashlib.sha256(blob).hexdigest() == card["sha256"]
                and signature(os.fstat(fd)) == card["resolved_identity"], "OS release input changed")
    finally:
        os.close(fd)
    return dict(line.split("=", 1) for line in blob.decode().splitlines()
                if "=" in line and not line.startswith("#"))


def persist(admission):
    directory = Path(admission["directory"])
    report = directory / "admission.json"
    report.write_text(json.dumps(admission, indent=2) + "\n")
    marker = {"directory": directory.name, "report": {
        "path": str(report), "bytes": report.stat().st_size,
        "sha256": hashlib.sha256(report.read_bytes()).hexdigest()}}
    coverage = directory.parent
    (coverage / "python-binding-index.json").write_text(json.dumps(marker, indent=2) + "\n")


def projection(admission):
    return {"directory": Path(admission["directory"]).name,
            "profile_sha256": admission["inputs"][PROFILE],
            "pre_sha256": hashlib.sha256(json.dumps(admission["pre"], sort_keys=True).encode()).hexdigest()}


def abort(admission, error):
    """Cancellation is partial evidence, never a reason to launch another child."""
    admission["state"] = "PYTHON_BINDING_ADMISSION_FAILED"
    admission["error"] = f"{type(error).__name__}: {error}"
    persist(admission)


def capture(root, directory, environment, prefix, profile):
    records = []
    def child(label, command):
        row = {"command": command, "actual_exit_code": None}
        records.append(row)
        try:
            result = profile_process.run(command, cwd=root, env=environment,
                directory=directory, label=prefix + "-" + label, timeout=30,
                output_limit=1024**2)
            row["actual_exit_code"] = result.returncode
            require(result.returncode == 0 and result.stderr == "",
                    f"Python metadata child failed: {label}")
            return result.stdout
        finally:
            for channel in ("stdout", "stderr"):
                path = directory / (prefix + "-" + label + "." + channel)
                if path.exists():
                    require(not path.is_symlink() and path.is_file()
                            and path.stat().st_size <= 1024**2, "unsafe Python metadata stream")
                    with path.open("rb") as stream:
                        blob = stream.read(1024**2 + 1)
                    require(len(blob) <= 1024**2, "Python metadata stream grew beyond cap")
                    row[channel] = {"file": path.name, "bytes": len(blob),
                                    "sha256": hashlib.sha256(blob).hexdigest()}
            (directory / (prefix + "-commands.json")).write_text(json.dumps(records, indent=2) + "\n")
    metadata = json.loads(child("sysconfig", [INTERPRETER, "-I", "-S", "-B", "-c", METADATA]))
    validate_metadata(metadata)
    package_versions(child("packages", ["/usr/bin/dpkg-query", "-W",
        "-f=${Package}\t${Version}\t${Architecture}\t${db:Status-Status}\n",
        *sorted(profile["packages"])]), profile)
    inventory_output = child("package-files", ["/usr/bin/dpkg-query", "-L",
                                                *sorted(profile["packages"])])
    inventory = package_files(inventory_output)
    files = metadata_files(metadata, inventory)
    cards, total = [], 0
    for path in files:
        card = file_card(path, min(FILE_CAP, TOTAL_CAP - total))
        require(path == Path("/etc/os-release") or card["resolved"] in inventory,
                "resolved Python input is missing from package inventory")
        total += card["bytes"]
        cards.append(card)
    release = os_release(next(card for card in cards if card["path"] == "/etc/os-release"))
    require(release.get("ID", "").strip('"') == "ubuntu"
            and release.get("VERSION_ID", "").strip('"') == "24.04", "Python host is not Ubuntu24.04")
    # Each resolved interpreter/header/config/library is owned by a selected package.
    owned = sorted({value for card in cards if card["path"] != "/etc/os-release"
                    for value in (card["path"], card["resolved"])})
    ownership = child("ownership", ["/usr/bin/dpkg-query", "-S", *owned])
    found = set()
    for line in ownership.splitlines():
        package, separator, path = line.partition(": ")
        require(separator and package.split(":")[0] in PACKAGES and path in owned,
                "Python input ownership differs")
        found.add(path)
    require(found == set(owned), "Python input ownership incomplete")
    return {"metadata": metadata, "files": cards, "commands": records,
            "ownership_sha256": hashlib.sha256(ownership.encode()).hexdigest(),
            "package_files": inventory,
            "package_files_sha256": hashlib.sha256(inventory_output.encode()).hexdigest(),
            "header_membership": [str(path) for path in files if path.suffix == ".h"]}


def admit(root, environment):
    root = Path(root)
    profile = load_profile(root)
    environment = normal_environment(environment)
    coverage = root / "artifacts/coverage"
    coverage.mkdir(parents=True, exist_ok=True)
    directory = Path(tempfile.mkdtemp(prefix="python-binding-", dir=coverage))
    admission = {"schema_version": 1, "state": "PYTHON_BINDING_ADMISSION_PENDING",
                 "directory": str(directory), "inputs": {
                     name: hashlib.sha256((root / name).read_bytes()).hexdigest() for name in INPUTS},
                 "pre": None, "post": None, "error": None}
    persist(admission)
    try:
        admission["pre"] = capture(root, directory, environment, "pre", profile)
        admission["state"] = "PYTHON_BINDING_ADMITTED_BUILD_INPUTS"
    except BaseException as error:
        admission["error"] = f"{type(error).__name__}: {error}"
        admission["state"] = "PYTHON_BINDING_ADMISSION_FAILED"
        raise
    finally:
        persist(admission)
    return admission


def recheck(root, admission, environment):
    normal_environment(environment)
    load_profile(root)
    require(admission["state"] == "PYTHON_BINDING_ADMITTED_BUILD_INPUTS", "Python admission is not live")
    require(admission["inputs"] == {name: hashlib.sha256((Path(root) / name).read_bytes()).hexdigest()
                                   for name in INPUTS}, "Python verification input changed")
    paths = metadata_files(admission["pre"]["metadata"], admission["pre"]["package_files"])
    expected = admission["pre"]["files"]
    require([str(path) for path in paths] == [row["path"] for row in expected],
            "Python header/path membership changed")
    for path, row in zip(paths, expected):
        require(file_card(path, row["bytes"]) == row,
                "Python interpreter/headers/link custody changed")


def finish(root, admission, environment):
    try:
        recheck(root, admission, environment)
        admission["post"] = capture(Path(root), Path(admission["directory"]),
                                     normal_environment(environment), "post", load_profile(root))
        # Transcript filenames differ by phase. Compare their actual semantic
        # metadata, package-ownership digest and full file custody instead.
        require(all(admission["pre"][key] == admission["post"][key]
                    for key in ("metadata", "files", "ownership_sha256", "package_files",
                                "package_files_sha256", "header_membership")),
                "Python installed metadata changed during checks")
        admission["state"] = "PYTHON_BINDING_BUILD_INPUT_CUSTODY_CLEAR"
    except BaseException as error:
        admission["state"] = "PYTHON_BINDING_ADMISSION_FAILED"
        admission["error"] = f"{type(error).__name__}: {error}"
        raise
    finally:
        persist(admission)
