#!/usr/bin/env python3
# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Prepare the one pinned Python wire example in a fresh standard venv."""
import argparse
from email.parser import BytesParser
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import stat
import sys
import time
import urllib.parse
import urllib.request
import zipfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
import profile_process

ROOT = Path(__file__).resolve().parents[1]
EXAMPLE = Path("examples/python-wire-client")
SCHEMAS = Path("crates/gz-sim-proto/schemas")
NAMES = ("boolean", "clock", "header", "pose", "pose_v", "quaternion", "time",
         "twist", "vector3d", "world_control", "world_reset")
ROOTS = {f"gz/msgs/{n}.proto" for n in ("boolean", "clock", "pose_v", "twist", "world_control")}
PINS = {
    "zenoh": ("eclipse_zenoh-1.10.2-cp39-abi3-manylinux_2_17_x86_64.manylinux2014_x86_64.whl",
              "cd3c922c9f018568f9c7c8747f1aad81b646f5d8e98cc24bfa4aa160f35cdb96", 10324413, 16777216),
    "protobuf": ("protobuf-6.33.5-cp39-abi3-manylinux2014_x86_64.whl",
                 "cbf16ba3350fb7b889fca858fb215967792dc125b35c7976ca4818bee3521cf0", 323465, 1048576),
    "protoc": ("protoc-33.5-linux-x86_64.zip",
               "24e58fb231d50306ee28491f33a170301e99540f7e29ca461e0e80fd1239f8d1", None, 16777216),
}
MANIFEST_SHA = "4762e2101674aa2cdd3a6518f8a71a50acde2ce417452e46b44f42e9d02c1d39"


def read_file(path, limit, deadline=None):
    """Bound actual reads, reject links and close the descriptor/path identity."""
    before = path.lstat()
    if not stat.S_ISREG(before.st_mode) or before.st_size > limit:
        raise ValueError(f"bounded regular file required: {path}")
    data = bytearray()
    with path.open("rb") as stream:
        opened = os.fstat(stream.fileno())
        while True:
            if deadline is not None and time.monotonic() >= deadline:
                raise TimeoutError("preparation deadline exceeded")
            chunk = stream.read(min(65536, limit + 1 - len(data)))
            if not chunk:
                break
            data.extend(chunk)
            if len(data) > limit:
                raise ValueError(f"input exceeded byte bound: {path}")
        after = os.fstat(stream.fileno())
    identity = lambda s: (s.st_dev, s.st_ino, s.st_mode, s.st_size, s.st_mtime_ns, s.st_ctime_ns)
    if not (identity(before) == identity(opened) == identity(after) == identity(path.lstat())):
        raise ValueError(f"input changed while reading: {path}")
    return bytes(data)


def card(path, limit=1048576, deadline=None):
    data = read_file(path, limit, deadline)
    return {"path": str(path), "bytes": len(data), "mode": stat.S_IMODE(path.lstat().st_mode),
            "sha256": hashlib.sha256(data).hexdigest()}


def checked_inputs(root):
    data = json.loads(read_file(root / EXAMPLE / "inputs.json", 65536))
    if set(data["schemas"]) != {f"gz/msgs/{n}.proto" for n in NAMES}:
        raise ValueError("exact eleven-schema input set required")
    if data["schema_manifest_sha256"] != MANIFEST_SHA:
        raise ValueError("canonical manifest pin changed")
    if (data["schema_only_revision"] != "d030d06e7d2b83bdd251a24a6e851605ee35a633"
            or data["upstream_schema_revision"] != "89c0c3d1474f545cb889335daf930bfdab6ab852"):
        raise ValueError("schema revision pin changed")
    if len(data["artifacts"]) != 3 or {a["role"] for a in data["artifacts"]} != set(PINS):
        raise ValueError("exact two wheels and build-only compiler required")
    for item in data["artifacts"]:
        if (item["filename"], item["sha256"], item["bytes"], item["max_bytes"]) != PINS[item["role"]]:
            raise ValueError("artifact pin changed")
        host = "github.com/protocolbuffers/protobuf/releases/download/v33.5" if item["role"] == "protoc" else "files.pythonhosted.org/packages"
        if not item["url"].startswith(f"https://{host}/") or not item["url"].endswith("/" + item["filename"]):
            raise ValueError("artifact URL is outside its pinned upstream location")
    requirements = ("# Copyright (C) 2026 Open Source Robotics Foundation\n"
                    "# SPDX-License-Identifier: Apache-2.0\n"
                    f"eclipse-zenoh==1.10.2 --hash=sha256:{PINS['zenoh'][1]}\n"
                    f"protobuf==6.33.5 --hash=sha256:{PINS['protobuf'][1]}\n")
    if read_file(root / EXAMPLE / "requirements.txt", 4096).decode() != requirements:
        raise ValueError("requirements differ from the two pinned wheels")
    return data


def schema_inputs(root, data):
    manifest_path = root / SCHEMAS / "manifest.json"
    raw = read_file(manifest_path, 65536)
    if hashlib.sha256(raw).hexdigest() != MANIFEST_SHA:
        raise ValueError("canonical manifest hash mismatch")
    rows = json.loads(raw)["schemas"]
    entries = {row["path"]: row["sha256"] for row in rows}
    if len(rows) != 216 or len(entries) != 216:
        raise ValueError("canonical manifest must have 216 distinct entries")
    source = json.loads(read_file(root / "crates/gz-sim-proto/schema-source.json", 65536))
    if (source["schema_count"] != 216 or source["manifest_sha256"] != MANIFEST_SHA
            or source["schema_only_candidate"] != data["schema_only_revision"]
            or source["upstream_commit"] != data["upstream_schema_revision"]):
        raise ValueError("schema provenance does not match the selected manifest")
    imports = {}
    paths = [manifest_path, root / "crates/gz-sim-proto/schema-source.json"]
    for name, expected in data["schemas"].items():
        path = root / SCHEMAS / name
        body = read_file(path, 1048576)
        if entries.get("schemas/" + name) != expected or hashlib.sha256(body).hexdigest() != expected:
            raise ValueError(f"canonical schema changed: {name}")
        imports[name] = set(re.findall(r'^\s*import\s+"([^"]+)"\s*;', body.decode(), re.M))
        paths.append(path)
    found, pending = set(), list(ROOTS)
    while pending:
        name = pending.pop()
        if name not in imports:
            raise ValueError(f"schema import escapes selected closure: {name}")
        if name not in found:
            found.add(name)
            pending.extend(imports[name] - found)
    if found != set(data["schemas"]):
        raise ValueError("schema input is not the exact reachable import closure")
    return paths


def fresh_paths(prefix, work):
    if prefix == work or prefix in work.parents or work in prefix.parents:
        raise ValueError("compiler/work must stay outside the runtime prefix")
    for path in (prefix, work):
        if not path.is_absolute() or path != path.resolve() or os.path.lexists(path):
            raise ValueError("prefix and work must be new absolute canonical paths")
        parent = path.parent.stat()
        if not stat.S_ISDIR(parent.st_mode) or parent.st_uid != os.getuid():
            raise ValueError("output parents must be existing owned directories")


def check_artifact(path, item, deadline):
    result = card(path, item["max_bytes"], deadline)
    if result["sha256"] != item["sha256"] or (item["bytes"] is not None and result["bytes"] != item["bytes"]):
        raise ValueError(f"artifact hash/size mismatch: {path}")
    return result


def fetch_artifact(item, destination):
    """One bounded HTTPS body; the parent authenticates its hash before use."""
    class HttpsRedirect(urllib.request.HTTPRedirectHandler):
        def redirect_request(self, request, fp, code, message, headers, url):
            if urllib.parse.urlsplit(url).scheme != "https":
                raise ValueError("artifact redirect must stay on HTTPS")
            return super().redirect_request(request, fp, code, message, headers, url)

    if urllib.parse.urlsplit(item["url"]).scheme != "https":
        raise ValueError("artifact acquisition requires HTTPS")
    if not destination.is_absolute() or destination != destination.resolve() or os.path.lexists(destination):
        raise ValueError("artifact destination must be a new absolute canonical file")
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}), HttpsRedirect())
    deadline = time.monotonic() + 120
    total = 0
    with destination.open("xb") as output, opener.open(item["url"], timeout=30) as response:
        if response.status != 200:
            raise ValueError("artifact request did not return HTTP200")
        while True:
            if time.monotonic() >= deadline:
                raise TimeoutError("artifact acquisition deadline exceeded")
            chunk = response.read(min(65536, item["max_bytes"] - total + 1))
            if not chunk:
                break
            available = item["max_bytes"] - total
            output.write(chunk[:available])
            total += min(len(chunk), available)
            if len(chunk) > available:
                raise ValueError("artifact body exceeded its byte bound")
    print(json.dumps({"role": item["role"], "bytes": total}))


def wheel_metadata(path, role):
    name, version = ("eclipse-zenoh", "1.10.2") if role == "zenoh" else ("protobuf", "6.33.5")
    member = f"{name.replace('-', '_')}-{version}.dist-info/METADATA"
    with zipfile.ZipFile(path) as archive:
        matches = [i for i in archive.infolist() if i.orig_filename == i.filename == member]
        if len(matches) != 1 or matches[0].file_size > 1048576:
            raise ValueError("missing/ambiguous bounded wheel metadata")
        with archive.open(matches[0]) as stream:
            raw = stream.read(1048577)
    if len(raw) > 1048576:
        raise ValueError("wheel metadata exceeded bound")
    fields = BytesParser().parsebytes(raw)
    if fields["Name"] != name or fields["Version"] != version or fields.get_all("Requires-Dist"):
        raise ValueError("wheel version or dependency closure changed")


def compiler_binary(archive_path, destination, deadline=None):
    # Only one fixed member is copied. No archive path becomes an output path.
    with zipfile.ZipFile(archive_path) as archive:
        matches = [i for i in archive.infolist() if i.orig_filename == i.filename == "bin/protoc"]
        if len(matches) != 1 or not 0 < matches[0].file_size <= 33554432:
            raise ValueError("exactly one bounded protoc executable required")
        entry = matches[0]
        kind = stat.S_IFMT(entry.external_attr >> 16)
        if entry.flag_bits & 1 or kind not in (0, stat.S_IFREG):
            raise ValueError("compiler member must be an unencrypted regular file")
        with archive.open(entry) as source, destination.open("xb") as output:
            total = 0
            while chunk := source.read(65536):
                if deadline is not None and time.monotonic() >= deadline:
                    raise TimeoutError("compiler extraction deadline exceeded")
                total += len(chunk)
                if total > 33554432:
                    raise ValueError("compiler member exceeded its bound")
                output.write(chunk)
    destination.chmod(0o700)


def prepare(prefix, work, offline=None):
    if sys.version_info[:2] != (3, 12) or platform.python_implementation() != "CPython" or sys.platform != "linux" or platform.machine() != "x86_64":
        raise ValueError("CPython3.12 on Linux x86_64 is required")
    data = checked_inputs(ROOT)
    sources = schema_inputs(ROOT, data) + [ROOT / EXAMPLE / n for n in ("client.py", "requirements.txt", "inputs.json")]
    sources += [Path(__file__).resolve(), ROOT / "scripts/profile_process.py", ROOT / "LICENSE", ROOT / "NOTICE"]
    before = {str(p): card(p) for p in sources}
    fresh_paths(prefix, work)
    work.mkdir(mode=0o700)
    prefix_created = False
    env = {"PATH": "/usr/bin:/bin", "TMPDIR": str(work / "tmp"),
           "XDG_CACHE_HOME": str(work / "cache"), "PIP_CONFIG_FILE": "/dev/null",
           "PYTHONNOUSERSITE": "1", "PYTHONDONTWRITEBYTECODE": "1", "LC_ALL": "C.UTF-8"}
    deadline = time.monotonic() + 900
    result = {"state": "FAILED", "qualified": False, "prefix": str(prefix), "work": str(work),
              "python": sys.version, "input_sources": before, "artifacts": {}, "commands": [], "error": None}

    def run(label, argv, timeout):
        row = {"label": label, "argv": [str(a) for a in argv], "actual_exit_code": "UNKNOWN",
               "invocation_returned": False}
        result["commands"].append(row)
        try:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("preparation deadline exceeded")
            done = profile_process.run(row["argv"], cwd=work, env=env, directory=work / "channels",
                                       label=label, timeout=min(timeout, remaining), output_limit=1048576)
            row.update(actual_exit_code=done.returncode, invocation_returned=True)
            if done.returncode != 0:
                raise RuntimeError(f"{label} failed with exit {done.returncode}")
        except BaseException as error:
            row["controller_error"] = repr(error)
            raise
        finally:
            # A timeout must not hide its original failure behind a deadline check
            # while capturing already-bounded partial channels.
            row["channels"] = {}
            for channel in ("stdout", "stderr"):
                path = work / "channels" / f"{label}.{channel}"
                try:
                    row["channels"][channel] = card(path)
                except Exception as error:
                    row["channels"][channel] = {"path": str(path), "read_error": repr(error)}
        if any("read_error" in c for c in row["channels"].values()):
            raise RuntimeError(f"{label} channel capture failed")
        return done

    try:
        prefix.mkdir(mode=0o700)
        prefix_created = True
        for name in ("originals", "channels", "tmp", "cache"):
            (work / name).mkdir(mode=0o700)
        for item in data["artifacts"]:
            destination = work / "originals" / item["filename"]
            partial = destination.with_name(destination.name + ".part")
            result["artifacts"][item["role"]] = dict(item, partial_path=str(partial))
            if offline is not None:
                result["artifacts"][item["role"]]["offline_source"] = str(offline / item["filename"])
                raw = read_file(offline / item["filename"], item["max_bytes"], deadline)
                with partial.open("xb") as output:
                    output.write(raw)
            else:
                run("fetch-" + item["role"], [sys.executable, "-I", "-B", Path(__file__).resolve(),
                    "--fetch-artifact", item["role"], "--destination", partial], 120)
            check_artifact(partial, item, deadline)
            partial.rename(destination)
            result["artifacts"][item["role"]]["original"] = check_artifact(destination, item, deadline)
            if item["role"] != "protoc":
                wheel_metadata(destination, item["role"])
        compiler = work / "protoc"
        compiler_binary(work / "originals" / PINS["protoc"][0], compiler, deadline)
        if run("protoc-version", [compiler, "--version"], 10).stdout != "libprotoc 33.5\n":
            raise ValueError("compiler version mismatch")
        result["compiler"] = card(compiler, 33554432, deadline)
        run("venv", [sys.executable, "-I", "-m", "venv", "--copies", prefix / "venv"], 120)
        result["venv_python"] = card(prefix / "venv/bin/python", 33554432, deadline)
        requirements = work / "requirements.txt"
        requirements.write_bytes(read_file(ROOT / EXAMPLE / "requirements.txt", 4096, deadline))
        run("pip", [prefix / "venv/bin/python", "-I", "-m", "pip", "--isolated", "install",
                    "--no-index", "--no-cache-dir", "--disable-pip-version-check", "--no-deps",
                    "--no-compile", "--require-hashes", "--only-binary=:all:", "--find-links",
                    work / "originals", "--prefix", prefix / "venv", "--no-user", "-r", requirements], 180)
        generated = prefix / "generated"
        generated.mkdir()
        run("generate", [compiler, f"--proto_path={ROOT / SCHEMAS}", f"--python_out={generated}"]
            + [ROOT / SCHEMAS / name for name in sorted(data["schemas"])], 60)
        expected = {f"gz/msgs/{n}_pb2.py" for n in NAMES}
        if {p.relative_to(generated).as_posix() for p in generated.rglob("*") if p.is_file()} != expected:
            raise ValueError("generated output is not the exact eleven-module set")
        result["generated"] = {name: card(generated / name, 1048576, deadline) for name in sorted(expected)}
        for name in ("client.py", "inputs.json", "requirements.txt"):
            (prefix / name).write_bytes(read_file(ROOT / EXAMPLE / name, 1048576, deadline))
        for name in ("LICENSE", "NOTICE"):
            (prefix / name).write_bytes(read_file(ROOT / name, 1048576, deadline))
        for name in data["schemas"]:
            path = prefix / "schemas" / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(read_file(ROOT / SCHEMAS / name, 1048576, deadline))
        copied = [prefix / n for n in ("client.py", "inputs.json", "requirements.txt", "LICENSE", "NOTICE")]
        copied += [prefix / "schemas" / n for n in data["schemas"]]
        result["copied_runtime_inputs"] = {str(p.relative_to(prefix)): card(p, deadline=deadline) for p in copied}
        if {str(p): card(p, deadline=deadline) for p in sources} != before:
            raise ValueError("preparation Source inputs changed")
        for item in data["artifacts"]:
            check_artifact(work / "originals" / item["filename"], item, deadline)
        if time.monotonic() >= deadline:
            raise TimeoutError("preparation deadline exceeded before completion")
        result["state"] = "PREPARED_NOT_QUALIFIED"
    except BaseException as error:
        result["error"] = repr(error)
        result["interruption_signal"] = getattr(error, "signal", None)
    finally:
        paths = [work / "provenance.json"]
        if prefix_created:
            paths.append(prefix / "provenance.json")
        for path in paths:
            with path.open("x") as output:
                json.dump(result, output, indent=2)
                output.write("\n")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prefix", type=Path)
    parser.add_argument("--work", type=Path)
    parser.add_argument("--offline-inputs", type=Path)
    parser.add_argument("--fetch-artifact", choices=tuple(PINS), help=argparse.SUPPRESS)
    parser.add_argument("--destination", type=Path, help=argparse.SUPPRESS)
    args = parser.parse_args()
    try:
        if args.fetch_artifact is not None:
            if args.destination is None or any(x is not None for x in (args.prefix, args.work, args.offline_inputs)):
                raise ValueError("internal acquisition requires only its role and destination")
            item = next(a for a in checked_inputs(ROOT)["artifacts"] if a["role"] == args.fetch_artifact)
            fetch_artifact(item, args.destination)
            return 0
        if args.prefix is None or args.work is None or args.destination is not None:
            raise ValueError("--prefix and --work are required")
        result = prepare(args.prefix, args.work, args.offline_inputs)
        print(json.dumps({"state": result["state"], "work": str(args.work), "error": result["error"]}))
        return 0 if result["state"] == "PREPARED_NOT_QUALIFIED" else 1
    except Exception as error:
        print(str(error), file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
