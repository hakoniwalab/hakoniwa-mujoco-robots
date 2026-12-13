#!/usr/bin/env python3
from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path
from tempfile import NamedTemporaryFile
from typing import Any, Dict, Mapping


DEFAULT_MANIFEST = "hakoniwa-build.yaml"
RECIPE_SHARE = Path("share/hakoniwa-mujoco-robots")
RECIPE_INPUTS = {
    "thirdparty/hakoniwa-pdu-endpoint": "CMakeLists.txt",
    "thirdparty/nolman": "single_include/nlohmann/json.hpp",
}


class HakoError(RuntimeError):
    pass


class ConfigError(HakoError):
    pass


def _repo_root() -> Path:
    return Path(__file__).resolve().parents[1]


def _powershell() -> str:
    for name in ("powershell.exe", "pwsh", "powershell"):
        found = shutil.which(name)
        if found:
            return found
    raise HakoError("PowerShell was not found on PATH")


def _parse_scalar(text: str) -> Any:
    value = text.strip()
    if value == "":
        return {}
    if value.startswith(('"', "'")):
        if len(value) < 2 or value[-1] != value[0]:
            raise ConfigError(f"unterminated quoted scalar: {value}")
        if value[0] == '"':
            try:
                return json.loads(value)
            except json.JSONDecodeError as exc:
                raise ConfigError(f"invalid quoted scalar: {value}") from exc
        return value[1:-1].replace("''", "'")
    try:
        return int(value)
    except ValueError:
        return value


def load_simple_yaml(path: Path) -> Dict[str, Any]:
    """Load the tiny mapping/scalar subset used by build manifest v1."""
    root: Dict[str, Any] = {}
    stack: list[tuple[int, Dict[str, Any]]] = [(-1, root)]
    for lineno, raw in enumerate(path.read_text(encoding="utf-8").splitlines(), start=1):
        if "\t" in raw:
            raise ConfigError(f"{path}:{lineno}: tabs are not allowed")
        line = raw.split("#", 1)[0].rstrip()
        if not line.strip():
            continue
        stripped = line.lstrip(" ")
        indent = len(line) - len(stripped)
        if ":" not in stripped:
            raise ConfigError(f"{path}:{lineno}: expected 'key: value'")
        key, raw_value = stripped.split(":", 1)
        key = key.strip()
        if not key:
            raise ConfigError(f"{path}:{lineno}: empty key")
        while stack and indent <= stack[-1][0]:
            stack.pop()
        if not stack:
            raise ConfigError(f"{path}:{lineno}: invalid indentation")
        parent = stack[-1][1]
        if key in parent:
            raise ConfigError(f"{path}:{lineno}: duplicate key: {key}")
        parsed = _parse_scalar(raw_value)
        parent[key] = parsed
        if isinstance(parsed, dict):
            stack.append((indent, parsed))
    return root


def resolve_config(raw: Mapping[str, Any]) -> Dict[str, Any]:
    expected_root = {"version", "build"}
    unknown = sorted(set(raw) - expected_root)
    missing = sorted(expected_root - set(raw))
    if unknown:
        raise ConfigError(f"unknown key(s) under root: {', '.join(unknown)}")
    if missing:
        raise ConfigError(f"missing required key(s) under root: {', '.join(missing)}")
    if raw["version"] != 1:
        raise ConfigError("version must be 1")

    build = raw["build"]
    if not isinstance(build, Mapping):
        raise ConfigError("build must be a mapping")
    expected_build = {"dir"}
    unknown = sorted(set(build) - expected_build)
    missing = sorted(expected_build - set(build))
    if unknown:
        raise ConfigError(f"unknown key(s) under build: {', '.join(unknown)}")
    if missing:
        raise ConfigError(f"missing required key(s) under build: {', '.join(missing)}")
    build_dir = build["dir"]
    if not isinstance(build_dir, str) or not build_dir.strip():
        raise ConfigError("build.dir must be a non-empty string")
    if build_dir != "auto" and Path(build_dir).expanduser().is_absolute():
        raise ConfigError("build.dir must be 'auto' or a repository-relative path")
    return {"version": 1, "build": {"dir": build_dir}}


def resolve_manifest_path(value: str | None, root: Path) -> Path:
    if value is None:
        path = root / DEFAULT_MANIFEST
    else:
        path = Path(value)
        if not path.is_absolute():
            path = (Path.cwd() / path).resolve()
    if not path.is_file():
        raise ConfigError(f"build manifest not found: {path}")
    return path


def _resolved_build_dir(build_dir: str, root: Path) -> Path | None:
    if build_dir == "auto":
        return None
    return (root / build_dir).resolve()


def resolve_command(
    command: str,
    native_args: list[str],
    *,
    build_dir: str = "auto",
    explicit_build_dir: str | None = None,
) -> tuple[list[str], dict[str, str]]:
    root = _repo_root()
    env = dict(os.environ)
    resolved_build_dir = _resolved_build_dir(build_dir, root)
    if explicit_build_dir is not None:
        resolved_build_dir = Path(explicit_build_dir).expanduser().resolve()

    if sys.platform == "win32":
        script = root / "build-win.ps1"
        cmd = [
            _powershell(),
            "-NoProfile",
            "-ExecutionPolicy",
            "Bypass",
            "-File",
            str(script),
        ]
        if command == "doctor":
            cmd.append("-DoctorOnly")
        if resolved_build_dir is not None:
            native_build_dir = str(resolved_build_dir) if explicit_build_dir is not None else build_dir
            cmd.extend(["-BuildDirName", native_build_dir])
        cmd.extend(native_args)
        return cmd, env

    if command == "doctor":
        script = root / "doctor.bash"
    elif command == "build":
        script = root / "build.bash"
    else:
        raise HakoError(f"unsupported command: {command}")
    if resolved_build_dir is not None:
        env["HAKO_BUILD_DIR"] = str(resolved_build_dir)
    return ["bash", str(script), *native_args], env


def create_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="OS-independent entry point for Hakoniwa MuJoCo Robots"
    )
    parser.add_argument("--dry-run", action="store_true", help="print the delegated command only")
    parser.add_argument("command", choices=["doctor", "configure", "build", "install"])
    parser.add_argument("--build-dir", default=None, help="explicit build directory, relative to cwd; overrides manifest build.dir")
    parser.add_argument("--install-dir", help="Recipe install prefix (selects the v2 build)")
    parser.add_argument(
        "--config",
        default=None,
        help=f"build manifest (default: repository root/{DEFAULT_MANIFEST})",
    )
    return parser


def parse_cli(argv: list[str] | None = None) -> tuple[argparse.Namespace, list[str]]:
    values = list(sys.argv[1:] if argv is None else argv)
    if "--" in values:
        separator = values.index("--")
        own_args = values[:separator]
        native_args = values[separator + 1 :]
    else:
        own_args = values
        native_args = []
    return create_parser().parse_args(own_args), native_args


def git_read(root: Path, *args: str) -> str:
    result = subprocess.run(
        ["git", "--no-optional-locks", "-C", str(root), *args],
        capture_output=True, text=True, check=False,
    )
    if result.returncode:
        raise HakoError(result.stderr.strip() or f"git {' '.join(args)} failed in {root}")
    return result.stdout.strip()


def recipe_sources(root: Path) -> dict[str, str]:
    revisions = {"revision": git_read(root, "rev-parse", "HEAD")}
    for relative, required_file in RECIPE_INPUTS.items():
        source = root / relative
        if not (source / required_file).is_file() or not (source / ".git").exists():
            raise HakoError(f"materialize the pinned submodule at {source} before configuring")
        entry = git_read(root, "ls-tree", "HEAD", "--", relative).split()
        revision = git_read(source, "rev-parse", "HEAD")
        if entry[:3] != ["160000", "commit", revision]:
            raise HakoError(f"{source} is not at the submodule revision recorded by this repository")
        if git_read(source, "status", "--porcelain", "--untracked-files=normal"):
            raise HakoError(f"{source} has local changes; supply the clean pinned submodule")
        revisions[relative] = revision
    return revisions


def check_recipe_inputs(root: Path, prefix: Path, sdk: Path | None) -> str:
    for tool in ("cmake", "git"):
        if not shutil.which(tool):
            raise HakoError(f"{tool} was not found on PATH")
    core_config = prefix / "lib/cmake/hakoniwa-core/hakoniwa-coreConfig.cmake"
    if not core_config.is_file():
        raise HakoError(f"install Hakoniwa Core into the Recipe prefix first: {core_config}")
    version = (root / "MUJOCO_VERSION.txt").read_text(encoding="utf-8").strip()
    if not version:
        raise HakoError("MUJOCO_VERSION.txt is empty")
    if sdk is None:
        return version
    header = sdk / "include/mujoco/mujoco.h"
    if sys.platform == "darwin":
        library = sdk / "lib/mujoco.framework/Versions/A" / f"libmujoco.{version}.dylib"
    else:
        library = sdk / "lib" / f"libmujoco.so.{version}"
    if not header.is_file() or not library.is_file():
        raise HakoError(f"MuJoCo {version} SDK not found at {sdk}; expected {header} and {library}. Set MUJOCO_ROOT to the extracted SDK")
    major, minor, patch = map(int, version.split("."))
    found = re.search(r"^#\s*define\s+mjVERSION_HEADER\s+(\d+)", header.read_text(encoding="utf-8"), re.M)
    if not found or int(found[1]) != major * 1000000 + minor * 1000 + patch:
        raise HakoError(f"MuJoCo headers at {header} do not match {version} in MUJOCO_VERSION.txt")
    return version


def write_recipe_record(path: Path, data: Mapping[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False) as out:
        temp = Path(out.name)
        try:
            json.dump(data, out, indent=2)
            out.write("\n")
            out.close()
            temp.replace(path)
        finally:
            temp.unlink(missing_ok=True)


def recipe_main(args: argparse.Namespace, native: list[str], root: Path, manifest: Path) -> int:
    if sys.platform not in ("darwin", "linux"):
        raise HakoError("Recipe dependency builds are supported on macOS and Linux only")
    if not args.build_dir or not args.install_dir:
        raise HakoError("Recipe dependency operations require --build-dir and --install-dir")
    build = Path(args.build_dir).expanduser().resolve()
    prefix = Path(args.install_dir).expanduser().resolve()
    if build == prefix or root.is_relative_to(build) or root.is_relative_to(prefix):
        raise HakoError("choose distinct build and install directories outside the source root itself")
    recipe_prefix = os.environ.get("HAKONIWA_RECIPE_INSTALL")
    if recipe_prefix and Path(recipe_prefix).expanduser().resolve() != prefix:
        raise HakoError("--install-dir must match HAKONIWA_RECIPE_INSTALL")

    print(f"Build manifest: {manifest}")
    print(f"Build directory: {build}")
    print(f"Install directory: {prefix}")
    settings = {
        "source_dir": str(root),
        "build_dir": str(build),
        "install_dir": str(prefix),
        "core_prefix": str(prefix),
        "manifest": str(manifest.resolve()),
    }
    configured = build / "hako-configure.json"
    built = build / "hako-build.json"

    if args.command in ("doctor", "configure"):
        if args.command == "doctor" and native:
            raise HakoError("Recipe doctor does not take native arguments")
        sdk_env = os.environ.get("MUJOCO_ROOT")
        sdk = Path(sdk_env).expanduser().resolve() if sdk_env else None
        if not args.dry_run:
            version = check_recipe_inputs(root, prefix, sdk)
            sources = recipe_sources(root)
            record = settings | {
                "sources": sources,
                "mujoco_root": str(sdk) if sdk is not None else None,
                "mujoco_version": version,
            }
        if args.command == "doctor":
            label = "Recipe prerequisites" if args.dry_run else "Checked Recipe prerequisites"
            mujoco = f"MuJoCo SDK at {sdk}" if sdk is not None else "MuJoCo SDK managed by CMake"
            print(f"{label}: CMake, Git, Core at {prefix}, {mujoco}, and pinned Endpoint and nolman")
            return 0
        if sdk is None:
            print("Configure may download the pinned MuJoCo SDK into the build directory (version in MUJOCO_VERSION.txt).")
        command = [
            "cmake", *native, "-S", str(root / "src"), "-B", str(build),
            "-DHAKO_RECIPE_TB3=ON", f"-DCMAKE_INSTALL_PREFIX={prefix}",
            f"-DHAKONIWA_INSTALL_PREFIX={prefix}", f"-DHAKO_RECIPE_MUJOCO_ROOT={sdk or ''}",
            "-DCMAKE_BUILD_TYPE=Release",
            f"-DHAKONIWA_EXTRA_PREFIX_PATH={os.environ.get('HAKONIWA_FOUNDATION_INSTALL', '')}",
        ]
        if not args.dry_run:
            configured.unlink(missing_ok=True)
            built.unlink(missing_ok=True)
    else:
        if not args.dry_run:
            if not configured.is_file():
                raise HakoError(f"configuration record missing in {build}; run configure first")
            record = json.loads(configured.read_text(encoding="utf-8"))
            for key, value in settings.items():
                if record.get(key) != value:
                    raise HakoError(f"{key} differs from configure; run configure again")
        if args.command == "build":
            command = ["cmake", "--build", str(build), "--config", "Release", "--parallel", *native]
            if not args.dry_run:
                built.unlink(missing_ok=True)
        else:
            if any(arg.startswith(("--prefix", "--component", "--config")) for arg in native):
                raise HakoError("Recipe install uses the configured prefix and installs all Release artifacts")
            command = ["cmake", "--install", str(build), "--config", "Release", "--prefix", str(prefix), *native]
            marker = prefix / RECIPE_SHARE / "installed.json"
            if not args.dry_run:
                if not built.is_file() or json.loads(built.read_text(encoding="utf-8")) != record:
                    raise HakoError(f"successful build record missing in {build}; run build first")
                marker.unlink(missing_ok=True)

    print(">", subprocess.list2cmdline(command), flush=True)
    if args.dry_run:
        return 0
    env = dict(os.environ)
    for key in ("DESTDIR", "CMAKE_INSTALL_MODE"):
        env.pop(key, None)
    completed = subprocess.run(command, cwd=root, env=env, check=False)
    if completed.returncode:
        return completed.returncode
    if args.command == "configure":
        write_recipe_record(configured, record)
    elif args.command == "build":
        write_recipe_record(built, record)
    else:
        write_recipe_record(marker, {
            "revision": record["sources"]["revision"], "core_prefix": record["core_prefix"],
            "endpoint_revision": record["sources"]["thirdparty/hakoniwa-pdu-endpoint"],
            "mujoco_version": record["mujoco_version"],
        })
    return 0


def main(argv: list[str] | None = None) -> int:
    args, native_args = parse_cli(argv)
    root = _repo_root()
    manifest = resolve_manifest_path(args.config, root)
    cfg = resolve_config(load_simple_yaml(manifest))
    if args.install_dir is not None or args.command in ("configure", "install"):
        try:
            return recipe_main(args, native_args, root, manifest)
        except (OSError, ValueError) as exc:
            raise HakoError(str(exc)) from exc
    build_dir = cfg["build"]["dir"]

    command, env = resolve_command(
        args.command, native_args, build_dir=build_dir, explicit_build_dir=args.build_dir
    )
    print(f"Build manifest: {manifest}")
    print(f"Build directory: {Path(args.build_dir).expanduser().resolve() if args.build_dir is not None else build_dir}")
    print(">", subprocess.list2cmdline(command))
    if args.dry_run:
        return 0

    completed = subprocess.run(command, cwd=root, env=env, check=False)
    return completed.returncode


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except HakoError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        raise SystemExit(2)
