from __future__ import annotations

import importlib.util
import io
import json
import os
import subprocess
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import patch


MODULE_PATH = Path(__file__).with_name("hako.py")
SPEC = importlib.util.spec_from_file_location("hako_build_tool", MODULE_PATH)
assert SPEC is not None and SPEC.loader is not None
HAKO = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(HAKO)
REPO_ROOT = MODULE_PATH.resolve().parents[1]


class ManifestTests(unittest.TestCase):
    def test_default_manifest_preserves_native_build_directory(self):
        cfg = HAKO.resolve_config(
            HAKO.load_simple_yaml(REPO_ROOT / "hakoniwa-build.yaml")
        )
        self.assertEqual(cfg, {"version": 1, "build": {"dir": "auto"}})
        self.assertIsNone(HAKO._resolved_build_dir(cfg["build"]["dir"], REPO_ROOT))

    def test_explicit_build_directory_is_repo_relative(self):
        resolved = HAKO._resolved_build_dir("out/mujoco", REPO_ROOT)
        self.assertEqual(resolved, (REPO_ROOT / "out" / "mujoco").resolve())

    def test_absolute_build_directory_is_rejected(self):
        with self.assertRaisesRegex(HAKO.ConfigError, "repository-relative"):
            HAKO.resolve_config(
                {"version": 1, "build": {"dir": str(REPO_ROOT / "out")}}
            )

    def test_unknown_key_is_rejected(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "build.yaml"
            path.write_text(
                "version: 1\nbuild:\n  dir: auto\n  type: Release\n",
                encoding="utf-8",
            )
            with self.assertRaisesRegex(HAKO.ConfigError, "unknown key"):
                HAKO.resolve_config(HAKO.load_simple_yaml(path))

    def test_default_manifest_is_repo_relative_and_explicit_config_is_cwd_relative(self):
        self.assertEqual(
            HAKO.resolve_manifest_path(None, REPO_ROOT),
            REPO_ROOT / "hakoniwa-build.yaml",
        )
        with tempfile.TemporaryDirectory() as temp_dir:
            work = Path(temp_dir)
            custom = work / "custom.yaml"
            custom.write_text("version: 1\nbuild:\n  dir: auto\n", encoding="utf-8")
            with patch("pathlib.Path.cwd", return_value=work):
                self.assertEqual(
                    HAKO.resolve_manifest_path("custom.yaml", REPO_ROOT),
                    custom.resolve(),
                )

    def test_config_option_stays_with_hako_and_native_args_follow_separator(self):
        args, native_args = HAKO.parse_cli(
            ["build", "--config", "custom.yaml", "--", "-G", "Ninja"]
        )
        self.assertEqual(args.command, "build")
        self.assertEqual(args.config, "custom.yaml")
        self.assertEqual(native_args, ["-G", "Ninja"])


class NativeMappingTests(unittest.TestCase):
    def test_v1_dry_run_output(self):
        with patch.object(HAKO.sys, "platform", "linux"), patch.object(HAKO.subprocess, "run") as run:
            for args, directory, script in (
                (["doctor"], "auto", "doctor.bash"),
                (["build", "--build-dir", "out", "--", "-DUSE_VIEWER=OFF"],
                 str(Path("out").resolve()), "build.bash -DUSE_VIEWER=OFF"),
            ):
                with self.subTest(args=args), redirect_stdout(io.StringIO()) as output:
                    self.assertEqual(HAKO.main(["--dry-run", *args]), 0)
                    self.assertEqual(output.getvalue().splitlines(), [
                        f"Build manifest: {REPO_ROOT / 'hakoniwa-build.yaml'}",
                        f"Build directory: {directory}",
                        f"> bash {REPO_ROOT}/{script}",
                    ])
            run.assert_not_called()

    def test_cli_build_directory_overrides_manifest_on_both_platforms(self):
        with tempfile.TemporaryDirectory() as tmp:
            expected = str(Path(tmp).resolve() / "external")
            previous = Path.cwd()
            try:
                os.chdir(tmp)
                args, native = HAKO.parse_cli(["build", "--build-dir", "external", "--", "-G", "Ninja"])
                for platform in ("linux", "win32"):
                    with self.subTest(platform=platform), patch.object(HAKO.sys, "platform", platform), patch.object(HAKO, "_powershell", return_value="pwsh"):
                        command, env = HAKO.resolve_command(args.command, native, build_dir="out/legacy", explicit_build_dir=args.build_dir)
                        if platform == "win32":
                            self.assertEqual(command[command.index("-BuildDirName") + 1], expected)
                        else:
                            self.assertEqual(env["HAKO_BUILD_DIR"], expected)
                        self.assertEqual(command[-2:], ["-G", "Ninja"])
            finally:
                os.chdir(previous)

    def test_windows_preflight_accepts_an_initially_empty_issue_collection(self):
        script = (REPO_ROOT / "build-win.ps1").read_text(encoding="utf-8-sig")
        function_start = script.index("function Add-Issue")
        function_end = script.index("function Test-CMakeConfig", function_start)
        add_issue = script[function_start:function_end]
        self.assertIn("[AllowEmptyCollection()]", add_issue)

    def test_posix_auto_keeps_existing_native_default(self):
        with patch.object(HAKO.sys, "platform", "linux"):
            command, env = HAKO.resolve_command("build", [], build_dir="auto")
        self.assertEqual(command, ["bash", str(REPO_ROOT / "build.bash")])
        self.assertNotIn("HAKO_BUILD_DIR", env)

    def test_posix_explicit_build_dir_maps_to_environment(self):
        expected = (REPO_ROOT / "out" / "mujoco").resolve()
        with patch.object(HAKO.sys, "platform", "linux"):
            command, env = HAKO.resolve_command("build", [], build_dir="out/mujoco")
        self.assertEqual(command, ["bash", str(REPO_ROOT / "build.bash")])
        self.assertEqual(env["HAKO_BUILD_DIR"], str(expected))

    def test_windows_explicit_build_dir_maps_to_native_argument(self):
        with patch.object(HAKO.sys, "platform", "win32"), patch.object(
            HAKO, "_powershell", return_value="pwsh"
        ):
            command, _env = HAKO.resolve_command("build", [], build_dir="out/mujoco")
        self.assertEqual(
            command,
            [
                "pwsh",
                "-NoProfile",
                "-ExecutionPolicy",
                "Bypass",
                "-File",
                str(REPO_ROOT / "build-win.ps1"),
                "-BuildDirName",
                "out/mujoco",
            ],
        )

    def test_doctor_keeps_existing_native_entry_points(self):
        with patch.object(HAKO.sys, "platform", "linux"):
            command, _env = HAKO.resolve_command("doctor", [], build_dir="auto")
        self.assertEqual(command, ["bash", str(REPO_ROOT / "doctor.bash")])

        with patch.object(HAKO.sys, "platform", "win32"), patch.object(
            HAKO, "_powershell", return_value="pwsh"
        ):
            command, _env = HAKO.resolve_command("doctor", [], build_dir="auto")
        self.assertEqual(
            command,
            [
                "pwsh",
                "-NoProfile",
                "-ExecutionPolicy",
                "Bypass",
                "-File",
                str(REPO_ROOT / "build-win.ps1"),
                "-DoctorOnly",
            ],
        )


class RecipeTests(unittest.TestCase):
    def setUp(self):
        work = Path(self.enterContext(tempfile.TemporaryDirectory())).resolve()
        self.build = work / "build tree"
        self.prefix = work / "install tree"
        self.version = (REPO_ROOT / "MUJOCO_VERSION.txt").read_text().strip()
        self.options = ["--build-dir", str(self.build), "--install-dir", str(self.prefix)]
        self.env = self.enterContext(patch.dict(os.environ, {"HAKONIWA_RECIPE_INSTALL": str(self.prefix)}))
        self.env.pop("MUJOCO_ROOT", None)
        self.enterContext(patch.object(HAKO.sys, "platform", "linux"))
        self.output = self.enterContext(redirect_stdout(io.StringIO()))

    def stub_core_install(self):
        config = self.prefix / "lib/cmake/hakoniwa-core/hakoniwa-coreConfig.cmake"
        config.parent.mkdir(parents=True)
        config.touch()
        self.enterContext(patch.object(HAKO.shutil, "which", return_value="/stub/tool"))

    def test_recipe_requires_both_directories_and_matching_prefix(self):
        with self.assertRaisesRegex(HAKO.HakoError, "require --build-dir and --install-dir"):
            HAKO.main(["configure", "--build-dir", str(self.build)])
        self.env["HAKONIWA_RECIPE_INSTALL"] = str(self.build)
        with self.assertRaisesRegex(HAKO.HakoError, "must match HAKONIWA_RECIPE_INSTALL"):
            HAKO.main(["build", *self.options, "--dry-run"])

    def test_recipe_windows_reports_unsupported(self):
        with patch.object(HAKO.sys, "platform", "win32"):
            with self.assertRaisesRegex(HAKO.HakoError, "macOS and Linux only"):
                HAKO.main(["configure", *self.options])

    def test_dry_run_has_no_side_effects_and_passes_native_args(self):
        with patch.object(HAKO.subprocess, "run") as run:
            for phase in ("doctor", "configure", "build", "install"):
                native = ["--", "-G", "Ninja"] if phase == "configure" else []
                self.assertEqual(HAKO.main([phase, *self.options, "--dry-run", *native]), 0)
            run.assert_not_called()
        self.assertIn("> cmake -G Ninja -S", self.output.getvalue())
        self.assertEqual(self.output.getvalue().count("Configure may download the pinned MuJoCo SDK"), 1)
        self.assertIn(f'> cmake --build "{self.build}"', self.output.getvalue())
        self.assertFalse(self.build.exists())
        self.assertFalse(self.prefix.exists())

    def test_lifecycle_records_configured_paths_and_install_provenance(self):
        self.stub_core_install()
        sources = {"revision": "robots-sha", "thirdparty/hakoniwa-pdu-endpoint": "endpoint-sha"}
        with (
            patch.object(HAKO, "recipe_sources", return_value=sources),
            patch.object(HAKO.subprocess, "run", return_value=subprocess.CompletedProcess([], 0)) as run,
        ):
            with self.assertRaisesRegex(HAKO.HakoError, "run configure first"):
                HAKO.main(["build", *self.options])
            self.assertEqual(HAKO.main(["doctor", *self.options]), 0)
            run.assert_not_called()
            self.assertIn("MuJoCo SDK managed by CMake", self.output.getvalue())
            self.assertEqual(HAKO.main(["configure", *self.options]), 0)
            self.assertIn("-DHAKO_RECIPE_MUJOCO_ROOT=", run.call_args.args[0])
            configured = json.loads((self.build / "hako-configure.json").read_text())
            self.assertIsNone(configured["mujoco_root"])
            with self.assertRaisesRegex(HAKO.HakoError, "run build first"):
                HAKO.main(["install", *self.options])
            with patch.dict(os.environ, {"HAKONIWA_RECIPE_INSTALL": str(self.prefix.parent / "other")}):
                with self.assertRaisesRegex(HAKO.HakoError, "install_dir differs from configure"):
                    HAKO.main(["build", "--build-dir", str(self.build), "--install-dir", os.environ["HAKONIWA_RECIPE_INSTALL"]])
            self.assertEqual(HAKO.main(["build", *self.options]), 0)
            self.assertEqual(HAKO.main(["install", *self.options]), 0)
            self.assertEqual(run.call_count, 3)
            self.assertIn(str(self.prefix), run.call_args.args[0])

        marker = json.loads((self.prefix / HAKO.RECIPE_SHARE / "installed.json").read_text())
        self.assertEqual(marker, {
            "revision": "robots-sha", "core_prefix": str(self.prefix),
            "endpoint_revision": "endpoint-sha", "mujoco_version": self.version,
        })

    def test_configure_uses_local_sdk_override(self):
        self.stub_core_install()
        major, minor, patch_version = map(int, self.version.split("."))
        header_version = major * 1000000 + minor * 1000 + patch_version
        for platform, library_path in (
            ("linux", f"lib/libmujoco.so.{self.version}"),
            ("darwin", f"lib/mujoco.framework/Versions/A/libmujoco.{self.version}.dylib"),
        ):
            with (
                self.subTest(platform=platform),
                patch.object(HAKO.sys, "platform", platform),
                patch.object(HAKO, "recipe_sources", return_value={}),
                patch.object(HAKO.subprocess, "run", return_value=subprocess.CompletedProcess([], 0)) as run,
            ):
                sdk = self.build.parent / f"{platform} SDK"
                self.env["MUJOCO_ROOT"] = str(sdk)
                with self.assertRaisesRegex(HAKO.HakoError, "SDK not found"):
                    HAKO.main(["configure", *self.options])
                run.assert_not_called()
                header = sdk / "include/mujoco/mujoco.h"
                header.parent.mkdir(parents=True)
                header.write_text(f"#define mjVERSION_HEADER {header_version}\n")
                library = sdk / library_path
                library.parent.mkdir(parents=True)
                library.touch()
                self.assertEqual(HAKO.main(["configure", *self.options]), 0)
                self.assertIn(f"-DHAKO_RECIPE_MUJOCO_ROOT={sdk}", run.call_args.args[0])
                configured = json.loads((self.build / "hako-configure.json").read_text())
                self.assertEqual(configured["mujoco_root"], str(sdk))
        self.assertNotIn("may download", self.output.getvalue())


if __name__ == "__main__":
    unittest.main()
