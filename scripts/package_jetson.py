#!/usr/bin/env python3
"""Package the ROS/GUI capture application for Jetson, excluding offline tools."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import zipfile


ROOT = Path(__file__).resolve().parent.parent
SKIP = {".git", "__pycache__", ".pytest_cache", ".ipynb_checkpoints", "build", "install", "log", ".deps", "dist", "tool_backups"}
BINARIES = {".a", ".so", ".o", ".pyc", ".dll", ".exe", ".lib", ".pdb", ".bin", ".elf"}
OFFLINE_DATA = {".ply", ".pcd", ".mcap", ".db3", ".bag", ".ipynb"}
CAPTURE_PATHS = (
    "src/livox_ros_driver2", "src/livox_pointcloud_bridge", "src/flir_camera_driver",
    "src/livox_flir_sync_ros2", "src/mid360_flir_clock", "src/mid360_flir_clock.ino",
    "gui", "scripts", "vendor", "config",
)


def digest(path):
    result = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            result.update(chunk)
    return result.hexdigest()


def include_file(file, stage):
    relative = file.relative_to(stage)
    return (file.is_file() and not any(part in SKIP for part in relative.parts)
            and file.name != "capture_gui_settings.json"
            and file.suffix not in BINARIES | OFFLINE_DATA and ".so." not in file.name)


def stage_workspace(stage):
    # The stage is generated output: remove previous profiles before copying.
    if stage.exists():
        shutil.rmtree(stage)
    stage.mkdir(parents=True, exist_ok=True)
    for folder in CAPTURE_PATHS:
        source = ROOT / folder
        files = [source] if source.is_file() else source.rglob("*")
        for file in files:
            relative = file.relative_to(ROOT)
            if any(part in SKIP for part in relative.parts) or not file.is_file():
                continue
            if file.name == "capture_gui_settings.json" or file.suffix in BINARIES | OFFLINE_DATA or ".so." in file.name:
                continue
            with file.open("rb") as stream:
                if stream.read(4) == b"\x7fELF":
                    continue
            target = stage / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(file, target)
    for name in (".gitignore", "run_capture_gui.sh", "run_static_calib.sh", "run_esp32_sync.sh"):
        if (ROOT / name).is_file():
            shutil.copy2(ROOT / name, stage / name)
    shutil.copy2(ROOT / "scripts/README_JETSON_CAPTURE.md", stage / "README.md")
    shutil.copy2(ROOT / "scripts/capture.colcon.meta", stage / "colcon.meta")
    lock = json.loads((ROOT / "SOURCE_LOCK.json").read_text())
    lock["sources"] = [item for item in lock["sources"]
                       if item["path"] != "src/direct_visual_lidar_calibration"]
    lock["package_profile"] = "ros_gui_capture"
    (stage / "SOURCE_LOCK.json").write_text(json.dumps(lock, indent=2) + "\n")
    verification = json.loads((ROOT / "BUILD_VERIFICATION.json").read_text())
    verification.pop("moving_bag_colored_notebook", None)
    verification["package_profile"] = "ros_gui_capture"
    verification["package_excludes"] = ["offline calibration", "notebooks", "PLY/PCD exports", "recordings",
                                       "laptop binaries", "virtual environments", "local GUI settings"]
    (stage / "BUILD_VERIFICATION.json").write_text(json.dumps(verification, indent=2) + "\n")
    (stage / "data").mkdir(exist_ok=True)
    (stage / "data/README.md").write_text("# Capture data\n\nNew recordings are created under data/bags/. Old laptop recordings are not included in the source-only Jetson ZIP.\n")


def make_archive(stage):
    manifest = []
    for file in sorted(p for p in stage.rglob("*") if include_file(p, stage) and p.name not in {"PACKAGE_MANIFEST.json", "SHA256SUMS.txt"}):
        relative = str(file.relative_to(stage))
        manifest.append(dict(path=relative, bytes=file.stat().st_size, sha256=digest(file)))
    (stage / "PACKAGE_MANIFEST.json").write_text(json.dumps(dict(target="Jetson Ubuntu 22.04 / ROS 2 Humble / ARM64", profile="ros_gui_capture", source_only=True, files=manifest), indent=2) + "\n")
    (stage / "SHA256SUMS.txt").write_text("\n".join(f"{item['sha256']}  {item['path']}" for item in manifest) + "\n")
    archive = ROOT / "dist/mid360s_jetson_humble.zip"
    with zipfile.ZipFile(archive, "w", zipfile.ZIP_DEFLATED, compresslevel=6) as output:
        for file in sorted(p for p in stage.rglob("*") if include_file(p, stage)):
            output.write(file, Path("mid360s") / file.relative_to(stage))
    with zipfile.ZipFile(archive) as output:
        error = output.testzip()
        if error:
            raise RuntimeError(f"ZIP integrity failure: {error}")
    (ROOT / "dist/mid360s_jetson_humble.zip.sha256").write_text(digest(archive) + "  " + archive.name + "\n")
    print(json.dumps(dict(archive=str(archive), bytes=archive.stat().st_size, files=len(manifest), crc_verified=True), indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stage-only", action="store_true")
    args = parser.parse_args()
    stage = ROOT / "dist/jetson_source/mid360s"
    stage_workspace(stage)
    print(f"Source workspace staged: {stage}", flush=True)
    if not args.stage_only:
        make_archive(stage)


if __name__ == "__main__":
    main()
