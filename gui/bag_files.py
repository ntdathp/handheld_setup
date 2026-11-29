"""Human-readable closed bag names and guarded deletion of GUI-owned recordings."""
import fcntl
import json
from pathlib import Path
import shutil

import yaml


CREATOR = "mid360_capture_gui"


def rename_closed_bag(path, stamp, duration):
    path = Path(path)
    metadata_path = path / "metadata.yaml"
    data = yaml.safe_load(metadata_path.read_text())
    info = data["rosbag2_bagfile_information"]
    prefix = "demo" if path.name.startswith("demo_") else "capture"
    name = f"{prefix}_{stamp}__{duration:.1f}s"
    destination = path.parent / name
    number = 2
    while destination.exists():
        destination = path.parent / f"{name}__{number:02d}"
        number += 1
    mapping = {}
    for index, old in enumerate(info["relative_file_paths"]):
        if Path(old).name != old:
            raise ValueError("Unexpected data path in the newly recorded bag metadata")
        new = f"{destination.name}_{index}{Path(old).suffix}"
        (path / old).rename(path / new)
        mapping[old] = new
    info["relative_file_paths"] = [mapping[name] for name in info["relative_file_paths"]]
    for entry in info.get("files") or []:
        entry["path"] = mapping.get(entry["path"], entry["path"])
    temporary = path / "metadata.yaml.new"
    temporary.write_text(yaml.safe_dump(data, sort_keys=False))
    temporary.replace(metadata_path)
    path.rename(destination)
    return destination


def owned_bag_info(path):
    path = Path(path)
    if path.is_symlink() or not path.is_dir() or not path.name.startswith(("capture_", "demo_")):
        return None
    marker = path / "capture_summary.json"
    if marker.is_symlink() or not marker.is_file():
        return None
    try:
        data = json.loads(marker.read_text())
        if data.get("creator") != CREATOR or not data.get("session_id"):
            return None
        return dict(path=str(path.resolve()), session_id=data["session_id"],
                    start_time_ns=int(data["start_time_ns"]),
                    duration_seconds=data.get("duration_seconds"),
                    file_size_bytes=data.get("file_size_bytes", 0), status=data.get("status", "partial"))
    except (OSError, ValueError, KeyError, TypeError):
        return None


def find_latest_bag(root):
    root = Path(root).expanduser().resolve()
    if not root.is_dir():
        return None
    candidates = [info for child in root.iterdir() if (info := owned_bag_info(child))]
    return max(candidates, key=lambda info: info["start_time_ns"], default=None)


def delete_confirmed_bag(root, path, session_id):
    """Called only after UI confirmation; never accepts a different or active bag."""
    root = Path(root).expanduser().resolve()
    original = Path(path)
    if original.is_symlink() or original.resolve().parent != root:
        raise ValueError("Deletion is restricted to a GUI-created bag in the selected recording folder")
    current = find_latest_bag(root)
    info = owned_bag_info(original)
    if not info or not current or info["session_id"] != session_id or current["path"] != info["path"]:
        raise ValueError("The latest bag changed. Review its name and confirm deletion again")
    with (original / ".capture_gui.lock").open("a+b") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise ValueError("This bag is still being recorded or finalized and cannot be deleted") from error
        refreshed = owned_bag_info(original)
        if not refreshed or refreshed["session_id"] != session_id:
            raise ValueError("The selected bag changed; deletion was cancelled")
        shutil.rmtree(original)
