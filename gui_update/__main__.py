"""MID-360S operator GUI. Run with --demo, --build INPUT.zip or --install WORKSPACE."""
import argparse
import ast
import codecs
from copy import copy
from difflib import SequenceMatcher
import fcntl
import json
import os
from pathlib import Path, PurePosixPath
import shutil
import stat
import sys
import tempfile
import zipfile


MODULE = "field_capture_ui.py"
OLD_MARKER = "# MID360S single-screen controls v1"
ENGLISH_MARKER = "# MID360S single-screen controls v2"
READOUT_MARKER = "# MID360S single-screen controls v3"
OLDER_MARKERS = (OLD_MARKER, ENGLISH_MARKER, READOUT_MARKER)
MARKER = "# MID360S single-screen controls v4"
WRAPPER = "CaptureWindow = use_field_window(CaptureWindow)"


def resource_text(name):
    path = Path(sys.argv[0])
    if path.is_file() and zipfile.is_zipfile(path):
        with zipfile.ZipFile(path) as bundle:
            return bundle.read(name).decode("utf-8")
    return Path(__file__).with_name(name).read_text(encoding="utf-8")


def source_position(lines, row, col):
    # AST columns are UTF-8 byte offsets, even when one character uses several bytes.
    prefix = lines[row - 1].encode("utf-8")[:col].decode("utf-8")
    return sum(map(len, lines[:row - 1])) + len(prefix)


def inline_ui(name):
    # An installed capture_gui.py includes its runtime in the same file.
    return "\n".join(line for line in resource_text(name).strip().splitlines()
                     if not line.startswith("from field_runtime import "))


def carry_local_edits(previous, revised, local):
    previous = previous.strip().splitlines()
    local = local.strip().splitlines()
    if local == previous:
        return revised
    revised = revised.splitlines()
    stable = SequenceMatcher(None, previous, revised, autojunk=False).get_matching_blocks()
    changes = SequenceMatcher(None, previous, local, autojunk=False).get_opcodes()
    for tag, a, b, x, y in reversed(changes):
        if tag == "equal":
            continue
        spans = {(dest + a - src, dest + b - src) for src, dest, length in stable
                 if length and src <= a and b <= src + length}
        if len(spans) != 1:
            raise ValueError("A local edit overlaps the new field controls. Build from the original workspace or reconcile gui/capture_gui.py.")
        left, right = spans.pop()
        revised[left:right] = local[x:y]
    return "\n".join(revised)


def field_payload(local=None, marker=None):
    prefix = resource_text("field_runtime.py").strip() + "\n\n"
    ui = inline_ui(MODULE)
    if marker == READOUT_MARKER:
        # v3 was the first release to embed this runtime ahead of the UI.
        return carry_local_edits(prefix + inline_ui("previous_ui_v3.txt"), prefix + ui, local)
    if local is not None:
        ui = carry_local_edits(resource_text("previous_ui.txt"), ui, local)
    return prefix + ui


def modify_source(data):
    text = data.decode("utf-8-sig")
    tree = ast.parse(text)
    lines = text.splitlines(keepends=True)
    newline = "\r\n" if "\r\n" in text else "\n"
    marker_rows = [i for i, line in enumerate(lines)
                   if line.rstrip("\r\n") in (*OLDER_MARKERS, MARKER)]
    if marker_rows:
        start = marker_rows[0]
        end = next((i for i in range(start + 1, len(lines))
                    if lines[i].rstrip("\r\n") == WRAPPER), None)
        if len(marker_rows) != 1 or end is None:
            raise ValueError("The installed field controls are incomplete. Check gui/capture_gui.py.")
        marker = lines[start].rstrip("\r\n")
        if marker == MARKER:
            return data
        block = "".join(lines[start + 1:end])
        if marker == OLD_MARKER:
            for old, new in json.loads(resource_text("v1_labels.json")).items():
                block = block.replace(old, new)
        lines[start] = MARKER + newline
        lines[start + 1:end] = [(field_payload(block, marker) + "\n\n").replace("\n", newline)]
        translated = "".join(lines)
        compile(translated, "gui/capture_gui.py", "exec")
        return (codecs.BOM_UTF8 if data.startswith(codecs.BOM_UTF8) else b"") + translated.encode("utf-8")
    classes = [n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "CaptureWindow"]
    if len(classes) != 1:
        raise ValueError("Expected one CaptureWindow class in the MID-360S GUI.")
    window = classes[0]
    if not any(isinstance(n, ast.Call) and isinstance(n.func, ast.Name)
               and n.func.id == "CaptureWindow" for n in ast.walk(tree)):
        raise ValueError("Could not find where the GUI creates its CaptureWindow.")
    edits = []
    found = False
    for n in ast.walk(window):
        if not (isinstance(n, ast.Call) and isinstance(n.func, ast.Name)
                and n.func.id == "CaptureConfig"):
            continue
        knobs = {k.arg: k.value for k in n.keywords}
        if not {"exposure_us", "gain_db"} <= knobs.keys():
            continue
        for name, value in (("exposure_us", "DAY_EXPOSURE_US"), ("gain_db", "DAY_GAIN_DB")):
            expr = knobs[name]
            start = source_position(lines, expr.lineno, expr.col_offset)
            end = source_position(lines, expr.end_lineno, expr.end_col_offset)
            edits.append((start, end, value))
        found = True
    if not found:
        raise ValueError("Could not find the exposure_us and gain_db settings in CaptureWindow.")
    insert = sum(map(len, lines[:window.end_lineno]))
    extra = "\n\n" + MARKER + "\n" + field_payload() + "\n\n" + WRAPPER + "\n\n"
    edits.append((insert, insert, extra.replace("\n", newline)))
    for start, end, replacement in sorted(edits, reverse=True):
        text = text[:start] + replacement + text[end:]
    compile(text, "gui/capture_gui.py", "exec")
    result = text.encode("utf-8")
    return (codecs.BOM_UTF8 + result) if data.startswith(codecs.BOM_UTF8) else result


def source_member(archive):
    names = archive.namelist()
    candidates = []
    for name in names:
        p = PurePosixPath(name)
        if p.parts[-2:] != ("gui", "capture_gui.py") or "__MACOSX" in p.parts:
            continue
        if p.is_absolute() or ".." in p.parts:
            raise ValueError("The ZIP contains an invalid GUI path.")
        prefix = name[:-len("gui/capture_gui.py")]
        if prefix + "run_capture_gui.sh" in names and prefix + "gui/sensor_capture_core.py" in names:
            candidates.append(name)
    if len(candidates) != 1:
        raise ValueError("The ZIP must contain one workspace with gui/capture_gui.py, gui/sensor_capture_core.py, and run_capture_gui.sh.")
    return candidates[0]


def build_zip(original, output):
    original = original.expanduser().resolve()
    output = output.expanduser().absolute() if output else original.with_name(original.stem + "_field.zip")
    if original == output.resolve():
        raise ValueError("Choose a different filename for the output ZIP.")
    if output.exists():
        raise FileExistsError(f"{output} already exists. Use --output to choose a new filename.")
    tmp = None
    try:
        with zipfile.ZipFile(original) as src:
            target = source_member(src)
            updated = modify_source(src.read(target))
            with tempfile.NamedTemporaryFile(dir=output.parent, delete=False) as tmp:
                with zipfile.ZipFile(tmp, "w", allowZip64=True) as dst:
                    dst.comment = src.comment
                    for info in src.infolist():
                        if info.filename == target:
                            dst.writestr(copy(info), updated)
                        else:
                            with src.open(info) as inp, dst.open(copy(info), "w") as out:
                                shutil.copyfileobj(inp, out, length=1024 * 1024)
                tmp.flush()
                os.fsync(tmp.fileno())
        # Link only after the archive has been closed and verified; never clobber an old result.
        with zipfile.ZipFile(tmp.name) as result:
            if result.read(target) != updated:
                raise OSError("Could not verify the GUI code in the output ZIP.")
        os.link(tmp.name, output)
    finally:
        if tmp is not None:
            Path(tmp.name).unlink(missing_ok=True)
    print(f"Created {output}")
    print(f"Updated {target}")
    print("Extract the ZIP, open the workspace directory, and run 'bash run_capture_gui.sh --demo'.")


def install(folder):
    workspace = folder.expanduser().resolve()
    target = workspace / "gui" / "capture_gui.py"
    if not (workspace / "run_capture_gui.sh").is_file() or not (workspace / "gui" / "sensor_capture_core.py").is_file():
        raise ValueError("Select the extracted MID-360S workspace directory.")
    if target.is_symlink():
        raise ValueError(f"Update the workspace that contains the original file linked by {target}.")
    with target.open("rb") as src:
        fcntl.flock(src, fcntl.LOCK_EX)
        original = src.read()
        updated = modify_source(original)
        if updated == original:
            print("This workspace already uses the updated field controls.")
            return
        backup = target.with_name("capture_gui.before_field.py.bak")
        upgrading = any(m.encode("ascii") in original.splitlines() for m in OLDER_MARKERS)
        if backup.exists() and not upgrading and backup.read_bytes() != original:
            raise ValueError(f"The existing backup at {backup} belongs to a different GUI version.")
        if not backup.exists():
            # A hardlink preserves the original inode, mode and contents across the atomic replace.
            os.link(target, backup)
        with tempfile.NamedTemporaryFile(dir=target.parent, delete=False) as tmp:
            try:
                tmp.write(updated)
                os.fchmod(tmp.fileno(), stat.S_IMODE(os.fstat(src.fileno()).st_mode))
                tmp.flush()
                os.fsync(tmp.fileno())
                if target.read_bytes() != original:
                    raise ValueError("The GUI source changed during the update. Run the updater again.")
                os.replace(tmp.name, target)
            finally:
                Path(tmp.name).unlink(missing_ok=True)
    print(f"Updated {target}. Backup at {backup}.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--demo", action="store_true", help="open the simulated capture screen without ROS")
    modes.add_argument("--build", type=Path, metavar="INPUT.zip", help="build a project ZIP to copy to the Jetson")
    modes.add_argument("--install", type=Path, metavar="WORKSPACE", help="update an extracted MID-360S workspace")
    parser.add_argument("--output", type=Path, help="set the output ZIP filename for --build")
    args = parser.parse_args()
    if args.output and not args.build:
        parser.error("--output requires --build")
    if args.build:
        build_zip(args.build, args.output)
    elif args.install:
        install(args.install)
    else:
        from PyQt5 import QtWidgets
        from field_demo import DemoWindow
        app = QtWidgets.QApplication([sys.argv[0]])
        view = DemoWindow()
        view.show()
        return app.exec_()
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, ValueError, SyntaxError, ImportError, zipfile.BadZipFile) as exc:
        raise SystemExit(f"MID-360S: {exc}") from None
