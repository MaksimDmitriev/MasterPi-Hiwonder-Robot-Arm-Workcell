"""Preview or install the shared-Board HTTP hook in the existing MasterPi service."""

import argparse
import ast
import difflib
from pathlib import Path
import shutil


BEGIN_MARKER = "# BEGIN workcell shared-Board HTTP"
END_MARKER = "# END workcell shared-Board HTTP"


def add_http_hook(source, project_directory, host="0.0.0.0", port=8000, log_level="INFO"):
    """Preserve vendor source, inserting only after its camera/board setup."""
    project_directory = str(Path(project_directory).resolve())
    hook = (
        "    " + BEGIN_MARKER + "\n"
        "    sys.path.insert(0, {!r})\n"
        "    from command_server import start_http_server as _start_workcell_http\n"
        "    _workcell_http_server = _start_workcell_http(\n"
        "        board, host={!r}, port={!r}, log_level={!r},\n"
        "    )\n"
        "    " + END_MARKER + "\n"
    ).format(project_directory, host, port, log_level)
    if BEGIN_MARKER in source or END_MARKER in source:
        if hook in source:
            return source
        raise ValueError("A different workcell hook already exists; review it before changing configuration")

    tree = ast.parse(source)
    functions = [node for node in tree.body
                 if isinstance(node, ast.FunctionDef) and node.name == "startTruckPi"]
    board_creations = [node for node in tree.body if isinstance(node, ast.Assign)
                       and any(isinstance(target, ast.Name) and target.id == "board"
                               for target in node.targets)
                       and isinstance(node.value, ast.Call)
                       and isinstance(node.value.func, ast.Name) and node.value.func.id == "Board"]
    if len(functions) != 1 or len(board_creations) != 1:
        raise ValueError("Unsupported MasterPi layout: expected one Board and startTruckPi()")
    function = functions[0]
    camera_assignments = [node for node in function.body if isinstance(node, ast.Assign)
                          and any(isinstance(target, ast.Attribute)
                                  and isinstance(target.value, ast.Name)
                                  and target.value.id == "Running" and target.attr == "cam"
                                  for target in node.targets)]
    if len(camera_assignments) != 1:
        raise ValueError("Unsupported MasterPi layout: expected Running.cam setup before the main loop")
    setup = camera_assignments[0]
    following = function.body[function.body.index(setup) + 1:]
    if not following or not isinstance(following[0], ast.While):
        raise ValueError("Unsupported MasterPi layout: camera setup is not followed by the main loop")
    lines = source.splitlines(keepends=True)
    lines.insert(setup.end_lineno, "\n" + hook)
    patched = "".join(lines)
    ast.parse(patched)
    return patched


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--masterpi", type=Path, default=Path("/home/pi/MasterPi/MasterPi.py"))
    parser.add_argument("--project-directory", type=Path, default=Path(__file__).resolve().parent)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--log-level", choices=("DEBUG", "INFO", "WARNING", "ERROR"), default="INFO")
    parser.add_argument("--apply", action="store_true", help="Write the hook after creating a backup")
    args = parser.parse_args()
    try:
        for name in ("command_server.py", "robot_kinematics.py", "serial_ownership.py"):
            if not (args.project_directory / name).is_file():
                raise ValueError("Missing project file: " + name)
        original = args.masterpi.read_text()
        patched = add_http_hook(original, args.project_directory, args.host, args.port, args.log_level)
        if original == patched:
            print("Shared-Board HTTP hook is already installed with this configuration")
            return
        print("".join(difflib.unified_diff(
            original.splitlines(keepends=True), patched.splitlines(keepends=True),
            fromfile=str(args.masterpi), tofile=str(args.masterpi) + " (with HTTP hook)",
        )), end="")
        if not args.apply:
            print("Preview only. Re-run with --apply to install the hook.")
            return
        backup = args.masterpi.with_name(args.masterpi.name + ".workcell-http.bak")
        if backup.exists():
            raise ValueError("Backup already exists; review it before proceeding: " + str(backup))
        shutil.copy2(args.masterpi, backup)
        args.masterpi.write_text(patched)
        print("Backup: " + str(backup))
        print("Installed. Restart the existing MasterPi service to activate HTTP; "
              "do not launch a second MasterPi or command_server process.")
    except (OSError, ValueError, SyntaxError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
