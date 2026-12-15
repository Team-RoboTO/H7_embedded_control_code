"""Run the shared metadata generator for the application sources in this project."""

import argparse
import hashlib
from pathlib import Path
import shutil
import subprocess
import sys
import time
import venv
import xml.etree.ElementTree as ET


MDK_DIR = Path(__file__).resolve().parent
ROOT = MDK_DIR.parent
LIBRARY = ROOT / "telemetry"
VENV = ROOT / ".telemetry-venv"
APPLICATION_DIRS = {"Application", "BSP", "Components", "Core", "USB_DEVICE"}


def project_inputs():
    target = ET.parse(MDK_DIR / "COD_H7_Template.uvprojx").find("./Targets/Target")
    c_options = target.find("./TargetOption/TargetArmAds/Cads/VariousControls")
    flags = [
        "--target=arm-none-eabi", "-mcpu=cortex-m7", "-mthumb",
        "-mfpu=fpv5-d16", "-mfloat-abi=hard", "-std=c99",
        "-funsigned-char", "-fshort-enums", "-fshort-wchar",
        "-D__ARMCC_VERSION=" + target.findtext("pCCUsed").split("::", 1)[0],
    ]
    flags += ["-D" + name for name in c_options.findtext("Define").split(",") if name]
    flags += ["-I" + str((MDK_DIR / path).resolve())
              for path in c_options.findtext("IncludePath").split(";") if path]

    # The upstream CLI scans entire directories, including unbuilt .c files.
    # Use its generator API with the project file list instead. Include headers
    # in the allowlist so annotations in headers included by those files count.
    sources = set()
    for file in target.findall("./Groups/Group/Files/File"):
        path = (MDK_DIR / file.findtext("FilePath").replace("\\", "/")).resolve()
        if (path.is_relative_to(ROOT) and path.relative_to(ROOT).parts[0] in APPLICATION_DIRS
                and path.suffix == ".c"
                and file.findtext("./FileOption/CommonProperty/IncludeInBuild") != "0"):
            sources.add(path)
    for directory in APPLICATION_DIRS:
        sources.update(path.resolve() for path in (ROOT / directory).rglob("*.h"))
    return sorted(sources), flags


def prepare_venv():
    requirements = (LIBRARY / "requirements.txt").read_text(encoding="utf-8")
    lockfile = MDK_DIR / "telemetry-requirements.lock"
    locked = lockfile.read_text(encoding="utf-8")

    def pins(contents):
        return [line.rstrip(" \\") for raw in contents.splitlines()
                if (line := raw.strip()) and not line.startswith(("#", "--hash="))]

    if pins(requirements) != pins(locked):
        raise RuntimeError(f"Update {lockfile.name} to match telemetry/requirements.txt")

    # Isolate environments by Python installation and locked dependency set.
    identity = "\0".join((sys.base_prefix, sys.version, locked)).encode("utf-8")
    environment = VENV / hashlib.sha256(identity).hexdigest()[:16]
    stamp = environment / ".ready"
    interpreter = environment / ("Scripts/python.exe" if sys.platform == "win32" else "bin/python")

    def ready():
        return interpreter.is_file() and stamp.is_file()

    if ready():
        return interpreter

    # Do not let simultaneous IDE builds write to the same environment.
    environment.mkdir(parents=True, exist_ok=True)
    lock = environment / ".setup-lock"
    deadline = time.monotonic() + 300
    while True:
        try:
            lock.mkdir()
            break
        except FileExistsError as error:
            if time.monotonic() >= deadline:
                raise RuntimeError(
                    f"Timed out waiting for telemetry setup. If no build is running, "
                    f"remove {lock} and retry."
                ) from error
            time.sleep(0.25)
    try:
        if not ready():
            stamp.unlink(missing_ok=True)
            print(f"Installing telemetry dependencies in {environment}", flush=True)
            venv.create(environment, with_pip=True)
            subprocess.run(
                [str(interpreter), "-I", "-m", "pip", "--disable-pip-version-check",
                 "--no-input", "install", "--require-hashes", "--only-binary=:all:",
                 "-r", str(lockfile)],
                check=True,
            )
            stamp.touch()
    finally:
        lock.rmdir()
    return interpreter


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--system-include", type=Path, help="Arm Compiler 6 system header directory")
    args = parser.parse_args()
    if sys.version_info < (3, 10):
        parser.error("Python 3.10 or newer is required")
    if not (LIBRARY / "generate_metadata.py").is_file():
        parser.error("initialize telemetry with git submodule update --init")
    include = args.system_include
    if include is None:
        compiler = shutil.which("armclang")
        if compiler:
            include = Path(compiler).resolve().parent.parent / "include"
    if include is None or not (include / "stdio.h").is_file():
        parser.error("put armclang on PATH or pass --system-include with the AC6 include directory")

    try:
        interpreter = prepare_venv()
        if Path(sys.prefix).resolve() != interpreter.parent.parent.resolve():
            return subprocess.call([str(interpreter), "-I", str(Path(__file__).resolve()), *sys.argv[1:]])
    except (OSError, RuntimeError, subprocess.CalledProcessError) as error:
        parser.error(f"telemetry Python setup failed: {error}")

    sys.path.insert(0, str(LIBRARY))
    try:
        import generate_metadata as generator
    except ModuleNotFoundError as error:
        parser.error(f"{error}; remove {VENV} and rebuild to reinstall telemetry dependencies")

    try:
        sources, flags = project_inputs()
        flags += ["-isystem", str(include.resolve())]
        entries = generator.find_annotated_globals(sources, flags)
        output = ROOT / "telemetry.g.c"
        # Do not force recompilation if the table has not changed.
        if not output.exists() or output.read_text(encoding="utf-8") != generator.render_metadata(entries):
            generator.write_metadata(ROOT, entries)
        print(f"Telemetry metadata: {output}")
    except (OSError, ValueError, generator.cindex.TranslationUnitLoadError,
            generator.cindex.LibclangError) as error:
        print(f"Telemetry metadata generation failed: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
