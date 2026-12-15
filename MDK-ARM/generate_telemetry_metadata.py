"""Run the shared metadata generator for the application sources in this project."""

import argparse
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET


MDK_DIR = Path(__file__).resolve().parent
ROOT = MDK_DIR.parent
LIBRARY = ROOT / "telemetry"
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--system-include", type=Path, help="Arm Compiler 6 system header directory")
    args = parser.parse_args()
    if not (LIBRARY / "generate_metadata.py").is_file():
        parser.error("initialize telemetry with git submodule update --init")
    include = args.system_include
    if include is None:
        compiler = shutil.which("armclang")
        if compiler:
            include = Path(compiler).resolve().parent.parent / "include"
    if include is None or not (include / "stdio.h").is_file():
        parser.error("put armclang on PATH or pass --system-include with the AC6 include directory")

    sys.path.insert(0, str(LIBRARY))
    try:
        import generate_metadata as generator
    except ModuleNotFoundError as error:
        parser.error(f"{error}; install with python -m pip install -r telemetry/requirements.txt")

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
