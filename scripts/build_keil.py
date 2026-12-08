"""Build the Keil MDK project from the command line using ARM Compiler 6 (armclang).

Usage:
    python scripts/build_keil.py [--keil-root <path>] [--profile default|read-only|lmpc-shadow] [--commissioned]
"""

import argparse
import os
from pathlib import Path
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET


def find_keil_root(explicit_root: Path | None) -> Path | None:
    if explicit_root is not None:
        return explicit_root if (explicit_root / "ARM/ARMCLANG/bin/armclang.exe").is_file() else None

    armclang_on_path = shutil.which("armclang")
    if armclang_on_path:
        candidate = Path(armclang_on_path).resolve().parents[3]
        if (candidate / "ARM/ARMCLANG/bin/armclang.exe").is_file():
            return candidate

    candidates = [
        os.environ.get("KEIL_ROOT"),
        "C:/Keil_v5",
        "D:/Keil_v5",
        "D:/app/Keil_v5",
    ]
    for path in candidates:
        if path and (Path(path) / "ARM/ARMCLANG/bin/armclang.exe").is_file():
            return Path(path)
    return None


def check_passive_image(map_path: Path, profile: str) -> None:
    symbols = set(
        re.findall(
            r"^\s*(\w+)\s+0x[0-9a-f]+\s+(?:Thumb|ARM) Code\b",
            map_path.read_text(encoding="utf-8", errors="replace"),
            re.M,
        )
    )
    tx_symbols = {
        "HAL_FDCAN_AddMessageToTxFifoQ",
        "HAL_FDCAN_AddMessageToTxBuffer",
        "HAL_FDCAN_EnableTxBufferRequest",
    }
    if symbols & tx_symbols:
        raise SystemExit(f"Passive image links CAN transmission code: {sorted(symbols & tx_symbols)}")
    required = {"MotorFoc_OnGroupFast"}
    if profile == "lmpc-shadow":
        required.add("Lmpc_Solve")
    if symbols & required != required:
        raise SystemExit(f"Passive image lost required code: {sorted(required - symbols)}")
    print(f"PASS: {profile} keeps {', '.join(sorted(required))} and links no CAN transmission code")


def main() -> None:
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--keil-root", type=Path, default=None, help="Root directory of Keil_v5")
    parser.add_argument(
        "--profile",
        choices=("default", "read-only", "leg-pd-left", "leg-pd-right", "lmpc-shadow"),
        default="default",
    )
    parser.add_argument(
        "--commissioned",
        action="store_true",
        help="Enable ROBOT_COMMISSIONED_PRESET=1 for the calibrated 4015/2808 prototype.",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        help="Write firmware, objects and logs under build/<dir>.",
    )
    args = parser.parse_args()

    build_root = (root / "build").resolve()
    requested_output = (root / args.output_dir).resolve() if args.output_dir is not None else None
    if requested_output is not None and not requested_output.is_relative_to(build_root):
        parser.error("--output-dir must stay under the project's build/ directory.")

    keil = find_keil_root(args.keil_root)
    if keil is None:
        parser.error("ARM Compiler 6 not found; pass --keil-root or set KEIL_ROOT.")
    toolchain = keil / "ARM/ARMCLANG/bin"

    project_dir = root / "MDK-ARM"
    project = ET.parse(project_dir / "H723_LMPC.uvprojx")
    target = project.find("./Targets/Target")
    common = target.find("./TargetOption/TargetCommonOption")
    output = (project_dir / common.findtext("OutputDirectory").replace("\\", "/")).resolve()
    listings = (project_dir / common.findtext("ListingPath").replace("\\", "/")).resolve()
    if not output.is_relative_to(build_root) or not listings.is_relative_to(build_root):
        parser.error("Project output/listing directories must stay under build/.")

    name = common.findtext("OutputName")
    if args.profile != "default":
        output = (build_root / args.profile).resolve()
        listings = output / "listings"
        name = "H723_READ_ONLY" if args.profile == "read-only" else "H723_" + args.profile.replace("-", "_").upper()
    if requested_output is not None:
        output = requested_output
        listings = output / "listings"
    output.mkdir(parents=True, exist_ok=True)
    listings.mkdir(parents=True, exist_ok=True)

    controls = target.find("./TargetOption/TargetArmAds/Cads/VariousControls")
    flags = [
        "--target=arm-arm-none-eabi",
        "-mcpu=cortex-m7",
        "-mfpu=fpv5-sp-d16",
        "-mfloat-abi=hard",
        "-std=c99",
        "-O2",
        "-ffunction-sections",
        "-fdata-sections",
        "-fshort-enums",
        "-fshort-wchar",
        "-D__MICROLIB",
    ]
    if common.findtext("DebugInformation") == "1":
        flags.append("-gdwarf-3")
    flags += ["-D" + value for value in controls.findtext("Define").split(",") if value]
    if args.commissioned:
        flags.append("-DROBOT_COMMISSIONED_PRESET=1")

    if args.profile == "lmpc-shadow":
        flags += ["-DLMPC_SHADOW_BUILD=1", "-DROBOT_DEFAULT_FEEDBACK_ONLY=1", "-DMOTOR_COMMAND_TX_ENABLED=0"]
        name = "H723_LMPC_SHADOW"
    elif args.profile == "read-only":
        flags += ["-DROBOT_DEFAULT_FEEDBACK_ONLY=1", "-DROBOT_TELEMETRY_READ_ONLY_BUILD=1", "-DMOTOR_COMMAND_TX_ENABLED=0"]
    elif args.profile != "default":
        flags.append("-DROBOT_LEG_PD_TEST_SIDE=" + ("0" if args.profile == "leg-pd-left" else "1"))

    for include in controls.findtext("IncludePath").split(";"):
        directory = (project_dir / include.replace("\\", "/")).resolve()
        if not directory.is_dir():
            parser.error(f"Missing include directory: {directory}")
        flags += ["-I", str(directory)]

    units = [
        (project_dir / file.findtext("FilePath").replace("\\", "/")).resolve()
        for file in target.findall("./Groups/Group/Files/File")
        if file.findtext("FileType") in ("1", "2")
    ]

    log_path = output / "build.log"
    objects = []
    seen = set()
    with log_path.open("w", encoding="utf-8") as log:
        def run(arguments):
            result = subprocess.run(
                [str(arg) for arg in arguments],
                cwd=project_dir,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                errors="replace",
            )
            log.write(subprocess.list2cmdline([str(arg) for arg in arguments]) + "\n" + result.stdout)
            log.flush()
            if result.stdout:
                print(result.stdout, end="", flush=True)
            if result.returncode:
                raise SystemExit(f"Build failed ({result.returncode}); see {log_path}")

        for source in units:
            if not source.is_file():
                parser.error(f"Missing source: {source}")
            obj = output / (source.stem.lower() + ".o")
            if obj.name in seen:
                parser.error(f"Duplicate object name: {obj.name}")
            seen.add(obj.name)
            objects.append(obj)
            if source.suffix.lower() == ".c":
                run([toolchain / "armclang.exe", *flags, "-c", source, "-o", obj])
            else:
                asm_debug = ["--debug"] if common.findtext("DebugInformation") == "1" else []
                run([
                    toolchain / "armasm.exe",
                    *asm_debug,
                    "--cpu", "Cortex-M7.fp.sp",
                    "--apcs=interwork",
                    "--pd", "__MICROLIB SETA 1",
                    "-o", obj,
                    source,
                ])

        scatter = (project_dir / target.findtext("./TargetOption/TargetArmAds/LDads/ScatterFile")).resolve()
        axf = output / (name + ".axf")
        response = output / (name + ".lnp")
        map_path = listings / (name + ".map")
        arguments = [
            "--cpu", "Cortex-M7.fp.sp",
            *objects,
            "--library_type=microlib",
            "--strict",
            "--scatter", scatter,
            "--summary_stderr",
            "--info", "summarysizes",
            "--map",
            "--callgraph",
            "--load_addr_map_info",
            "--xref",
            "--symbols",
            "--info", "sizes,totals,unused,veneers",
            "--list", map_path,
            "-o", axf,
        ]
        response.write_text("\n".join('"' + str(arg) + '"' for arg in arguments), encoding="utf-8")
        run([toolchain / "armlink.exe", "--via", response])
        if args.profile in ("read-only", "lmpc-shadow"):
            check_passive_image(map_path, args.profile)
        run([toolchain / "fromelf.exe", "--i32combined", "--output", output / (name + ".hex"), axf])

    print(f"PASS: rebuilt {len(units)} source files; firmware: {output / (name + '.hex')}")


if __name__ == "__main__":
    main()
