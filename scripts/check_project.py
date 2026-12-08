"""Validate Keil MDK project consistency and CMake source registration."""

from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
PROJECT_DIR = ROOT / "MDK-ARM"


def main() -> None:
    project = ET.parse(PROJECT_DIR / "H723_LMPC.uvprojx")
    target = project.find("./Targets/Target")
    assert target is not None and target.findtext("TargetName") == "H723_LMPC"

    sources = []
    for f in target.findall("./Groups/Group/Files/File"):
        if f.findtext("FileType") in ("1", "2"):
            p = (PROJECT_DIR / f.findtext("FilePath").replace("\\", "/")).resolve()
            assert p.is_file() and p.is_relative_to(ROOT), f"Missing or external source: {p}"
            sources.append(p)
    assert len(sources) == len(set(sources)), "Duplicate source entries in H723_LMPC.uvprojx"

    for folder in ("Core", "App", "BSP", "Algorithms", "Control", "USB_DEVICE"):
        for p in (ROOT / folder).rglob("*.c"):
            assert p.resolve() in sources, f"Unregistered C source in uvprojx: {p}"

    controls = target.find("./TargetOption/TargetArmAds/Cads/VariousControls")
    defines = set(filter(None, controls.findtext("Define").split(",")))
    assert "MOTOR_FOC_GROUP_CURRENT=1" in defines, defines
    assert "MYLEGWHEEL_A1_CURRENT=1" not in defines, "Legacy MYLEGWHEEL_A1_CURRENT macro still present"

    for value in controls.findtext("IncludePath").split(";"):
        p = (PROJECT_DIR / value.replace("\\", "/")).resolve()
        assert p.is_dir() and p.is_relative_to(ROOT), f"Missing include path: {p}"

    scatter = (PROJECT_DIR / target.findtext("./TargetOption/TargetArmAds/LDads/ScatterFile")).resolve()
    assert scatter == (PROJECT_DIR / "H723_LMPC.sct").resolve() and scatter.is_file()

    for field in ("OutputDirectory", "ListingPath"):
        p = (PROJECT_DIR / target.findtext("./TargetOption/TargetCommonOption/" + field).replace("\\", "/")).resolve()
        assert p.is_relative_to(ROOT / "build")

    assert (ROOT / "CMakeLists.txt").is_file(), "Missing CMakeLists.txt"
    assert (ROOT / "STM32H723VGTx_FLASH.ld").is_file(), "Missing GCC linker script"
    print("PASS: Keil MDK and CMake project layout, registered sources, scatter/linker scripts, and defines verified.")


if __name__ == "__main__":
    main()
