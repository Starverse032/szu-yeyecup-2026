"""Build the STM32F103xB P1300/1000 target with Arm Compiler 6.7. No device access."""
import argparse
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parent
NAME = "Motor_Test_v333_sprint"
HEX_SHA = "4af5de70367fdba4a82d816b8856a093bba42b2533725e6549e37a860bd2b4bf"
DEFINES = (
    "STM32F103xB", "V31_BOARD_CHAR=0", "V31_TIER=1", "V331_PATH=0",
    "V332_MODE=1", "V332_MM=72", "V333_B1=2", "V333_B3=0",
    "V322_OPTICAL=1", "V32_PROFILE=1",
    "V32_PWM_MAX=1000", "V321_FAST=0",
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project", type=Path, required=True,
                        help="External STM32CubeF1 project (see README)")
    parser.add_argument("--bin", type=Path, help="Arm Compiler bin directory (default: PATH)")
    parser.add_argument("--out", type=Path, required=True, help="New output directory")
    parser.add_argument("--verify", action="store_true", help="Require the reference HEX SHA-256")
    args = parser.parse_args()
    project = args.project.resolve()
    cmsis = project / "Drivers/CMSIS"
    includes = [cmsis / "Include", cmsis / "Device/ST/STM32F1xx/Include"]
    system = project / "Core/Src/system_stm32f1xx.c"
    startup = project / "MDK-ARM/startup_stm32f103xb.s"
    for path in [includes[0] / "core_cm3.h", includes[1] / "stm32f1xx.h", system, startup]:
        if not path.is_file():
            parser.error(f"Missing dependency: {path}")
    search = str(args.bin.resolve()) if args.bin else os.environ.get("PATH", "")
    tools = {}
    for name in ("armclang", "armasm", "armlink", "fromelf"):
        exe = shutil.which(name, path=search)
        if not exe:
            parser.error(f"Cannot find {name}; specify --bin")
        tools[name] = str(Path(exe).resolve())
    out = args.out.resolve()
    if out.exists():
        parser.error("Choose a new output directory")
    # Keep the old toolchain away from non-ASCII checkout paths.
    with tempfile.TemporaryDirectory(prefix="v333_") as temp:
        work = Path(temp)
        for folder in ("board", "control"):
            shutil.copytree(ROOT / folder, work / folder)
        shutil.copyfile(ROOT / "guard_18k.sct", work / "guard_18k.sct")

        def run(tool, *flags):
            subprocess.run([tools[tool], *flags], cwd=work, check=True)

        for source in (Path("board/board_main.c"), Path("control/v31_control.c"), system):
            run("armclang", "--target=arm-arm-none-eabi", "-mcpu=cortex-m3", "-mthumb",
                "-std=c99", "-Oz", "-fno-inline-functions", "-g", "-Wall", "-Wextra",
                "-Werror", "-ffunction-sections", "-fdata-sections",
                *["-D" + flag for flag in DEFINES], "-Icontrol", "-Iboard",
                *["-I" + str(path) for path in includes], "-c", source, "-o", source.stem + ".o")
        run("armasm", "--cpu=Cortex-M3", "--pd", "__MICROLIB SETA 1", "--debug",
            startup, "-o", "startup.o")
        run("armlink", "--cpu=Cortex-M3", "--library_type=microlib", "--keep=startup.o(HEAP)",
            "--scatter=guard_18k.sct", "--strict", "--map", "--xref", "--symbols",
            "--info=summarysizes", "--list=" + NAME + ".map", "-o", NAME + ".axf",
            "startup.o", "board_main.o", "v31_control.o", "system_stm32f1xx.o")
        run("fromelf", "--i32combined", "--output=" + NAME + ".hex", NAME + ".axf")
        out.mkdir(parents=True, exist_ok=False)
        for ext in (".hex", ".map", ".axf"):
            shutil.copyfile(work / (NAME + ext), out / (NAME + ext))
    digest = hashlib.sha256((out / (NAME + ".hex")).read_bytes()).hexdigest()
    print(f"{NAME}.hex SHA-256: {digest}")
    if digest == HEX_SHA:
        print("Reference HEX matched.")
    elif args.verify:
        raise SystemExit("Reference HEX mismatch.")
    else:
        print("Different from reference HEX.")


if __name__ == "__main__":
    main()
