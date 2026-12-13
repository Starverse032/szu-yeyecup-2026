"""Build a fresh MaixCAM app directory with the original RV64 compile flags."""
import argparse
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parent
APP = ROOT / "yeyecup_v326"
LIB = "libv310_vision.so"
FILES = ("app.info", "app.yaml", "config.json", "config_finish_false.json",
         "csv_log.py", "main.py", "protocol_v31.py", "tx_only.py", "v310_native.py")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--zig", default="zig", help="Zig 0.14.1 executable")
    parser.add_argument("--out", type=Path, default=ROOT / "build",
                        help="parent of a new yeyecup_v326 directory")
    args = parser.parse_args()
    exe = shutil.which(args.zig)
    if not exe:
        parser.error("Zig not found; pass --zig PATH")
    zig = Path(exe).resolve()
    inc = zig.parent / "lib" / "include"
    if not (inc / "stdint.h").is_file():
        parser.error("expected the standard Zig distribution with lib/include")
    out = args.out.resolve() / APP.name
    if out.exists():
        parser.error(f"{out} already exists; choose another --out")
    out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=out.parent) as tmp:
        env = dict(os.environ, SOURCE_DATE_EPOCH="0", TMP=tmp, TEMP=tmp, TMPDIR=tmp,
                   ZIG_LOCAL_CACHE_DIR=tmp, ZIG_GLOBAL_CACHE_DIR=tmp)
        version = subprocess.check_output([zig, "version"], env=env, text=True)
        if version.strip() != "0.14.1":
            parser.error("Zig 0.14.1 required")
        obj = Path(tmp) / "v326_rv64.o"
        package = Path(tmp) / APP.name
        package.mkdir()
        subprocess.run([
            zig, "-cc1", "-triple", "riscv64-unknown-linux-musl",
            "-target-feature", "+m", "-target-feature", "+a", "-target-feature", "+f",
            "-target-feature", "+d", "-target-feature", "+c", "-target-abi", "lp64d",
            "-mrelocation-model", "pic", "-pic-level", "2", "-fvisibility=hidden",
            "-std=c99", "-Wall", "-Wextra", "-Werror", "-O3", "-ffp-contract=off",
            "-ffreestanding", "-fno-builtin", "-DV250_FREESTANDING", "-isystem", inc,
            "-emit-obj", "v310_vision.c", "-o", obj,
        ], cwd=ROOT, env=env, check=True)
        subprocess.run([zig, "ld.lld", "-m", "elf64lriscv", "-shared", "--no-undefined",
                        "--strip-all", "-soname", LIB, "-o", package / LIB, obj],
                       cwd=ROOT, env=env, check=True)
        for name in FILES:
            shutil.copyfile(APP / name, package / name)
        package.rename(out)
    print(out)
    print(LIB, "SHA256", hashlib.sha256((out / LIB).read_bytes()).hexdigest())


if __name__ == "__main__":
    main()
