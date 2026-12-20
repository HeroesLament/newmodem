"""Run both endpoints as a static Linux init on Apple Silicon with QEMU/HVF."""
from pathlib import Path
import os
import shutil
import subprocess
import sys
import tempfile
import threading

if len(sys.argv) not in (2, 3) or sys.argv[2:] not in ([], ["--air"]):
    sys.exit("usage: python3 qemu.py PATH_TO_ARM64_LINUX_IMAGE [--air]")
air = len(sys.argv) == 3
kernel = Path(sys.argv[1]).resolve(strict=True)
root = Path(__file__).resolve().parent
target = "aarch64-unknown-linux-musl"
build = root / "target" / "vm"
subprocess.run(
    ["cargo", "build", "--locked", "--target", target, "--target-dir", build]
    + (["--example", "air_check", "--features", "nrwave/small-blocks"] if air else []),
    cwd=root, check=True,
    env=dict(os.environ, CARGO_TARGET_AARCH64_UNKNOWN_LINUX_MUSL_LINKER="rust-lld"),
)

with tempfile.TemporaryDirectory() as tmp:
    binary = "examples/air_check" if air else "iron5g-interop"
    shutil.copy(build / target / "debug" / binary, Path(tmp) / "init")
    archive = Path(tmp) / "initramfs"
    with archive.open("wb") as out:
        subprocess.run(["cpio", "-o", "-H", "newc"], input=b"init\n",
                       stdout=out, cwd=tmp, check=True)
    cmd = [
        "qemu-system-aarch64", "-accel", "hvf", "-cpu", "host",
        "-machine", "virt", "-m", "512M", "-nographic", "-nodefaults",
        "-serial", "stdio", "-no-reboot", "-kernel", kernel, "-initrd", archive,
        "-append", "console=ttyAMA0 panic=-1 quiet",
    ]
    with subprocess.Popen(cmd, stdout=subprocess.PIPE, text=True) as vm:
        timer = threading.Timer(90, vm.kill)
        timer.start()
        try:
            for line in vm.stdout:
                print(line, end="", flush=True)
                if line.startswith("PASS Iron5G UE:"):
                    break
            else:
                sys.exit("guest exited or timed out without a passing result")
        finally:
            timer.cancel()
            vm.terminate()
