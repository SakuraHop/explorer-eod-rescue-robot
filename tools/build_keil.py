"""Rebuild the STM32F407VE target from a clean copy under Windows TEMP."""
from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import tempfile
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PROJECT = Path("project/MDK(V5)/Project.uvprojx")
OUTPUT = ROOT / ".audit" / "keil"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    default_uv4 = Path(os.environ.get("LOCALAPPDATA", "")) / "Keil_v5/UV4/UV4.exe"
    parser.add_argument("--uv4", type=Path, default=shutil.which("UV4.exe") or default_uv4)
    uv4 = parser.parse_args().uv4.resolve()
    if not uv4.is_file():
        parser.error(f"File not found: {uv4}. Specify --uv4.")

    with tempfile.TemporaryDirectory(prefix="stm32-") as folder:
        work = Path(folder)
        # uVision can fail to open non-ANSI paths. Copy neither IDE state nor old artifacts.
        firmware = shutil.copytree(
            ROOT / "firmware" / "stm32f407", work / "stm32f407",
            ignore=shutil.ignore_patterns("Objects", "Listings", "*.uvoptx", "*.uvguix.*"),
        )
        project = firmware / PROJECT
        log = work / "build.log"
        result = subprocess.run([uv4, "-r", project, "-j0", "-o", log], cwd=project.parent)
        if not log.is_file():
            raise SystemExit(f"Keil exited with {result.returncode} without a log. Check TEMP: {work.parent}")
        print(log.read_text(encoding="mbcs", errors="replace"))
        outputs = [project.parent / name for name in (
            "Objects/Project.axf", "Objects/Project.hex", "Listings/Project.map",
        )]
        if result.returncode not in (0, 1) or not all(p.is_file() and p.stat().st_size for p in outputs):
            raise SystemExit(f"Keil build failed (exit {result.returncode}). No outputs copied.")
        OUTPUT.mkdir(parents=True, exist_ok=True)
        for artifact in [*outputs, log]:
            shutil.copy2(artifact, OUTPUT)
        print(f"Build outputs: {OUTPUT.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
