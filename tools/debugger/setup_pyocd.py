"""Download and verify the pinned STM32H745 CMSIS pack for pyOCD."""

import hashlib
import shutil
import subprocess
import sys
import urllib.request
from pathlib import Path

PACK_VERSION = "4.1.3"
PACK_NAME = f"Keil.STM32H7xx_DFP.{PACK_VERSION}.pack"
PACK_URL = (
    f"https://github.com/Open-CMSIS-Pack/STM32H7xx_DFP/releases/download/v{PACK_VERSION}/"
    f"{PACK_NAME}"
)
PACK_SHA256 = "42a2358e0cb7344a9a54ee14c95eb17af20ccbe44bd2b0a08b24fefbfb67b8c8"
TARGET = "stm32h745zitx"

pack_path = Path(__file__).resolve().parents[2] / ".cache" / "packs" / PACK_NAME


def sha256(path: Path) -> str:
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


if not pack_path.is_file() or sha256(pack_path) != PACK_SHA256:
    pack_path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = pack_path.with_suffix(".pack.tmp")
    print(f"Downloading {PACK_NAME}...")
    try:
        with urllib.request.urlopen(PACK_URL, timeout=60) as response, tmp_path.open("wb") as out:
            shutil.copyfileobj(response, out)
        actual = sha256(tmp_path)
        if actual != PACK_SHA256:
            raise SystemExit(
                f"SHA-256 mismatch for {PACK_NAME}: expected {PACK_SHA256}, got {actual}"
            )
        tmp_path.replace(pack_path)
    finally:
        tmp_path.unlink(missing_ok=True)

result = subprocess.run(
    [
        sys.executable,
        "-m",
        "pyocd",
        "list",
        "--targets",
        "--no-config",
        "--pack",
        str(pack_path),
        "--name",
        TARGET,
    ],
    stdout=subprocess.PIPE,
    encoding="utf-8",
    errors="replace",
    check=True,
)
if TARGET not in result.stdout.lower():
    raise SystemExit(f"Target {TARGET} not found in {PACK_NAME}")

print(f"Ready: {PACK_NAME} ({TARGET})")
