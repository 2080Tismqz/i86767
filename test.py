# SPDX-License-Identifier: AGPL-3.0-only
"""Run the i86767 regression with Icarus Verilog."""
from pathlib import Path
from shutil import which
from subprocess import PIPE, run
from tempfile import TemporaryDirectory

root = Path(__file__).resolve().parent
if not all(which(tool) for tool in ("iverilog", "vvp")):
    raise SystemExit("Install Icarus Verilog (iverilog and vvp) first.")

files = sorted(root.glob("rtl/*.v")) + sorted(root.glob("sim/*.v"))
with TemporaryDirectory() as tmp:
    for top in ("tb_i86767", "spi20", "spi24", "spi32"):
        image = Path(tmp) / top
        run(["iverilog", "-g2012", "-I", root / "rtl", "-s", top,
             "-o", image, *files], check=True, timeout=120)
        result = run(["vvp", image], stdout=PIPE, text=True, timeout=120)
        print(result.stdout, end="")
        if result.returncode or " TESTS PASSED ===" not in result.stdout or "[FAIL]" in result.stdout:
            raise SystemExit(f"{top} failed")
