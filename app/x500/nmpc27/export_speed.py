#!/usr/bin/env python3
"""NMPC 2027, exploratory step after the H1 verdict (deviations log 2026-12-27): the node's SQP-B RTI solver with
HPIPM's SPEED mode, generated into c_generated_speed/ (the BALANCE code in c_generated/ is untouched).

The folder is a drop-in NMPC27_GEN_DIR for app/x500/cpp/CMakeLists.txt: px4cl_B_rti is regenerated with
hpipm_mode = "SPEED" (same name, OCP, codegen weights and options as export_node(), so the backend compiles
unchanged); px4cl_A_rti, px4cl_B_conv and nmpc27_gen.hpp are copied from c_generated/ (CMake needs all three;
only B rti is used). After generating, the B rti C files are diffed against c_generated/: the only expected
difference is the qp_hpipm_mode line.

    $ACADOS_PY app/x500/nmpc27/export_speed.py
"""

from __future__ import annotations

import difflib
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ocp_px4cl as O  # noqa: E402

SPEED_DIR = HERE / "c_generated_speed"


def main() -> int:
    from acados_template import AcadosOcpSolver

    name = O.node_name("B", "rti")
    SPEED_DIR.mkdir(exist_ok=True)
    for other in (O.node_name("A", "rti"), O.node_name("B", "conv")):
        if (SPEED_DIR / other).exists():
            shutil.rmtree(SPEED_DIR / other)
        shutil.copytree(O.GEN_DIR / other, SPEED_DIR / other)
    shutil.copy2(O.GEN_DIR / "nmpc27_gen.hpp", SPEED_DIR / "nmpc27_gen.hpp")
    ocp = O.build_ocp("B", "rti", O.NODE_CODEGEN_WEIGHTS, name=name)
    assert ocp.solver_options.hpipm_mode == "BALANCE"
    ocp.solver_options.hpipm_mode = "SPEED"
    ocp.code_export_directory = str(SPEED_DIR / name)
    AcadosOcpSolver(ocp, json_file=f"{name}.json", build=True, generate=True, verbose=False)
    # the generated C must differ from the BALANCE code only in the HPIPM mode
    diffs = []
    for f in sorted((O.GEN_DIR / name).rglob("*.[ch]")):
        g = SPEED_DIR / name / f.relative_to(O.GEN_DIR / name)
        if not g.exists():
            diffs.append(f"missing in SPEED: {g}")
            continue
        d = [ln for ln in difflib.unified_diff(f.read_text().splitlines(), g.read_text().splitlines(), lineterm="", n=0)
             if ln[:1] in "+-" and not ln.startswith(("+++", "---"))]
        if d:
            diffs.append(f"{f.relative_to(O.GEN_DIR)}: " + " | ".join(d))
    extra = [g for g in (SPEED_DIR / name).rglob("*.[ch]") if not (O.GEN_DIR / name / g.relative_to(SPEED_DIR / name)).exists()]
    print("\n".join(diffs) if diffs else "no differences")
    if extra:
        print("only in SPEED:", [str(g) for g in extra])
    ok = len(diffs) == 1 and not extra and '"qp_hpipm_mode", "SPEED"' in diffs[0] and '"BALANCE"' in diffs[0]
    print("OK: only the HPIPM mode differs" if ok else "UNEXPECTED DIFFERENCES (above)")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
