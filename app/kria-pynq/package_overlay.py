from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import zipfile


DESIGN_REVISION = 4
BITSTREAM_MEMBERS = (
    "design_nmpc_solver.bit"
)
HWH_MEMBERS = (
    "design_nmpc_solver.hwh",
    "design_nmpc_solver_axi_smc_0_0.hwh",
    "design_nmpc_solver_axi_smc_1_0.hwh",
    "design_nmpc_solver_smartconnect_0_0.hwh",
    "design_nmpc_solver_smartconnect_1_0.hwh",
    "design_nmpc_solver_smartconnect_2_0.hwh",
    "design_nmpc_solver_smartconnect_3_0.hwh",
    "design_nmpc_solver_smartconnect_4_0.hwh",
    "design_nmpc_solver_smartconnect_5_0.hwh",
)
BDA_MEMBERS = (
    "design_nmpc_solver.bda"
)
REQUIRED_HWH_TOKENS = (
    'FULLNAME="/nmpc_solver/pso_fsm_1"',
    "s_axi_control",
    "s_axi_control_r",
    "init_s_ap_done",
    "eval_s_ap_done",
    "detect_min_ap_done",
    "update_s_ap_done",
)


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def choose_member(
    names: list[str],
    suffix: str,
    preferred: tuple[str, ...],
    avoid_tokens: tuple[str, ...] = (),
) -> str:
    matches = list(dict.fromkeys(name for name in names if name.lower().endswith(suffix)))
    if not matches:
        raise RuntimeError(f"No {suffix} member found in XSA")

    def pick_best(candidates: list[str]) -> str:
        return sorted(candidates, key=lambda name: (len(Path(name).parts), len(name), name))[0]

    for preferred_name in preferred:
        preferred_matches = [name for name in matches if Path(name).name == preferred_name]
        if preferred_matches:
            return pick_best(preferred_matches)

    candidates = matches
    if avoid_tokens:
        filtered = [
            name
            for name in matches
            if not any(token in Path(name).name for token in avoid_tokens)
        ]
        if filtered:
            candidates = filtered

    top_level = [name for name in candidates if len(Path(name).parts) == 1]
    if top_level:
        return pick_best(top_level)

    return pick_best(candidates)


def pso_fsm_register_map(bda_data: bytes) -> dict[str, dict[str, int]]:
    bda = json.loads(bda_data)
    interfaces: dict[str, dict[str, int]] = {}
    for vertex in bda["graphjs"]["vertices"].values():
        if (
            vertex.get("TU") == "register"
            and vertex.get("SX") == "/nmpc_solver/pso_fsm_1"
            and vertex.get("SI") in {"s_axi_control", "s_axi_control_r"}
        ):
            interfaces[vertex["SI"]] = {
                "base": int(vertex["BA"], 0),
                "range": int(vertex["HA"], 0) - int(vertex["BA"], 0) + 1,
            }

    required_interfaces = {"s_axi_control", "s_axi_control_r"}
    if interfaces.keys() != required_interfaces:
        raise RuntimeError(
            "XSA BDA does not expose the required pso_fsm_1 control interfaces; "
            f"found={sorted(interfaces)}"
        )
    return interfaces


def package_overlay(xsa_path: Path, output_dir: Path, particles: int, iterations: int, nu: int = 4,
                    model_name: str | None = None) -> None:
    if not xsa_path.is_file():
        raise FileNotFoundError(xsa_path)
    # The local BRAM layout's limits, as enforced by nmpc_overlay (max_particles(nu), MAX_ITERATIONS, MAX_NU):
    # 25 x n_U words per particle in the 8 KiB x/y/v_mem, the fitness history below 0x200 in pso_mem; current_mem's
    # regions were laid out for 12 states, 25 steps and n_U <= 4.
    if not 1 <= nu <= 4:
        raise ValueError(f"n_U = {nu} does not fit this block design's memories (1..4)")
    if not 2 <= particles <= 8192 // (25 * nu * 4) or not 1 <= iterations <= 0x200 // 4:
        raise ValueError(f"PSO size {particles} x {iterations} does not fit this block design's memories")
    output_dir.mkdir(parents=True, exist_ok=True)

    with zipfile.ZipFile(xsa_path) as archive:
        names = archive.namelist()
        bit_member = choose_member(names, ".bit", BITSTREAM_MEMBERS)
        hwh_member = choose_member(
            names,
            ".hwh",
            HWH_MEMBERS,
#             avoid_tokens=("smartconnect", "axi_smc"),
        )
        bda_member = choose_member(names, ".bda", BDA_MEMBERS)
        hwh_data = archive.read(hwh_member)
        hwh_text = hwh_data.decode("utf-8", errors="replace")
        missing = [token for token in REQUIRED_HWH_TOKENS if token not in hwh_text]
        if missing:
            raise RuntimeError(
                "XSA does not contain the required NMPC runtime interfaces; "
                f"missing={missing}. Rebuild with "
                "hw/build_kv260_overlay.sh."
            )
        bda_data = archive.read(bda_member)
        bit_data = archive.read(bit_member)
        register_map = pso_fsm_register_map(bda_data)

        bit_path = output_dir / "design_nmpc_solver.bit"
        hwh_path = output_dir / "design_nmpc_solver.hwh"
        bda_path = output_dir / "design_nmpc_solver.bda"
        bit_path.write_bytes(bit_data)
        hwh_path.write_bytes(hwh_data)
        bda_path.write_bytes(bda_data)
    manifest = {
        "design_revision": DESIGN_REVISION,
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "source_xsa": str(xsa_path.resolve()),
        "platform": {
            "hwh_member": hwh_member,
            "bda_member": bda_member,
            "pso_fsm_1": register_map,
        },
        "solver": {"particles": particles, "iterations": iterations},
        **({} if nu == 4 and model_name is None else
           {"model": {"nx": 12, "nu": nu, "horizon": 25, **({"name": model_name} if model_name else {})}}),
        "files": {
            bit_path.name: {"sha256": sha256(bit_path)},
            hwh_path.name: {"sha256": sha256(hwh_path)},
            bda_path.name: {"sha256": sha256(bda_path)}
        },
    }
    (output_dir / "manifest.json").write_text(
        json.dumps(manifest, indent=2) + "\n", encoding="utf-8"
    )


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Extract and validate a PYNQ overlay from the KV260 XSA"
    )
    parser.add_argument("--xsa", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    # The XSA does not record the PSO size; state the _n_S/_maxiter the IPs were built with.
    parser.add_argument("--particles", required=True, type=int, help="config.hpp _n_S of the build")
    parser.add_argument("--iterations", required=True, type=int, help="config.hpp _maxiter of the build")
    # Only overlays that are not the 12-state, n_U = 4 quadrotor solver write a "model" entry (2026-12-04).
    parser.add_argument("--nu", type=int, default=4, help="config.hpp _n_U of the build (default 4)")
    parser.add_argument("--model-name", default=None, help="e.g. px4cl_x500_est_h0_W3 (written to the manifest)")
    arguments = parser.parse_args()
    package_overlay(arguments.xsa, arguments.output, arguments.particles, arguments.iterations, arguments.nu,
                    arguments.model_name)


if __name__ == "__main__":
    main()
