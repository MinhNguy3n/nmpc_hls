from __future__ import annotations

from dataclasses import dataclass
from hashlib import sha256
import json
from pathlib import Path
import time
from typing import Any
from pynq import Overlay

import numpy as np


DESIGN_REVISION = 4
NX = 12
NU = 4
HORIZON = 25
# Problem shape of overlays whose manifest has no "model" entry: every overlay before the PX4CL one (2026-12-04)
# is the 12-state quadrotor solver with n_U = 4. The PX4CL overlay (X500 HIL) has n_U = 3. NX and HORIZON are fixed
# by this block design: the address constants of current_mem's regions were laid out for 12 states x 25 steps.
DEFAULT_MODEL = {"nx": NX, "nu": NU, "horizon": HORIZON}
MAX_NU = 4
# PSO size of overlays whose manifest predates the "solver" entry (fix6 and earlier).
DEFAULT_SOLVER = {"particles": 10, "iterations": 100}
# Largest PSO size this block design's local BRAM layout holds: in pso_mem the per-iteration fitness
# history (offset 0) must end before find_local (0x200), and each 8 KiB x/y/v_mem holds
# particles x HORIZON x n_U words. The output buffer is allocated for MAX_ITERATIONS, so it is never
# smaller than what a bitstream of this design writes, whatever its manifest says.
MAX_ITERATIONS = 0x200 // 4


def max_particles(nu: int = NU) -> int:
    return 8192 // (HORIZON * nu * 4)


MAX_PARTICLES = max_particles(NU)
FRACTIONAL_BITS = 15
FIXED_SCALE = 1 << FRACTIONAL_BITS

DDR_LOW_LIMIT = 0x80000000

# Written after a successful download=True and required by download=False. /run is cleared on
# every reboot, so the marker never outlives the bitstream it describes.
LOADED_MARKER = Path("/run/nmpc_overlay_loaded.json")
BOOT_ID = Path("/proc/sys/kernel/random/boot_id")

AP_CTRL = 0x00
AP_RETURN = 0x10
AP_DEBUG_STATE = 0x18
FSM_INSTANCE = "pso_fsm_1"
FSM_PHASES = {
    0: "copy_inputs",
    1: "start_initialize",
    2: "wait_initialize",
    3: "start_evaluate",
    4: "wait_evaluate",
    5: "start_detect_minimum",
    6: "wait_detect_minimum",
    7: "start_update",
    8: "wait_update",
    9: "write_outputs",
    10: "complete",
}
ARGUMENT_REGISTERS = {
    "u_curr": 0x10,
    "x_curr": 0x18,
    "xref": 0x20,
    "last_best": 0x28,
    "new_best": 0x30,
    "bestfitness": 0x38,
}


def encode_fixed(values: Any) -> np.ndarray:
    scaled = np.ceil(np.asarray(values, dtype=np.float64) * FIXED_SCALE)
    clipped = np.clip(scaled, -0x7FFFFFFF, 0x7FFFFFFF)
    return clipped.astype(np.int32)


def decode_fixed(values: Any) -> np.ndarray:
    return np.asarray(values, dtype=np.int32).astype(np.float64) / FIXED_SCALE


@dataclass(frozen=True)
class NmpcResult:
    control_sequence: np.ndarray
    best_fitness: np.ndarray
    iterations: int
    elapsed_seconds: float


class NmpcOverlay:
    def __init__(self, overlay_dir: str | Path, download: bool = True) -> None:
        try:
            from pynq import MMIO, Overlay, allocate
        except ImportError as error:
            raise RuntimeError(
                "NmpcOverlay must run in the Kria PYNQ Python environment"
            ) from error

        overlay_path = Path(overlay_dir).expanduser().resolve()
        print("Overlay path: " + str(overlay_path))
        manifest = self._verify_manifest(overlay_path)
        model = self._model_shape(manifest)   # validated before programming or allocating anything
        solver = self._solver_size(manifest, model["nu"])
        bitstream = overlay_path / "design_nmpc_solver.bit"
        hwh = overlay_path / "design_nmpc_solver.hwh"

        print("Bitstream: " + str(bitstream))
        print("HWH: "+ str(hwh))
        if not bitstream.is_file() or not hwh.is_file():
            raise FileNotFoundError(
                "Expected design_nmpc_solver.bit and design_nmpc_solver.hwh in "
                f"{overlay_path}"
            )

        bitstream_sha256 = sha256(bitstream.read_bytes()).hexdigest()
        if download:
            LOADED_MARKER.unlink(missing_ok=True)  # until this download succeeds
        else:
            self._check_loaded(bitstream, bitstream_sha256)

        self.overlay = Overlay(str(bitstream), download=download)
        self.register_map = manifest["platform"][FSM_INSTANCE]
        self.solver = solver
        self.model = model
        self.nx, self.nu, self.horizon = model["nx"], model["nu"], model["horizon"]
        control_map = self.register_map["s_axi_control"]
        argument_map = self.register_map["s_axi_control_r"]
        self.control = MMIO(control_map["base"], control_map["range"])
        self.arguments = MMIO(argument_map["base"], argument_map["range"])
        self._buffers = {
            "u_curr": allocate(shape=(self.nu,), dtype=np.int32),
            "x_curr": allocate(shape=(self.nx,), dtype=np.int32),
            "xref": allocate(shape=(self.horizon, self.nx), dtype=np.int32),
            "last_best": allocate(shape=(self.horizon, self.nu), dtype=np.int32),
            "new_best": allocate(shape=(self.horizon, self.nu), dtype=np.int32),
            "bestfitness": allocate(shape=(MAX_ITERATIONS,), dtype=np.int32),
        }
        self._closed = False
        self._configure_arguments()
        if download:
            LOADED_MARKER.write_text(json.dumps({
                "bitstream": str(bitstream),
                "bitstream_sha256": bitstream_sha256,
                "boot_id": BOOT_ID.read_text().strip(),
                "programmed_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            }, indent=1) + "\n")

    @staticmethod
    def _check_loaded(bitstream: Path, bitstream_sha256: str) -> None:
        """Refuse download=False unless this bitstream was programmed in this boot.

        Accessing the solver's registers while the PL holds no design, or another one, gets no
        AXI response: the CPU stalls and the whole board freezes (no network, no serial).
        """
        try:
            marker = json.loads(LOADED_MARKER.read_text())
        except (FileNotFoundError, json.JSONDecodeError):
            marker = {}
        if marker.get("boot_id") == BOOT_ID.read_text().strip() and marker.get(
            "bitstream_sha256"
        ) == bitstream_sha256:
            return
        loaded = marker.get("bitstream", "nothing recorded")
        raise RuntimeError(
            f"The PL is not known to hold {bitstream.name} (sha256 {bitstream_sha256[:12]}) in "
            f"this boot ({LOADED_MARKER}: {loaded}). Touching its registers now could freeze the "
            "board. Program it first: sudo bash ~/nmpc_fsmfix/step_prep.sh, or use download=True."
        )

    @staticmethod
    def _model_shape(manifest: dict[str, Any]) -> dict[str, int]:
        """Problem shape from the manifest's "model" entry (DEFAULT_MODEL if absent), checked against the design."""
        model = {**DEFAULT_MODEL, **manifest.get("model", {})}
        limits = {"nx": (NX, NX), "horizon": (HORIZON, HORIZON), "nu": (1, MAX_NU)}
        for name, (low, high) in limits.items():
            value = model.get(name)
            if type(value) is not int or not low <= value <= high:
                raise RuntimeError(
                    f"Overlay manifest model.{name} = {value!r} is not an integer in [{low}, {high}], "
                    "the shapes this block design's memory layout holds. Repackage the XSA."
                )
        return {name: model[name] for name in limits}

    @staticmethod
    def _solver_size(manifest: dict[str, Any], nu: int = NU) -> dict[str, int]:
        """PSO size from the manifest (DEFAULT_SOLVER if absent), checked against this design's limits."""
        solver = {**DEFAULT_SOLVER, **manifest.get("solver", {})}
        limits = {"particles": (2, max_particles(nu)), "iterations": (1, MAX_ITERATIONS)}
        for name, (low, high) in limits.items():
            value = solver.get(name)
            if type(value) is not int or not low <= value <= high:
                raise RuntimeError(
                    f"Overlay manifest solver.{name} = {value!r} is not an integer in [{low}, {high}], "
                    "the range this block design's local memories hold. Repackage the XSA."
                )
        return {name: solver[name] for name in limits}

    @staticmethod
    def _verify_manifest(overlay_path: Path) -> dict[str, Any]:
        manifest_path = overlay_path / "manifest.json"
        if not manifest_path.is_file():
            raise RuntimeError(
                "Overlay manifest is missing. Package the current XSA with "
                "package_overlay.py before loading the overlay."
            )
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        revision = int(manifest.get("design_revision", 0))
        if revision != DESIGN_REVISION:
            raise RuntimeError(
                f"Overlay design revision {revision} does not match required "
                f"revision {DESIGN_REVISION}"
            )
        try:
            register_map = manifest["platform"][FSM_INSTANCE]
            for interface in ("s_axi_control", "s_axi_control_r"):
                aperture = register_map[interface]
                if int(aperture["base"]) < 0 or int(aperture["range"]) <= 0:
                    raise ValueError(interface)
        except (KeyError, TypeError, ValueError) as error:
            raise RuntimeError(
                "Overlay manifest does not contain a valid pso_fsm_1 register map. "
                "Repackage the XSA with package_overlay.py."
            ) from error
        return manifest

    def _configure_arguments(self) -> None:
        for name, register_offset in ARGUMENT_REGISTERS.items():
            physical_address = int(self._buffers[name].physical_address)
            if not 0 <= physical_address < DDR_LOW_LIMIT:
                self.close()
                raise RuntimeError(
                    f"Buffer {name} was allocated at 0x{physical_address:x}; "
                    "the 32-bit HP0 mapping only permits DDR below 0x80000000"
                )
            self.arguments.write(register_offset, physical_address)

    @staticmethod
    def _require_shape(name: str, values: Any, shape: tuple[int, ...]) -> np.ndarray:
        array = np.asarray(values, dtype=np.float64)
        if array.shape != shape:
            raise ValueError(f"{name} must have shape {shape}, got {array.shape}")
        if not np.all(np.isfinite(array)):
            raise ValueError(f"{name} contains non-finite values")
        return array

    def solve(
        self,
        curr_state: Any,
        xref: Any,
        u_curr: Any | None = None,
        last_best: Any | None = None,
        timeout_seconds: float = 120.0,
    ) -> NmpcResult:
        if self._closed:
            raise RuntimeError("Overlay driver is closed")
        if timeout_seconds <= 0:
            raise ValueError("timeout_seconds must be positive")

        nx, nu, horizon = self.nx, self.nu, self.horizon
        state = self._require_shape("curr_state", curr_state, (nx,))
        reference = self._require_shape("xref", xref, (horizon, nx))
        current_control = self._require_shape(
            "u_curr", np.zeros(nu) if u_curr is None else u_curr, (nu,)
        )
        warm_start = self._require_shape(
            "last_best",
            np.zeros((horizon, nu)) if last_best is None else last_best,
            (horizon, nu),
        )

        # The argument registers are rewritten every solve: another process that creates an NmpcOverlay on the same
        # PL (e.g. a second server that then fails and exits) overwrites them with its own, later freed, buffer
        # addresses; the PL would then read and write those, and this driver would return its own pre-fill
        # (X500 HIL H2, 2026-12-05: all-zero plans after a second px4cl_server instance failed at bind).
        self._configure_arguments()
        self._buffers["u_curr"][:] = encode_fixed(current_control)
        self._buffers["x_curr"][:] = encode_fixed(state)
        self._buffers["xref"][:] = encode_fixed(reference)
        self._buffers["last_best"][:] = encode_fixed(warm_start)
        self._buffers["new_best"].fill(0)
        self._buffers["bestfitness"].fill(0)
        for buffer in self._buffers.values():
            buffer.flush()

        self.control.read(AP_CTRL)
        started_at = time.monotonic()
        deadline = started_at + timeout_seconds
        self.control.write(AP_CTRL, 0x01)
        while True:
            status = self.control.read(AP_CTRL)
            if status & 0x02:
                break
            if time.monotonic() >= deadline:
                raise TimeoutError(
                    f"NMPC solver did not complete within {timeout_seconds:.3f} s; "
                    f"last AP_CTRL=0x{status:08x}"
                )
            time.sleep(0.0001)

        elapsed = time.monotonic() - started_at
        self._buffers["new_best"].invalidate()
        self._buffers["bestfitness"].invalidate()
        iterations = int(self.control.read(AP_RETURN))
        if iterations != self.solver["iterations"]:
            raise RuntimeError(
                f"The solver ran {iterations} iterations but the overlay manifest says "
                f"{self.solver['iterations']}: the manifest does not describe this bitstream."
            )
        return NmpcResult(
            control_sequence=decode_fixed(self._buffers["new_best"]).copy(),
            best_fitness=decode_fixed(self._buffers["bestfitness"][:iterations]).copy(),
            iterations=iterations,
            elapsed_seconds=elapsed,
        )

    def runtime_status(self) -> dict[str, Any]:
        if self._closed:
            raise RuntimeError("Overlay driver is closed")
        fsm_state = self.control.read(AP_DEBUG_STATE)
        status = {
            "ap_ctrl": self.control.read(AP_CTRL),
            "ap_return": self.control.read(AP_RETURN),
            "fsm_state": fsm_state,
            "fsm_phase": FSM_PHASES.get(fsm_state, "unknown"),
            "argument_addresses": {
                name: self.arguments.read(offset)
                for name, offset in ARGUMENT_REGISTERS.items()
            },
        }
        return status

    def close(self) -> None:
        if self._closed:
            return
        for buffer in getattr(self, "_buffers", {}).values():
            buffer.freebuffer()
        self._closed = True

    def __enter__(self) -> "NmpcOverlay":
        return self

    def __exit__(self, *_: Any) -> None:
        self.close()
