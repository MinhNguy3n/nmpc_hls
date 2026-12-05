"""Host-side tests for NmpcOverlay's manifest PSO size and overlay-load guard, with a stubbed pynq.

Run on any PC: python3 -m pytest app/kria-pynq/test_nmpc_overlay.py -q
"""
from __future__ import annotations

import importlib.machinery
import json
import sys
import types

import numpy as np
import pytest


class FakeHardware:
    """Stands in for the PL: on ap_start it writes `iterations` fitness words to the output buffer."""

    def __init__(self) -> None:
        self.iterations = 100
        self.register_accesses = 0
        self.allocations = 0
        self.buffers: list[FakeBuffer] = []


HW = FakeHardware()


class FakeBuffer(np.ndarray):
    physical_address = 0

    def flush(self) -> None:
        pass

    def invalidate(self) -> None:
        pass

    def freebuffer(self) -> None:
        pass


def fake_allocate(shape, dtype):
    HW.allocations += 1
    buffer = np.zeros(shape, dtype).view(FakeBuffer)
    buffer.physical_address = 0x10000000 + 0x1000 * len(HW.buffers)
    HW.buffers.append(buffer)
    return buffer


REGS: dict[int, int] = {}       # the PL's registers, shared by every MMIO object (as on the board)


class FakeMMIO:
    def __init__(self, base: int, length: int) -> None:
        self.base = base

    def write(self, offset: int, value: int) -> None:
        HW.register_accesses += 1
        REGS[self.base + offset] = value
        if offset == 0x00 and value == 0x01:  # ap_start: the "hardware" writes its fitness history
            fitness = HW.buffers[-1]
            if HW.iterations > len(fitness):
                raise AssertionError(f"hardware wrote {HW.iterations} words into a {len(fitness)}-word buffer")
            fitness[: HW.iterations] = np.arange(HW.iterations, 0, -1) << 15

    def read(self, offset: int) -> int:
        HW.register_accesses += 1
        return {0x00: 0x06, 0x10: HW.iterations}.get(offset, 0)


@pytest.fixture()
def nmpc(monkeypatch, tmp_path):
    pynq = types.ModuleType("pynq")
    pynq.__spec__ = importlib.machinery.ModuleSpec("pynq", None)
    pynq.Overlay = lambda path, download=True: types.SimpleNamespace(ip_dict={})
    pynq.MMIO = FakeMMIO
    pynq.allocate = fake_allocate
    monkeypatch.setitem(sys.modules, "pynq", pynq)
    sys.modules.pop("nmpc_overlay", None)
    import nmpc_overlay

    boot_id = tmp_path / "boot_id"
    boot_id.write_text("boot-A\n")
    monkeypatch.setattr(nmpc_overlay, "LOADED_MARKER", tmp_path / "marker.json")
    monkeypatch.setattr(nmpc_overlay, "BOOT_ID", boot_id)
    global HW
    HW = FakeHardware()
    yield nmpc_overlay
    sys.modules.pop("nmpc_overlay", None)


def make_overlay(tmp_path, solver=None, name="overlay", model=None):
    overlay = tmp_path / name
    overlay.mkdir()
    (overlay / "design_nmpc_solver.bit").write_bytes(b"bitstream " + name.encode())
    (overlay / "design_nmpc_solver.hwh").write_text("<hwh/>")
    manifest = {
        "design_revision": 4,
        "platform": {"pso_fsm_1": {
            "s_axi_control": {"base": 0xA0000000, "range": 0x10000},
            "s_axi_control_r": {"base": 0xA0010000, "range": 0x10000},
        }},
    }
    if solver is not None:
        manifest["solver"] = solver
    if model is not None:
        manifest["model"] = model
    (overlay / "manifest.json").write_text(json.dumps(manifest))
    return overlay


def solve(overlay):
    return overlay.solve(np.array([7.0, 10.0] + [0.0] * 10), np.zeros((25, 12)))


def test_manifest_without_solver_is_fix6_size(nmpc, tmp_path):
    overlay = nmpc.NmpcOverlay(make_overlay(tmp_path), download=True)
    assert overlay.solver == {"particles": 10, "iterations": 100}
    HW.iterations = 100
    assert len(solve(overlay).best_fitness) == 100


def test_matching_manifest_returns_the_written_iterations(nmpc, tmp_path):
    overlay = nmpc.NmpcOverlay(make_overlay(tmp_path, {"particles": 3, "iterations": 24}), download=True)
    HW.iterations = 24
    result = solve(overlay)
    assert result.iterations == 24 and len(result.best_fitness) == 24
    assert result.best_fitness[-1] == 1.0  # last word written, not an unwritten zero


def test_understated_manifest_cannot_undersize_the_output_buffer(nmpc, tmp_path):
    # The manifest claims 24 iterations but the bitstream runs 100: the buffer must still hold all
    # 100 words (FakeMMIO fails on an overrun), and solve() must reject the mismatch.
    overlay = nmpc.NmpcOverlay(make_overlay(tmp_path, {"particles": 3, "iterations": 24}), download=True)
    HW.iterations = 100
    with pytest.raises(RuntimeError, match="ran 100 iterations but the overlay manifest says 24"):
        solve(overlay)


def test_overstated_manifest_is_rejected(nmpc, tmp_path):
    overlay = nmpc.NmpcOverlay(make_overlay(tmp_path, {"particles": 3, "iterations": 100}), download=True)
    HW.iterations = 24
    with pytest.raises(RuntimeError, match="ran 24 iterations but the overlay manifest says 100"):
        solve(overlay)


@pytest.mark.parametrize("solver", [
    {"particles": 3, "iterations": 0},
    {"particles": 3, "iterations": 129},
    {"particles": 1, "iterations": 24},
    {"particles": 21, "iterations": 24},
    {"particles": 3, "iterations": "24"},
    {"particles": 3.0, "iterations": 24},
])
def test_invalid_solver_metadata_is_rejected_before_any_hardware_access(nmpc, tmp_path, solver):
    with pytest.raises(RuntimeError, match="not an integer in"):
        nmpc.NmpcOverlay(make_overlay(tmp_path, solver), download=True)
    assert HW.allocations == 0 and HW.register_accesses == 0


def test_download_false_requires_a_marker_from_this_boot_and_bitstream(nmpc, tmp_path):
    overlay_dir = make_overlay(tmp_path, {"particles": 3, "iterations": 24})
    with pytest.raises(RuntimeError, match="not known to hold"):
        nmpc.NmpcOverlay(overlay_dir, download=False)
    assert HW.register_accesses == 0

    nmpc.NmpcOverlay(overlay_dir, download=True)  # programs and writes the marker
    nmpc.NmpcOverlay(overlay_dir, download=False)

    other = make_overlay(tmp_path, {"particles": 3, "iterations": 24}, name="other")
    accesses = HW.register_accesses
    with pytest.raises(RuntimeError, match="not known to hold"):
        nmpc.NmpcOverlay(other, download=False)  # a different bitstream is loaded
    nmpc.BOOT_ID.write_text("boot-B\n")
    with pytest.raises(RuntimeError, match="not known to hold"):
        nmpc.NmpcOverlay(overlay_dir, download=False)  # the marker is from another boot
    assert HW.register_accesses == accesses


# ---- problem shape from the manifest (n_U = 3 PX4CL overlay, X500 HIL H1, 2026-12-04) ----

def test_overlay_without_model_entry_keeps_the_12_state_shapes(nmpc, tmp_path):
    overlay = nmpc.NmpcOverlay(make_overlay(tmp_path, {"particles": 3, "iterations": 24}), download=True)
    assert overlay.model == {"nx": 12, "nu": 4, "horizon": 25}
    assert overlay._buffers["u_curr"].shape == (4,) and overlay._buffers["last_best"].shape == (25, 4)
    HW.iterations = 24
    assert solve(overlay).control_sequence.shape == (25, 4)
    with pytest.raises(ValueError, match=r"last_best must have shape \(25, 4\)"):
        overlay.solve(np.zeros(12), np.zeros((25, 12)), last_best=np.zeros((25, 3)))


def test_px4cl_manifest_sets_n_u_3_buffers_and_input_shapes(nmpc, tmp_path):
    model = {"nx": 12, "nu": 3, "horizon": 25, "name": "px4cl_x500_est_h0_W3"}
    overlay = nmpc.NmpcOverlay(make_overlay(tmp_path, {"particles": 10, "iterations": 40}, model=model), download=True)
    assert overlay.nu == 3 and overlay.model == {"nx": 12, "nu": 3, "horizon": 25}
    assert overlay._buffers["u_curr"].shape == (3,)
    assert overlay._buffers["last_best"].shape == overlay._buffers["new_best"].shape == (25, 3)
    HW.iterations = 40
    r = overlay.solve(np.zeros(12), np.zeros((25, 12)), u_curr=np.ones(3), last_best=np.ones((25, 3)))
    assert r.control_sequence.shape == (25, 3) and r.iterations == 40
    np.testing.assert_array_equal(nmpc.decode_fixed(overlay._buffers["last_best"]), np.ones((25, 3)))
    for kw in ({"u_curr": np.zeros(4)}, {"last_best": np.zeros((25, 4))}):
        with pytest.raises(ValueError, match="must have shape"):
            overlay.solve(np.zeros(12), np.zeros((25, 12)), **kw)


def test_particle_limit_follows_n_u(nmpc, tmp_path):
    assert nmpc.max_particles(4) == 20 and nmpc.max_particles(3) == 27
    nmpc.NmpcOverlay(make_overlay(tmp_path, {"particles": 27, "iterations": 40}, model={"nu": 3}), download=True)
    with pytest.raises(RuntimeError, match="solver.particles = 28"):
        nmpc.NmpcOverlay(make_overlay(tmp_path, {"particles": 28, "iterations": 40}, name="o2", model={"nu": 3}),
                         download=True)


@pytest.mark.parametrize("model", [{"nu": 0}, {"nu": 5}, {"nu": "3"}, {"nu": 3.0}, {"nx": 13}, {"horizon": 20}])
def test_invalid_model_is_rejected_before_any_hardware_access(nmpc, tmp_path, model):
    with pytest.raises(RuntimeError, match="model"):
        nmpc.NmpcOverlay(make_overlay(tmp_path, {"particles": 3, "iterations": 24}, model=model), download=True)
    assert HW.allocations == 0 and HW.register_accesses == 0


def _fake_xsa(path):
    import zipfile
    bda = {"graphjs": {"vertices": {
        "a": {"TU": "register", "SX": "/nmpc_solver/pso_fsm_1", "SI": "s_axi_control", "BA": "0xA0000000", "HA": "0xA000FFFF"},
        "b": {"TU": "register", "SX": "/nmpc_solver/pso_fsm_1", "SI": "s_axi_control_r", "BA": "0xA0010000",
              "HA": "0xA001FFFF"}}}}
    hwh = 'FULLNAME="/nmpc_solver/pso_fsm_1" s_axi_control s_axi_control_r init_s_ap_done eval_s_ap_done ' \
          'detect_min_ap_done update_s_ap_done'
    with zipfile.ZipFile(path, "w") as z:
        z.writestr("design_nmpc_solver.bit", b"bit")
        z.writestr("design_nmpc_solver.hwh", hwh)
        z.writestr("design_nmpc_solver.bda", json.dumps(bda))
    return path


@pytest.mark.parametrize("nu,name,expect", [(4, None, None), (3, "px4cl_x500_est_h0_W3",
                                             {"nx": 12, "nu": 3, "horizon": 25, "name": "px4cl_x500_est_h0_W3"})])
def test_package_overlay_writes_the_model_entry_only_when_not_default(tmp_path, nu, name, expect):
    import package_overlay as PO
    out = tmp_path / "ov"
    PO.package_overlay(_fake_xsa(tmp_path / "a.xsa"), out, 10, 40, nu=nu, model_name=name)
    m = json.loads((out / "manifest.json").read_text())
    assert m.get("model") == expect and m["solver"] == {"particles": 10, "iterations": 40}


def test_package_overlay_rejects_shapes_the_design_cannot_hold(tmp_path):
    import package_overlay as PO
    with pytest.raises(ValueError, match="n_U = 5"):
        PO.package_overlay(_fake_xsa(tmp_path / "a.xsa"), tmp_path / "o", 10, 40, nu=5)
    with pytest.raises(ValueError, match="PSO size 28 x 40"):
        PO.package_overlay(_fake_xsa(tmp_path / "a.xsa"), tmp_path / "o", 28, 40, nu=3)


# ---- px4cl_server.py's overlay backend on the fake PL (X500 HIL H2, 2026-12-05) ----

PX4CL_MODEL = {"nx": 12, "nu": 3, "horizon": 25, "name": "px4cl_x500_est_h0_W3_axis"}


def _serve_once(backend, request: str) -> list[str]:
    import socket
    import threading
    import px4cl_server as srv
    lst = socket.create_server(("127.0.0.1", 0))           # TCP: the server sets TCP_NODELAY
    b = socket.create_connection(lst.getsockname(), timeout=5)
    a, _ = lst.accept()
    lst.close()
    t = threading.Thread(target=lambda: _swallow(srv.serve_connection, a, backend), daemon=True)
    t.start()
    f = b.makefile("rw", buffering=1, newline="\n")
    lines = [f.readline().strip()]
    f.write(request + "\n")
    f.flush()
    for line in f:
        lines.append(line.strip())
        if line.strip() == "end":
            break
    b.close()
    t.join(timeout=5)
    a.close()
    return lines


def _swallow(fn, *args):
    try:
        fn(*args, None)
    except (OSError, TimeoutError):
        pass


def test_server_overlay_backend_needs_the_programmed_px4cl_overlay(nmpc, tmp_path):
    import px4cl_server as srv
    d = make_overlay(tmp_path, {"particles": 10, "iterations": 40}, model=PX4CL_MODEL)
    with pytest.raises(RuntimeError, match="not known to hold"):
        srv.Overlay(str(d))                                   # never touches an unprogrammed PL
    assert HW.register_accesses == 0
    twelve = make_overlay(tmp_path, {"particles": 10, "iterations": 40}, name="fix6_like")
    nmpc.NmpcOverlay(twelve, download=True)
    with pytest.raises(SystemExit, match="not the PX4CL shape"):
        srv.Overlay(str(twelve))                              # a 12-state (n_U = 4) overlay is refused


def test_server_overlay_backend_speaks_the_serve_protocol(nmpc, tmp_path):
    import px4cl_server as srv
    d = make_overlay(tmp_path, {"particles": 10, "iterations": 40}, model=PX4CL_MODEL)
    nmpc.NmpcOverlay(d, download=True)                        # prep_px4cl.sh's step: program + marker
    HW.iterations = 40
    be = srv.Overlay(str(d))
    assert be.config == (10, 40, 25, 25)
    rng = np.random.default_rng(5)
    x, xref, uc, warm = rng.uniform(-1, 1, 12), rng.uniform(-1, 1, 300), rng.uniform(-9, 9, 3), rng.uniform(-90, 90, 75)
    req = " ".join(repr(float(v)) for v in [7, *x, *xref, *uc, *warm])
    lines = _serve_once(be, req)
    assert lines[0] == "config 10 40 25 25 backend=overlay rng=free-running model=px4cl_x500_est_h0_W3_axis"
    rep = {ln.split()[0]: ln.split()[1:] for ln in lines[1:]}
    assert len(rep["u"]) == 75 and float(rep["Jrecomputed"][0]) == 1.0      # the fake's last fitness word (1 << 15)
    assert float(rep["t_hw_us"][0]) >= 0 and float(rep["t_compute_us"][0]) >= float(rep["t_hw_us"][0])
    ov = be.ov                                                # the inputs reached the PL buffers in Q17.15
    np.testing.assert_allclose(nmpc.decode_fixed(ov._buffers["x_curr"]), x, atol=2 ** -15)
    np.testing.assert_allclose(nmpc.decode_fixed(ov._buffers["xref"]).ravel(), xref, atol=2 ** -15)
    np.testing.assert_allclose(nmpc.decode_fixed(ov._buffers["u_curr"]), uc, atol=2 ** -15)
    np.testing.assert_allclose(nmpc.decode_fixed(ov._buffers["last_best"]).ravel(), warm, atol=2 ** -15)


def test_server_overlay_backend_stops_on_a_pl_timeout(nmpc, tmp_path, monkeypatch):
    import px4cl_server as srv
    d = make_overlay(tmp_path, {"particles": 10, "iterations": 40}, model=PX4CL_MODEL)
    nmpc.NmpcOverlay(d, download=True)
    be = srv.Overlay(str(d), hw_timeout_s=0.01)
    monkeypatch.setattr(FakeMMIO, "read", lambda self, offset: 0)   # ap_done never comes
    lines = _serve_once(be, " ".join(["0"] * srv.N_IN))
    assert lines[1].startswith("error NMPC solver did not complete") and lines[-1] == "end"


def test_each_solve_rewrites_the_argument_registers_a_second_driver_clobbered(nmpc, tmp_path):
    # H2 2026-12-05: a second server instance created its own NmpcOverlay (writing its buffer addresses into the
    # PL's argument registers), failed at bind and exited; the first server then got its own zero pre-fill back.
    d = make_overlay(tmp_path, {"particles": 10, "iterations": 40}, model=PX4CL_MODEL)
    first = nmpc.NmpcOverlay(d, download=True)
    second = nmpc.NmpcOverlay(d, download=False)
    base = first.register_map["s_axi_control_r"]["base"]
    assert REGS[base + 0x30] == int(second._buffers["new_best"].physical_address)
    HW.iterations = 40
    first.solve(np.zeros(12), np.zeros((25, 12)), u_curr=np.zeros(3), last_best=np.zeros((25, 3)))
    for name, offset in nmpc.ARGUMENT_REGISTERS.items():
        assert REGS[base + offset] == int(first._buffers[name].physical_address), name


def test_server_binds_its_port_before_it_touches_the_overlay(monkeypatch):
    import socket
    import px4cl_server as srv
    made = []
    monkeypatch.setattr(srv, "make_backend", lambda a: made.append(a) or srv.Echo())
    busy = socket.create_server(("127.0.0.1", 0))
    with pytest.raises(OSError):
        srv.main(["--backend", "overlay", "--overlay-dir", "x", "--bind", "127.0.0.1",
                  "--port", str(busy.getsockname()[1])])
    busy.close()
    assert made == []                      # the port was taken: no driver was created


# ---- prep_px4cl.sh: the overlay to program as an argument, its own sha256 checked (W8 rebuild, 2026-12-05) ----

def _fake_board(tmp_path):
    import hashlib
    import shutil
    from pathlib import Path
    board = tmp_path / "x500_hil"
    board.mkdir()
    shutil.copy(Path(__file__).resolve().parent / "board_px4cl" / "prep_px4cl.sh", board)
    for name in ("overlay-px4cl", "overlay-px4cl-w8"):
        d = board / name
        d.mkdir()
        files = {}
        for f in ("design_nmpc_solver.bit", "design_nmpc_solver.hwh"):
            (d / f).write_bytes((name + f).encode())
            files[f] = {"sha256": hashlib.sha256((name + f).encode()).hexdigest()}
        (d / "manifest.json").write_text(json.dumps({"model": {"name": name}, "solver": {}, "files": files}))
    return board


def _prep(board, *args):
    import os
    import subprocess
    env = dict(os.environ, PREP_DRYRUN="1")
    return subprocess.run(["bash", str(board / "prep_px4cl.sh"), *args], capture_output=True, text=True, env=env)


def test_prep_programs_the_named_overlay_after_checking_its_own_sha256(tmp_path):
    board = _fake_board(tmp_path)
    r = _prep(board)                                            # default: the W3 overlay
    assert r.returncode == 0 and f"would program {board}/overlay-px4cl\n" in r.stdout
    r = _prep(board, "overlay-px4cl-w8")
    assert r.returncode == 0 and "would program" in r.stdout and "overlay-px4cl-w8" in r.stdout
    assert "overlay-px4cl-w8" in r.stdout.split("manifest model")[1]
    (board / "overlay-px4cl-w8" / "design_nmpc_solver.bit").write_bytes(b"corrupted")
    r = _prep(board, "overlay-px4cl-w8")
    assert r.returncode != 0 and "REFUSED: overlay files do not match" in r.stdout
    assert _prep(board).returncode == 0                         # the other overlay is still fine
    r = _prep(board, "no-such-overlay")
    assert r.returncode != 0 and "no overlay manifest" in r.stdout
