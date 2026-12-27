"""Synthetic tests of r3_replay.py: the reproduction check, the go/no-go and the request text (no board, no logs)."""

import numpy as np

import r3_replay as RR


def write_case(root, name, n=20, fb_us=20000.0, qp_iter=20, u0=(0.1, -0.2, 0.05)):
    d = root / "cases" / name
    d.mkdir(parents=True)
    with open(d / "hil_ref.txt", "w") as f:
        for k in range(1, n + 1):
            f.write(f"{k} {u0[0]!r} {u0[1]!r} {u0[2]!r} 1 {qp_iter} 0 0 1500.000 {fb_us:.3f} {fb_us + 1500:.3f} 900.000\n")
    return d


def write_replay(path, n=20, total_us=21500.0, diag_us=900.0, qp_iter=20, u0=(0.1, -0.2, 0.05), nlp=0):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w") as f:
        for k in range(1, n + 1):
            f.write(f"{k} 1 {nlp} {u0[0]!r} {u0[1]!r} {u0[2]!r} 1500.000 {total_us - 1500:.3f} {total_us:.3f} 1 0 "
                    f"1e-5 0.5 {diag_us:.3f} 1.0 {qp_iter}\n")


def test_check_reproduces(tmp_path):
    write_case(tmp_path, "seed1")
    write_replay(tmp_path / "bal" / "seed1.txt")
    r = RR.check(tmp_path / "cases", tmp_path / "bal")
    assert r["reproduces_hil"] and r["cases"]["seed1"]["u0_identical"] == 20


def test_check_detects_one_ulp_and_iterations(tmp_path):
    write_case(tmp_path, "seed1")
    write_replay(tmp_path / "bal" / "seed1.txt", u0=(float(np.nextafter(0.1, 1.0)), -0.2, 0.05))
    assert not RR.check(tmp_path / "cases", tmp_path / "bal")["reproduces_hil"]
    write_replay(tmp_path / "bal2" / "seed1.txt", qp_iter=21)
    assert not RR.check(tmp_path / "cases", tmp_path / "bal2")["reproduces_hil"]


def test_go_boundary(tmp_path):
    write_case(tmp_path, "seed1")
    write_replay(tmp_path / "bal" / "seed1.txt", total_us=43000.0)
    write_replay(tmp_path / "spd" / "seed1.txt", total_us=RR.GO_MS * 1e3 - 900.0 - 0.5)  # max 0.5 us under the threshold
    r = RR.compare(tmp_path / "cases", tmp_path / "bal", tmp_path / "spd")
    assert r["go"] and r["balance"]["over_42_ms"] == 20 and r["speed"]["over_go_ms"] == 0
    write_replay(tmp_path / "spd2" / "seed1.txt", total_us=RR.GO_MS * 1e3 - 900.0 + 10.0)
    r = RR.compare(tmp_path / "cases", tmp_path / "bal", tmp_path / "spd2")
    assert not r["go"] and "NO GO" in r["decision"]
    assert r["speed_minus_balance"]["share_within_1e-6"] == 1.0
    assert "NO GO" in RR.summary(r)


def test_request_format_matches_c():
    # plan.cpp fmt_g9: snprintf("%.9g")
    for v, s in ((0.43, "0.43"), (-7.76388488e-05, "-7.76388488e-05"), (1.5, "1.5"), (-0.0, "-0"), (123456789.5, "123456790")):
        assert RR.g9(v) == s
