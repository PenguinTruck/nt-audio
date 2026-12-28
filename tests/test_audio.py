#!/usr/bin/env python3
"""Automated regression test suite for nt-audio (IVSHMEM low-latency audio host)."""
from __future__ import annotations

import json
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
AUDIO_HOST = ROOT / "nt-audio-host"


def test_build_zero_warnings():
    r = subprocess.run(
        ["make", "-B", "nt-audio-host"],
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=True,
    )
    combined = r.stdout + "\n" + r.stderr
    warns = [ln for ln in combined.splitlines() if "warning:" in ln]
    assert not warns, f"Compiler warnings: {warns}"
    print("[PASS] test_build_zero_warnings (nt-audio-host)")


def test_dsp_and_abi_c_units():
    with tempfile.TemporaryDirectory(prefix="nt-audio-ut-") as td:
        bin_p = Path(td) / "test_audio_dsp"
        subprocess.run(
            [
                "gcc", "-O2", "-Wall", "-Wextra",
                "-I", str(ROOT / "common"),
                "-I", str(ROOT / "src"),
                "-o", str(bin_p),
                str(ROOT / "tests" / "test_audio_dsp.c"),
                str(ROOT / "src" / "audio_dsp.c"),
                "-lm",
            ],
            check=True,
        )
        r = subprocess.run([str(bin_p)], capture_output=True, text=True, check=True)
        print(r.stdout.strip())
    print("[PASS] test_dsp_and_abi_c_units")


def test_status_and_hot_mic_switch():
    with tempfile.TemporaryDirectory(prefix="nt-audio-shm-") as td:
        shm_p = Path(td) / "fake-ivshmem"
        with open(shm_p, "wb") as f:
            f.truncate(128 * 1024 * 1024)

        r0 = subprocess.run([str(AUDIO_HOST), "--status", str(shm_p)], capture_output=True, text=True, check=True)
        d0 = json.loads(r0.stdout)
        assert d0["ok"] and not d0["initialized"]

        for mode in ("shm-vcable", "rdp-audin", "off", "auto"):
            rs = subprocess.run(
                [str(AUDIO_HOST), "--set-mic", mode, "--shm", str(shm_p)],
                capture_output=True,
                text=True,
                check=True,
            )
            ds = json.loads(rs.stdout)
            assert ds["ok"] and ds["mic_mode"] == mode

            rq = subprocess.run([str(AUDIO_HOST), "--status", str(shm_p)], capture_output=True, text=True, check=True)
            dq = json.loads(rq.stdout)
            assert dq["ok"] and dq["initialized"] and dq["mic_mode"] == mode
            assert "rt_enabled" in dq and "rt_prio" in dq and "target_latency_ms" in dq
    print("[PASS] test_status_and_hot_mic_switch")


def test_check_rt_json():
    r = subprocess.run([str(AUDIO_HOST), "--check-rt"], capture_output=True, text=True, check=True)
    d = json.loads(r.stdout)
    assert d["ok"] and isinstance(d["can_rt"], bool) and isinstance(d["rlimit_rtprio"], int)
    print(f"[PASS] test_check_rt_json (can_rt={d['can_rt']}, rlimit_rtprio={d['rlimit_rtprio']})")


def main() -> int:
    test_build_zero_warnings()
    test_dsp_and_abi_c_units()
    test_status_and_hot_mic_switch()
    test_check_rt_json()
    print("\nALL AUDIO TESTS PASSED.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
