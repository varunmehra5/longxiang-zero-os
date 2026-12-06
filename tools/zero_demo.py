#!/usr/bin/env python3
"""
Longxiang Zero-OS — Zero-Reflash Live Showcase & Extended Test Runner (SWD)
Talks directly to the flashed MM32SPIN05PF ELF symbols over ST-Link V2 + pyOCD.
All modes auto-disarm to MOE=0 on timer, PB12 HW OCP, or >980 LSB shunt limit.
"""
import argparse
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ELF = str(ROOT / "build" / "longxiang_zero.elf")
NM = shutil.which("arm-none-eabi-nm") or "/opt/homebrew/bin/arm-none-eabi-nm"


def load_syms():
    out = subprocess.check_output([NM, ELF], text=True)
    syms = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3:
            syms[parts[2]] = int(parts[0], 16)
    return syms


def pyocd_cmd_prefix():
    if shutil.which("pyocd"):
        return ["pyocd"]
    return ["uvx", "--from", "pyocd", "pyocd"]


def pyocd_batch(cmds):
    out = subprocess.check_output(
        pyocd_cmd_prefix() + ["cmd", "-t", "mm32spin05pf"],
        input="\n".join(cmds + ["exit"]) + "\n",
        text=True,
        stderr=subprocess.STDOUT,
    )
    return out


def parse_vals(text):
    vals = {}
    for line in text.splitlines():
        m = re.match(r"^(?:pyocd>\s*)*([0-9a-fA-F]{8}):\s+([0-9a-fA-F ]+?)\s+\|", line)
        if m:
            addr = int(m.group(1), 16)
            words = [int(x, 16) for x in m.group(2).strip().split()]
            vals[addr] = words
    return vals


def print_status(syms):
    out = pyocd_batch([
        "read32 0x40012c44 4",
        f"read8  0x{syms['g_boot_selftest_ok']:08x} 1",
        f"read8  0x{syms['g_demo_mode']:08x} 1",
        f"read16 0x{syms['g_snap_adc']:08x} 10",
        f"read16 0x{syms['g_demo_hall_lut']:08x} 16",
        f"read32 0x{syms['g_demo_step_pos']:08x} 4",
        f"read16 0x{syms['g_demo_peak_shunt']:08x} 2",
        f"read16 0x{syms['g_demo_click_cnt']:08x} 2",
        f"read16 0x{syms['g_ocp_trip_count']:08x} 2",
        f"read16 0x{syms['g_last_fault_flags']:08x} 2",
    ])
    v = parse_vals(out)
    bdtr = v[0x40012C44][0]
    moe = 1 if (bdtr & 0x8000) else 0
    adc = v[syms["g_snap_adc"]]
    vbus_v = (adc[0] * 6250) / 256000.0
    lut = v[syms["g_demo_hall_lut"]]
    step = v[syms["g_demo_step_pos"]][0]
    if step >= 0x80000000:
        step -= 0x100000000
    print(f"VBUS={vbus_v:.2f}V | MOE={moe} | selftest={v[syms['g_boot_selftest_ok']][0]} | mode={v[syms['g_demo_mode']][0]}")
    print(f"Step={step} ({step * 4.0:.1f} deg) | Clicks={v[syms['g_demo_click_cnt']][0]} | PeakShunt={v[syms['g_demo_peak_shunt']][0]} | OCP={v[syms['g_ocp_trip_count']][0]} | Fault=0x{v[syms['g_last_fault_flags']][0]:04x}")
    deg_lut = [round(lut[h] * 360.0 / 65536.0, 1) for h in range(1, 7)]
    print(f"Hall LUT (H1..H6 deg): {deg_lut}")


def main():
    ap = argparse.ArgumentParser(description="Longxiang Zero-OS live SWD demo runner")
    ap.add_argument("cmd", choices=["status", "stop", "cal", "chime", "knob", "spring", "tilt", "arm", "showreel", "showcase"])
    ap.add_argument("--amp", type=int, default=110, help="Max PWM amp cap (<=160)")
    ap.add_argument("--wait", type=float, default=0.0, help="Override wait seconds before status read")
    args = ap.parse_args()
    syms = load_syms()

    if args.cmd == "status":
        print_status(syms)
        return

    if args.cmd == "stop":
        pyocd_batch([
            f"write8  0x{syms['g_demo_mode']:08x} 0",
            f"write32 0x{syms['g_bench_crawl_cmd']:08x} 0",
        ])
        print_status(syms)
        return

    amp = max(16, min(160, args.amp))
    mode_map = {"cal": 1, "chime": 2, "knob": 3, "spring": 4, "tilt": 5, "arm": 6, "showreel": 7}

    if args.cmd == "showcase":
        print("=== STAGE 1/3: 2.8s CW+CCW AUTO HALL ALIGNMENT ===")
        pyocd_batch([f"write8 0x{syms['g_demo_amp_cap']:08x} {amp}", f"write8 0x{syms['g_demo_mode']:08x} 1"])
        time.sleep(3.2)
        print_status(syms)
        print("\n=== STAGE 2/3: ACOUSTIC COIL CHIME (C5-E5-G5-C6, ZERO ROTATION) ===")
        pyocd_batch([f"write8 0x{syms['g_demo_mode']:08x} 2"])
        time.sleep(1.0)
        print_status(syms)
        print("\n=== STAGE 3/3: LIVE HAPTIC 15-DETENT APPLE WATCH CROWN (20s WINDOW) ===")
        pyocd_batch([f"write8 0x{syms['g_demo_amp_cap']:08x} {amp}", f"write8 0x{syms['g_demo_mode']:08x} 3"])
        print("TWIST THE WHEEL BY HAND RIGHT NOW! Feel the 24-deg notches + acoustic Taptic clicks!")
        time.sleep(1.0)
        print_status(syms)
        return

    m = mode_map[args.cmd]
    pyocd_batch([
        f"write8 0x{syms['g_demo_amp_cap']:08x} {amp}",
        f"write8 0x{syms['g_demo_mode']:08x} 0",
        f"write8 0x{syms['g_demo_mode']:08x} {m}",
    ])
    wait_s = args.wait if args.wait > 0 else ({1: 3.3, 2: 1.0, 3: 1.2, 4: 1.2, 5: 1.2, 6: 9.8, 7: 17.0}[m])
    time.sleep(wait_s)
    print_status(syms)


if __name__ == "__main__":
    main()
