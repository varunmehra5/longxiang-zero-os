#!/usr/bin/env python3
"""Live non-intrusive SWD telemetry & bench characterization tool for Longxiang Zero-OS.

Uses pyOCD Python API (or pyocd cmd) over ST-Link V2 while the MM32SPIN05PF runs
at full 72 MHz speed — zero halting, zero UART cable required for Stage-1 checks.
Modes:
  static  : 30-frame stationary characterization (HSI72 clock error, ADC shunt noise,
            IMU 6-axis noise, gyro bias cal, Q15 AHRS vs raw gravity atan2 error).
  motion  : N-second continuous live tracker (tracks tilt min/max, AHRS vs accel,
            every flipped GPIO bit across GPIOA..D for Hall pin 3 & ST150 optos,
            and TIM14 Hall transition states).
"""
import math
import shutil
import statistics
import struct
import subprocess
import sys
import time
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ELF_PATH = str(ROOT / "build" / "longxiang_zero.elf")
NM_BIN = shutil.which("arm-none-eabi-nm") or "/opt/homebrew/bin/arm-none-eabi-nm"


def load_syms():
    out = subprocess.check_output([NM_BIN, "-n", ELF_PATH], text=True)
    syms = {}
    for line in out.splitlines():
        p = line.split()
        if len(p) == 3:
            syms[p[2]] = int(p[0], 16)
    return syms


def capture_batch(n_frames=20, delay_s=0.0):
    """Run one single pyocd cmd session capturing n_frames of RAM + GPIOA..D IDR."""
    syms = load_syms()
    # Read contiguous blocks via rw:
    # - 0x20000070..0x200000D0 (96 bytes covers uart_tx_buf, imu_info, raw_dbg, gyro_bias, snap_adc, ticks, selftest, adc_cal)
    # - GPIOA..D IDR (0x48000008, 0x48000408, 0x48000808, 0x48000C08)
    # - 0x20000000..0x2000001C (28 bytes covers hall period, prev state, ocp count)
    # Find min/max address of our needed symbols to grab in ONE clean block!
    needed = [
        "g_hall_last_period", "g_hall_prev_state", "g_ocp_trip_count",
        "g_uart_tx_buf", "g_imu_info", "g_imu_raw_dbg", "g_imu_gyro_bias",
        "g_snap_adc", "g_last_fault_flags", "g_outer_tick_count",
        "g_boot_selftest_ok", "g_adc_cal",
    ]
    max_end = max(syms[k] for k in needed) + 40
    blk_len = ((max_end - 0x20000000 + 3) // 4) * 4

    cmds = []
    for _ in range(n_frames):
        cmds += [
            f"rw 0x20000000 {blk_len}",
            "rw 0x48000008 4",
            "rw 0x48000408 4",
            "rw 0x48000808 4",
            "rw 0x48000C08 4",
        ]
    args = ["uvx", "--from", "pyocd", "pyocd", "cmd", "-t", "mm32spin05pf", "--connect", "attach"]
    for c in cmds:
        args += ["-c", c]

    t0 = time.monotonic()
    out = subprocess.check_output(args, stderr=subprocess.STDOUT, text=True)
    t1 = time.monotonic()

    # Parse frames cleanly
    frames = []
    cur_ram = bytearray(blk_len)
    cur_gpio = {}
    in_frame = False
    for line in out.splitlines():
        m = re.match(r'^([0-9a-fA-F]{8}):\s+((?:[0-9a-fA-F]{8}\s+)+)', line)
        if not m:
            continue
        addr = int(m.group(1), 16)
        words = [int(w, 16) for w in m.group(2).split()]
        if addr == 0x20000000:
            if in_frame:
                frames.append((bytes(cur_ram), dict(cur_gpio)))
                cur_ram = bytearray(blk_len)
                cur_gpio = {}
            in_frame = True
        if 0x20000000 <= addr < 0x20000000 + blk_len:
            off = addr - 0x20000000
            for i, w in enumerate(words):
                if off + 4*i + 4 <= blk_len:
                    struct.pack_into("<I", cur_ram, off + 4*i, w)
        elif addr in (0x48000008, 0x48000408, 0x48000808, 0x48000C08):
            cur_gpio[addr] = words[0]
    if in_frame:
        frames.append((bytes(cur_ram), dict(cur_gpio)))
    return syms, frames, (t1 - t0)


def decode_frame(syms, ram, gpio):
    def at(name, fmt):
        off = syms[name] - 0x20000000
        return struct.unpack(fmt, ram[off:off+struct.calcsize(fmt)])

    ticks = at("g_outer_tick_count", "<I")[0]
    selftest = at("g_boot_selftest_ok", "<B")[0]
    imu_info = at("g_imu_info", "<4B")
    gbias = at("g_imu_gyro_bias", "<3h")
    raw_dbg = at("g_imu_raw_dbg", "<16B")
    ax, ay, az, gx, gy, gz, tmp = struct.unpack(">7h", bytes(raw_dbg[:14]))
    adc_cal = at("g_adc_cal", "<3HB")
    snap_adc = at("g_snap_adc", "<5H")
    hall_state = at("g_hall_prev_state", "<B")[0]
    hall_per = at("g_hall_last_period", "<H")[0]
    tx_off = syms["g_uart_tx_buf"] - 0x20000000
    tx = ram[tx_off:tx_off+34]
    p = tx[4:32]
    mode, flags = p[0], p[1]
    ff, vbus_mv, iq_ma, id_ma, elec_a, rpm_x10, pitch_cdeg, roll_cdeg, blend = struct.unpack("<HHhhHhhhH", p[2:20])

    # Independent gravity atan2 reference (matching standard pitch/roll sign convention)
    # Note: pitch = atan2(-ax, sqrt(ay^2 + az^2)), roll = atan2(ay, az)
    g_pitch = math.degrees(math.atan2(-ax, math.sqrt(ay*ay + az*az))) if (ay or az) else 0.0
    g_roll  = math.degrees(math.atan2(ay, az)) if (ay or az) else 0.0

    return {
        "ticks": ticks, "selftest": selftest, "imu_info": imu_info, "gbias": gbias,
        "ax": ax, "ay": ay, "az": az, "gx": gx - gbias[0], "gy": gy - gbias[1], "gz": gz - gbias[2],
        "gx_raw": gx, "gy_raw": gy, "gz_raw": gz, "tmp": tmp,
        "adc_cal": adc_cal, "snap_adc": snap_adc,
        "hall_state": hall_state, "hall_per": hall_per,
        "mode": mode, "flags": flags, "faults": ff,
        "pitch": pitch_cdeg / 100.0, "roll": roll_cdeg / 100.0,
        "g_pitch": g_pitch, "g_roll": g_roll,
        "elec_deg": elec_a * 360.0 / 65536.0, "rpm": rpm_x10 / 10.0,
        "gpio": gpio,
    }


def run_static():
    # Measure exact wall-clock frequency with 2 crisp pings separated by 2.000s
    syms = load_syms()
    tick_addr = syms["g_outer_tick_count"]
    def read_tick():
        t = time.monotonic()
        o = subprocess.check_output(["uvx", "--from", "pyocd", "pyocd", "cmd", "-t", "mm32spin05pf", "--connect", "attach", "-c", f"rw 0x{tick_addr:08x} 4"], stderr=subprocess.STDOUT, text=True)
        m = re.search(r':\s+([0-9a-fA-F]{8})', o)
        return t, int(m.group(1), 16)
    t_a, k_a = read_tick()
    time.sleep(2.0)
    t_b, k_b = read_tick()
    hz = (k_b - k_a) / (t_b - t_a)
    hsi_err_pct = (hz - 390.625) / 390.625 * 100.0

    syms, raw_frames, dt = capture_batch(n_frames=25)
    ds = [decode_frame(syms, r, g) for r, g in raw_frames]
    d0 = ds[-1]

    print(f"=== FINE-TUNED TEST 1: STATIC SILICON CHARACTERIZATION ({len(ds)} frames in {dt:.2f}s) ===")
    print(f"  HSI72 Clock Proof : TIM2={hz:.2f} Hz (target 390.625 Hz -> HSI72 actual {72.0*(1+hsi_err_pct/100):.3f} MHz, err {hsi_err_pct:+.2f}%)")
    print(f"  Boot / Health     : selftest={d0['selftest']} | faults=0x{d0['faults']:04X} | armed={d0['flags']&1} | imu_valid={(d0['flags']>>1)&1}")
    print(f"  IMU Chip & Bias   : type={d0['imu_info'][0]} addr=0x{d0['imu_info'][1]:02X} WHO=0x{d0['imu_info'][2]:02X} | 64-pt gyro bias={d0['gbias']} LSB")
    for ch_i, name in [(2, "DC_PA6"), (3, "PhA_PA7"), (4, "PhB_PB0")]:
        vals = [d["snap_adc"][ch_i] for d in ds]
        print(f"  ADC {name:8s}    : mean={statistics.mean(vals):7.2f} LSB | std={statistics.stdev(vals):5.2f} LSB | min..max={min(vals)}..{max(vals)} (cal={d0['adc_cal'][ch_i-2]})")
    for k in ("ax", "ay", "az", "gx", "gy", "gz"):
        vals = [d[k] for d in ds]
        print(f"  IMU {k.upper():8s}    : mean={statistics.mean(vals):+8.1f} LSB | std={statistics.stdev(vals):6.2f} LSB")
    p_vals = [d["pitch"] for d in ds]
    r_vals = [d["roll"] for d in ds]
    gp_vals = [d["g_pitch"] for d in ds]
    gr_vals = [d["g_roll"] for d in ds]
    print(f"  Q15 AHRS PITCH    : mean={statistics.mean(p_vals):+7.3f} deg (std {statistics.stdev(p_vals):.3f}) | raw accel atan2={statistics.mean(gp_vals):+7.3f} deg | delta={statistics.mean(p_vals)-statistics.mean(gp_vals):+.3f} deg")
    print(f"  Q15 AHRS ROLL     : mean={statistics.mean(r_vals):+7.3f} deg (std {statistics.stdev(r_vals):.3f}) | raw accel atan2={statistics.mean(gr_vals):+7.3f} deg | delta={statistics.mean(r_vals)-statistics.mean(gr_vals):+.3f} deg")
    g = d0["gpio"]
    pa, pb, pc, pd = g[0x48000008], g[0x48000408], g[0x48000808], g[0x48000C08]
    print(f"  GPIO Baseline     : PA=0x{pa:04X} PB=0x{pb:04X} PC=0x{pc:04X} PD=0x{pd:04X} | Hall_known=(PB11={(pb>>11)&1},PC14={(pc>>14)&1}) | Hall3_cand=(PA0={(pa>>0)&1},PA1={(pa>>1)&1},PC15={(pc>>15)&1},PD3={(pd>>3)&1})")


def run_motion(duration_s=6):
    """Capture true wall-clock duration_s of live silicon samples (~3-4 Hz via fast spaced pyocd pings)."""
    syms = load_syms()
    needed = [
        "g_hall_last_period", "g_hall_prev_state", "g_ocp_trip_count",
        "g_uart_tx_buf", "g_imu_info", "g_imu_raw_dbg", "g_imu_gyro_bias",
        "g_snap_adc", "g_last_fault_flags", "g_outer_tick_count",
        "g_boot_selftest_ok", "g_adc_cal",
    ]
    max_end = max(syms[k] for k in needed) + 40
    blk_len = ((max_end - 0x20000000 + 3) // 4) * 4

    # Use persistent interactive pyocd cmd stdin pipe for ZERO startup overhead and TRUE wall-clock pacing!
    proc = subprocess.Popen(
        ["uvx", "--from", "pyocd", "pyocd", "cmd", "-t", "mm32spin05pf", "--connect", "attach"],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1
    )
    # Sync prompt / wait for pyocd ready
    def read_until_sentinel(sentinel_addr=0xE000ED00):
        # Send batch + sentinel CPUID read
        cmds = (
            f"rw 0x20000000 {blk_len}\n"
            "rw 0x48000008 4\n"
            "rw 0x48000408 4\n"
            "rw 0x48000808 4\n"
            "rw 0x48000C08 4\n"
            f"rw 0x{sentinel_addr:08x} 4\n"
        )
        proc.stdin.write(cmds)
        proc.stdin.flush()
        cur_ram = bytearray(blk_len)
        cur_gpio = {}
        while True:
            line = proc.stdout.readline()
            if not line:
                break
            m = re.match(r'.*([0-9a-fA-F]{8}):\s+((?:[0-9a-fA-F]{8}\s+)+)', line)
            if not m:
                continue
            addr = int(m.group(1), 16)
            words = [int(w, 16) for w in m.group(2).split()]
            if addr == sentinel_addr:
                return bytes(cur_ram), cur_gpio
            if 0x20000000 <= addr < 0x20000000 + blk_len:
                off = addr - 0x20000000
                for i, w in enumerate(words):
                    if off + 4*i + 4 <= blk_len:
                        struct.pack_into("<I", cur_ram, off + 4*i, w)
            elif addr in (0x48000008, 0x48000408, 0x48000808, 0x48000C08):
                cur_gpio[addr] = words[0]
        return None, None

    ds = []
    ts = []
    t_start = time.monotonic()
    # First warm-up read so pyocd connects
    r0, g0 = read_until_sentinel()
    t_start = time.monotonic()
    if r0:
        ds.append(decode_frame(syms, r0, g0))
        ts.append(0.0)
    while time.monotonic() - t_start < duration_s:
        time.sleep(0.15)
        r, g = read_until_sentinel()
        if not r:
            break
        ds.append(decode_frame(syms, r, g))
        ts.append(time.monotonic() - t_start)

    try:
        proc.stdin.write("exit\n")
        proc.stdin.flush()
    except Exception:
        pass
    proc.wait(timeout=3)

    # Exact wall-clock TIM2 rate from first to last frame!
    dt_tot = ts[-1] - ts[0] if len(ts) > 1 else 1.0
    hz = (ds[-1]["ticks"] - ds[0]["ticks"]) / dt_tot if dt_tot > 0 else 0.0
    hsi_err = (hz - 390.625) / 390.625 * 100.0

    print(f"=== FINE-TUNED TEST 2: TRUE {dt_tot:.2f}s LIVE MOTION CAPTURE ({len(ds)} frames) ===")
    print(f"  Exact HSI72 Clock : TIM2={hz:.2f} Hz (HSI72={72.0*(1+hsi_err/100):.3f} MHz, err {hsi_err:+.2f}%)")
    p_min, p_max = min(d["pitch"] for d in ds), max(d["pitch"] for d in ds)
    r_min, r_max = min(d["roll"] for d in ds), max(d["roll"] for d in ds)
    gp_min, gp_max = min(d["g_pitch"] for d in ds), max(d["g_pitch"] for d in ds)
    gr_min, gr_max = min(d["g_roll"] for d in ds), max(d["g_roll"] for d in ds)
    print(f"  AHRS PITCH sweep  : {p_min:+.2f} .. {p_max:+.2f} deg (untrimmed: {p_min+4.81:+.2f} .. {p_max+4.81:+.2f} | accel ref {gp_min:+.2f} .. {gp_max:+.2f})")
    print(f"  AHRS ROLL  sweep  : {r_min:+.2f} .. {r_max:+.2f} deg (untrimmed: {r_min+0.50:+.2f} .. {r_max+0.50:+.2f} | accel ref {gr_min:+.2f} .. {gr_max:+.2f})")

    # Show 8 evenly spaced timeline rows
    step = max(1, len(ds) // 8)
    print("  TIMELINE (t_s | AHRS pitch/roll untrimmed | accel pitch/roll | Hall_raw PB11,PC14,PA0,PA1,PC15,PD3 | RPM):")
    for idx in range(0, len(ds), step):
        d = ds[idx]
        g = d["gpio"]
        pa, pb, pc, pd = g[0x48000008], g[0x48000408], g[0x48000808], g[0x48000C08]
        hbits = f"{(pb>>11)&1}{(pc>>14)&1}|{(pa>>0)&1}{(pa>>1)&1}{(pc>>15)&1}{(pd>>3)&1}"
        print(f"    {ts[idx]:4.2f}s | {d['pitch']+4.81:+6.1f}/{d['roll']+0.50:+6.1f} | {d['g_pitch']:+6.1f}/{d['g_roll']:+6.1f} | {hbits} (st={d['hall_state']}) | {d['rpm']:+5.1f}")

    pnames = {0x48000008: "PA", 0x48000408: "PB", 0x48000808: "PC", 0x48000C08: "PD"}
    toggles = []
    for addr, pn in pnames.items():
        vals = [d["gpio"][addr] for d in ds]
        lo = vals[0]; hi = vals[0]
        for v in vals: lo &= v; hi |= v
        diff = lo ^ hi
        for b in range(16):
            if (diff >> b) & 1:
                seq = "".join(str((v >> b) & 1) for v in vals)
                tr = sum(1 for i in range(1, len(seq)) if seq[i] != seq[i-1])
                toggles.append((f"{pn}{b}", tr, seq[:45]))
    print("  ALL TOGGLED GPIO PINS:")
    for pin, tr, seq in toggles:
        print(f"    {pin:4s}: {tr:2d} flips | {seq}")
    for ch_i, nm in [(0,"PA4"),(1,"PA5"),(2,"PA6"),(3,"PA7"),(4,"PB0")]:
        vs = [d["snap_adc"][ch_i] for d in ds]
        print(f"  ADC {nm:4s} range   : {min(vs)} .. {max(vs)}")
    hstates = []
    for d in ds:
        if not hstates or hstates[-1] != d["hall_state"]:
            hstates.append(d["hall_state"])
    print(f"  Hall states seen  : {hstates} | elec_deg range: {min(d['elec_deg'] for d in ds):.1f} .. {max(d['elec_deg'] for d in ds):.1f}")


if __name__ == "__main__":
    mode = sys.argv[1] if len(sys.argv) > 1 else "static"
    if mode == "static":
        run_static()
    else:
        dur = float(sys.argv[2]) if len(sys.argv) > 2 else 6.0
        run_motion(dur)
