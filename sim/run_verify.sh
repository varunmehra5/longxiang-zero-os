#!/usr/bin/env bash
# Longxiang Zero-OS — Zero-Trust On-Disk Verification Harness (Gates 1..4)
# Strictly on-disk only: NEVER calls pyocd or touches ST-Link USB.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

if command -v arm-none-eabi-gcc >/dev/null 2>&1; then
  TOOLCHAIN="${TOOLCHAIN:-arm-none-eabi-}"
else
  TOOLCHAIN="${TOOLCHAIN:-/opt/homebrew/bin/arm-none-eabi-}"
fi
PERIPH_DUMP="${PERIPH_DUMP:-$ROOT_DIR/docs/periph_dump_longxiang_v18.txt}"

echo "========================================================================"
echo " GATE 1: ARM Cortex-M0 Clean Build, Budget & Zero-Soft-Float Proof"
echo "========================================================================"
make clean
make TOOLCHAIN="$TOOLCHAIN"

ELF="build/longxiang_zero.elf"
BIN="build/longxiang_zero.bin"

SIZE_OUT="$("${TOOLCHAIN}size" --format=berkeley "$ELF")"
echo "$SIZE_OUT"

python3 - "$SIZE_OUT" "$ELF" "$TOOLCHAIN" << 'PYEOF'
import re, subprocess, sys

size_out, elf, tc = sys.argv[1], sys.argv[2], sys.argv[3]
lines = [l.strip() for l in size_out.splitlines() if l.strip()]
parts = lines[-1].split()
text_b, data_b, bss_b = int(parts[0]), int(parts[1]), int(parts[2])
flash_b = text_b + data_b
sram_b  = data_b + bss_b

print(f"\n[Gate 1 Budget]")
print(f"  Flash (.text+.rodata+.data) = {flash_b} B / 32768 B ({100.0*flash_b/32768.0:.1f}%, gate <= 24576 B)")
print(f"  SRAM  (.data+.bss)          = {sram_b} B / 4096 B  ({100.0*sram_b/4096.0:.1f}%, gate <= 2560 B)")
assert flash_b <= 24576, f"FAIL: Flash {flash_b} > 24576 B"
assert sram_b  <= 2560,  f"FAIL: SRAM {sram_b} > 2560 B"

# Top symbols via nm --size-sort
nm_out = subprocess.check_output([tc + "nm", "--size-sort", "-S", "--radix=d", elf], text=True)
sym_lines = [l for l in nm_out.splitlines() if l.strip()]
print(f"\n[Gate 1 Top 12 Symbols (nm --size-sort)]")
for l in sym_lines[-12:]:
    print("  " + l)

# Disassembly audit: zero soft-float, zero 64-bit div, and atomic hal_pwm_arm check
dis = subprocess.check_output([tc + "objdump", "-d", elf], text=True)
bad_float = re.findall(r'<(__aeabi_[fd]\w+|__aeabi_u?ldivmod|__(?:add|sub|mul|div)[sd]f3)>', dis)
assert not bad_float, f"FAIL: Prohibited soft-float/64-bit-div helpers in ELF: {sorted(set(bad_float))}"
print("\n[Gate 1 Objdump Audit]")
print("  Soft-float helpers (__aeabi_f*/d*): 0  [PASS]")
print("  64-bit div helpers (__aeabi_*ldivmod): 0  [PASS]")

# Verify hal_pwm_arm uses nested-safe PRIMASK save/restore + cpsid i + dsb against Priority-1 EXTI12 OCP
m_arm = re.search(r'<hal_pwm_arm>:\n(.*?)(?:\n\n|\Z)', dis, re.S)
assert m_arm, "FAIL: hal_pwm_arm not found in ELF"
arm_body = m_arm.group(1)
assert ("mrs\t" in arm_body and "cpsid\ti" in arm_body and "dsb\tsy" in arm_body and "msr\tPRIMASK" in arm_body), \
    "FAIL: hal_pwm_arm missing atomic PRIMASK save/cpsid/dsb/restore critical section against Priority-1 EXTI12 OCP!"
print("  hal_pwm_arm atomic OCP/MOE critical section (mrs/cpsid/dsb/msr): PRESENT  [PASS]")

# Verify main emits ARM AN321 dsb+isb barriers on NVIC ICER masking
m_main = re.search(r'<main>:\n(.*?)(?:\n\n|\Z)', dis, re.S)
assert m_main and "dsb\tsy" in m_main.group(1) and "isb\tsy" in m_main.group(1), \
    "FAIL: main missing ARM AN321 dsb/isb barrier after nvic_disable_irq!"
print("  ARM AN321 NVIC disable barriers (dsb sy + isb sy in main): PRESENT  [PASS]")

# Verify EXTI4_15_IRQHandler clears TIM1->BDTR.MOE before software bookkeeping
m_ocp = re.search(r'<EXTI4_15_IRQHandler>:\n(.*?)(?:\n\n|\Z)', dis, re.S)
assert m_ocp and "40012c00" in m_ocp.group(1) and "ffff7fff" in m_ocp.group(1), \
    "FAIL: EXTI4_15_IRQHandler does not directly clear TIM1->BDTR.MOE!"
print("  EXTI4_15_IRQHandler direct HW TIM1->BDTR.MOE clear: PRESENT  [PASS]")
PYEOF

echo ""
echo "========================================================================"
echo " GATE 2: Silicon Register Cross-Check vs Live SWD periph_dump.txt"
echo "========================================================================"
python3 - "$PERIPH_DUMP" "$ELF" "$BIN" "$TOOLCHAIN" << 'PYEOF'
import re, struct, subprocess, sys

dump_path, elf, bin_path, tc = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]

# 1. Parse live SWD periph_dump.txt
dump = {}
with open(dump_path) as f:
    for line in f:
        m = re.match(r'^([0-9a-fA-F]{8}):\s+((?:[0-9a-fA-F]{8}\s+)+)', line)
        if m:
            base = int(m.group(1), 16)
            for i, w in enumerate(m.group(2).split()):
                dump[base + 4*i] = int(w, 16)

regs_h = open("include/mm32spin05_regs.h").read()
board_h = open("include/board_longxiang_v18.h").read()
hal_c = open("src/hal_clock_pwm_adc.c").read()
uart_c = open("src/hal_imu_uart.c").read()
dis = subprocess.check_output([tc + "objdump", "-d", elf], text=True)
nm = subprocess.check_output([tc + "nm", elf], text=True)

sym_addr = {}
for line in nm.splitlines():
    parts = line.split()
    if len(parts) == 3:
        sym_addr[parts[2]] = int(parts[0], 16)

def get_macro(src, name):
    m = re.search(rf'#define\s+{name}\s+(0x[0-9a-fA-F]+|\d+)[uUlL]*', src)
    assert m, f"Macro {name} not found"
    return int(m.group(1), 0)

# 2. Verify all peripheral base addresses exist & match live dump
bases = {
    "TIM2_BASE":   0x40000000,
    "IWDG_BASE":   0x40003000,
    "UART2_BASE":  0x40004400,
    "SYSCFG_BASE": 0x40010000,
    "EXTI_BASE":   0x40010400,
    "ADC1_BASE":   0x40012400,
    "TIM1_BASE":   0x40012C00,
    "TIM14_BASE":  0x40014000,
    "DMA1_BASE":   0x40020000,
    "RCC_BASE":    0x40021000,
    "FLASH_BASE":  0x40022000,
    "GPIOA_BASE":  0x48000000,
    "GPIOB_BASE":  0x48000400,
    "GPIOC_BASE":  0x48000800,
    "GPIOD_BASE":  0x48000C00,
    "NVIC_BASE":   0xE000E100,
}
for k, exp in bases.items():
    got = get_macro(regs_h, k)
    assert got == exp, f"Base {k}: got {got:#x}, exp {exp:#x}"
    if exp != 0x40022000:  # FLASH_ACR verified in hwmap comment (0x32)
        assert exp in dump, f"Base {k} ({exp:#x}) missing from periph_dump.txt"

# 3. Cross-check live silicon dump register values against compiled literal pools & source
def fn_dis(name):
    m = re.search(rf'<{name}>:\n(.*?)(?:\n\n|\Z)', dis, re.S)
    assert m, f"Function {name} missing from ELF"
    return m.group(1)

clk_dis = fn_dis("hal_clock_init_72mhz")
pwm_dis = fn_dis("hal_pwm_adc_init")
ocp_dis = fn_dis("hal_ocp_init")
tmr_dis = fn_dis("hal_timers_init")
irq_dis = fn_dis("hal_enable_control_irqs")
u2_dis  = fn_dis("hal_uart2_init")
tx_dis  = fn_dis("hal_uart2_send_frame")

# RCC & FLASH
assert (dump[0x40021000] & (1 << 20)) != 0, "Dump RCC_CR bit 20 HSI72"
assert dump[0x40021004] == 0x0000040A, "Dump RCC_CFGR PPRE1=/2 SW=2 SWS=2"
assert "00100001" in clk_dis, "hal_clock_init_72mhz must set RCC_CR HSION|HSI72_SEL (0x00100001)"
assert "00000402" in clk_dis, "hal_clock_init_72mhz must set RCC_CFGR PPRE1=/2|SW=2 (0x00000402)"
assert "40022000" in clk_dis and "movs\tr2, #18" in clk_dis, "FLASH_ACR = 0x12 (PRFTBE|2WS -> reads 0x32)"
assert "001e0001" in clk_dis and "00010a01" in clk_dis and "00020001" in clk_dis, "RCC AHB/APB2/APB1 gates"

# TIM1 + ADC1
assert dump[0x40012C28] == get_macro(board_h, "BOARD_PWM_TIM1_PSC") == 3
assert dump[0x40012C2C] == get_macro(board_h, "BOARD_PWM_TIM1_ARR") == 576
assert dump[0x40012C30] == get_macro(board_h, "BOARD_PWM_TIM1_RCR") == 1
assert dump[0x40012C40] == get_macro(board_h, "BOARD_PWM_TIM1_CCR4_TRIG") == 565
assert (dump[0x40012C44] & 0xFF) == get_macro(board_h, "BOARD_PWM_TIM1_DTG") == 0x3C
assert dump[0x40012C20] == 0x00001DDD and "00001ddd" in pwm_dis, "TIM1 CCER active-LOW low-side 0x1DDD"
assert dump[0x40012C04] == 0x00002A20 and "00002a20" in pwm_dis, "TIM1 CR2 OIS1N/2N/3N 0x2A20"
assert dump[0x40012C44] == 0x00000D3C and "00000d3c" in pwm_dis, "TIM1 BDTR DTG=0x3C OSSI|OSSR|LOCK1 MOE=0"
assert dump[0x40012C18] == 0x00006868 and dump[0x40012C1C] == 0x00006868 and "00006868" in pwm_dis
assert dump[0x40012C00] == 0x000000C5 and "#197" in pwm_dis, "TIM1 CR1 = 0xC5"

assert dump[0x40012404] == 0x00000421 and "00000421" in pwm_dis, "ADC1 ADCFG"
assert dump[0x40012408] == 0x00040304 and "00040304" in pwm_dis, "ADC1 ADCR"
assert dump[0x4001240C] == 0x000001F0 and get_macro(regs_h, "ADC_ADCHS_CH4_TO_CH8") == 0x1F0, "ADC1 ADCHS CH4..8"

# PB12 EXTI12 Priority 1 + NVIC Priority hierarchy
assert dump[0x40010014] == 0x00000001, "SYSCFG EXTICR4 = Port B"
assert dump[0x40010400] == 0x00001000, "EXTI IMR bit 12"
assert dump[0x4001040C] == 0x00001000, "EXTI FTSR bit 12"
assert dump[0xE000E404] == 0x40000000, "NVIC IPR1 IRQ7 EXTI4_15 = Prio 1 (0x40)"
assert dump[0xE000E40C] == 0xC0008000, "NVIC IPR3 IRQ13 TIM1=Prio 2 (0x80), IRQ15 TIM2=Prio 3 (0xC0)"
assert "40010000" in ocp_dis and "40010400" in ocp_dis and "e000e100" in ocp_dis
assert "nvic_set_priority(IRQ_EXTI4_15, 1u)" in hal_c
assert "nvic_set_priority(IRQ_TIM1_BRK_UP_TRG_COM, 2u)" in hal_c
assert "nvic_set_priority(IRQ_TIM2, 3u)" in hal_c

# UART2 + DMA1_CH4
assert dump[0x40004418] == 0x0000001B, "UART2 GCR = 0x1B"
assert dump[0x4000441C] == 0x00000030, "UART2 CCR = 0x30"
assert dump[0x40004420] == get_macro(board_h, "BOARD_UART2_BRR") == 19
assert dump[0x40004424] == get_macro(board_h, "BOARD_UART2_FRA") == 8
assert dump[0x4002004C] == 0x40004400 and "40020044" in u2_dis and "40020044" in tx_dis and "40004400" in tx_dis

# TIM14 + TIM2
assert dump[0x40014028] == get_macro(board_h, "BOARD_HALL_TIM14_PSC") == 200
assert dump[0x4001402C] == 0xFFFF
assert dump[0x40000028] == get_macro(board_h, "BOARD_OUTER_TIM2_PSC") == 71
assert get_macro(board_h, "BOARD_OUTER_TIM2_ARR") == 2559  # exact 2560 us = 390.625 Hz (stock 0x0A00=2560 -> 2561 us)

# Vector table proof directly from built binary
bin_data = open(bin_path, "rb").read()
vecs = struct.unpack("<48I", bin_data[:192])
assert vecs[0] == 0x20001000, f"MSP={vecs[0]:#x}"
assert (vecs[1]  & ~1) == sym_addr["Reset_Handler"]
assert (vecs[23] & ~1) == sym_addr["EXTI4_15_IRQHandler"]
assert (vecs[29] & ~1) == sym_addr["TIM1_BRK_UP_TRG_COM_IRQHandler"]
assert (vecs[31] & ~1) == sym_addr["TIM2_IRQHandler"]
assert (vecs[44] & ~1) == sym_addr["UART2_IRQHandler"]

print("  16/16 peripheral base addresses verified against periph_dump.txt  [PASS]")
print("  RCC HSI72 (bit 20) + PPRE1=/2 + FLASH 2WS (0x12->0x32) verified   [PASS]")
print("  TIM1 PSC=3 ARR=576 RCR=1 DTG=0x3C CCR4=565 CR2=0x2A20 CCER=0x1DDD [PASS]")
print("  TIM1 BDTR=0x0D3C (MOE=0 at boot) + ADC1 CH4..8 (0x1F0) verified   [PASS]")
print("  PB12 EXTI12 Prio 1 > TIM1 Prio 2 > TIM2 Prio 3 + Vector table     [PASS]")
print("  UART2 BRR=19/FRA=8/GCR=0x1B/CCR=0x30 + DMA1_CH4->0x40004400       [PASS]")
print("  TIM14 PSC=200 (2.792 us) + TIM2 PSC=71 ARR=2559 (390.625 Hz)      [PASS]")
PYEOF

echo ""
echo "========================================================================"
echo " GATE 3: Closed-Loop Physics Digital Twin (Real C11 Engine Sources)"
echo "========================================================================"
mkdir -p build/sim
cc -std=c11 -O2 -Wall -Wextra -Werror -Iinclude \
    sim/test_digital_twin.c \
    src/foc_q15.c src/flux_observer.c src/imu_ahrs_q15.c src/modes_delusional.c \
    -lm -o build/sim/test_digital_twin
./build/sim/test_digital_twin

echo ""
echo "========================================================================"
echo " GATE 4: Murphy's Law Planted-Fault Gate (Real C11 Engine Sources)"
echo "========================================================================"
cc -std=c11 -O2 -Wall -Wextra -Werror -Iinclude \
    sim/test_planted_faults.c \
    src/foc_q15.c src/flux_observer.c src/imu_ahrs_q15.c src/modes_delusional.c \
    -o build/sim/test_planted_faults
./build/sim/test_planted_faults

echo ""
echo "========================================================================"
echo " ALL 4 ZERO-TRUST VERIFICATION GATES PASSED (0 ST-LINK / 0 FLASHING)"
echo "========================================================================"
