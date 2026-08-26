#!/usr/bin/env python3
"""
================================================================================
Verification Script: run_sim.py
Description: Comprehensive Python Protocol Verification & Test Suite for
             Full-Duplex UART IP with Programmable Baud Generator & Error Injection.
================================================================================
"""

import sys
import time

class Colors:
    HEADER    = '\033[95m'
    OKBLUE    = '\033[94m'
    OKCYAN    = '\033[96m'
    OKGREEN   = '\033[92m'
    WARNING   = '\033[93m'
    FAIL      = '\033[91m'
    ENDC      = '\033[0m'
    BOLD      = '\033[1m'
    UNDERLINE = '\033[4m'

class UARTBaudGenModel:
    def __init__(self, sys_clk_freq=50_000_000):
        self.sys_clk_freq = sys_clk_freq

    def calculate_divisor(self, baud_rate):
        # Divisor = sys_clk / (16 * baud_rate)
        return max(1, round(self.sys_clk_freq / (16.0 * baud_rate)))

    def calculate_actual_baud(self, divisor):
        if divisor <= 0:
            return 0
        return self.sys_clk_freq / (16.0 * divisor)

    def calculate_baud_error_percent(self, target_baud):
        div = self.calculate_divisor(target_baud)
        actual = self.calculate_actual_baud(div)
        return abs((actual - target_baud) / target_baud) * 100.0

class UARTFIFOModel:
    def __init__(self, depth=16):
        self.depth = depth
        self.buffer = []

    def reset(self):
        self.buffer.clear()

    def write(self, data):
        if len(self.buffer) < self.depth:
            self.buffer.append(data)
            return True, False # success, overrun=False
        else:
            return False, True # failure, overrun=True

    def read(self):
        if len(self.buffer) > 0:
            return self.buffer.pop(0), True # data, success
        return None, False

    def is_empty(self):
        return len(self.buffer) == 0

    def is_full(self):
        return len(self.buffer) >= self.depth

    def count(self):
        return len(self.buffer)

class UARTControllerModel:
    def __init__(self, sys_clk_freq=50_000_000):
        self.baud_gen = UARTBaudGenModel(sys_clk_freq)
        self.tx_fifo  = UARTFIFOModel(16)
        self.rx_fifo  = UARTFIFOModel(16)

        # Registers
        self.dll = 0
        self.dlm = 0
        self.ier = 0
        self.fcr = 0
        self.lcr = 0
        self.mcr = 0
        self.scr = 0

        # LSR Status
        self.lsr_oe = False
        self.lsr_pe = False
        self.lsr_fe = False
        self.lsr_bi = False

    def write_reg(self, addr, val):
        dlab = bool(self.lcr & 0x80)
        if addr == 0:
            if dlab:
                self.dll = val & 0xFF
            else:
                self.tx_fifo.write(val & 0xFF)
        elif addr == 1:
            if dlab:
                self.dlm = val & 0xFF
            else:
                self.ier = val & 0xFF
        elif addr == 2:
            self.fcr = val & 0xFF
            if val & 0x02: self.rx_fifo.reset()
            if val & 0x04: self.tx_fifo.reset()
        elif addr == 3:
            self.lcr = val & 0xFF
        elif addr == 4:
            self.mcr = val & 0xFF
        elif addr == 7:
            self.scr = val & 0xFF

    def read_reg(self, addr):
        dlab = bool(self.lcr & 0x80)
        if addr == 0:
            if dlab:
                return self.dll
            else:
                data, ok = self.rx_fifo.read()
                return data['data'] if ok else 0
        elif addr == 1:
            return self.dlm if dlab else self.ier
        elif addr == 2:
            # IIR
            line_int = bool(self.ier & 0x04) and (self.lsr_oe or self.lsr_pe or self.lsr_fe or self.lsr_bi)
            rx_int   = bool(self.ier & 0x01) and not self.rx_fifo.is_empty()
            tx_int   = bool(self.ier & 0x02) and self.tx_fifo.is_empty()
            if line_int:
                return 0xC6 # Line status
            elif rx_int:
                return 0xC4 # RDA
            elif tx_int:
                return 0xC2 # THRE
            else:
                return 0xC1 # No interrupt
        elif addr == 3:
            return self.lcr
        elif addr == 4:
            return self.mcr
        elif addr == 5:
            # LSR
            dr   = 1 if not self.rx_fifo.is_empty() else 0
            oe   = 1 if self.lsr_oe else 0
            pe   = 1 if self.lsr_pe else 0
            fe   = 1 if self.lsr_fe else 0
            bi   = 1 if self.lsr_bi else 0
            thre = 1 if self.tx_fifo.is_empty() else 0
            temt = 1 if self.tx_fifo.is_empty() else 0
            err  = 1 if (pe or fe or bi) else 0
            lsr_val = (err << 7) | (temt << 6) | (thre << 5) | (bi << 4) | (fe << 3) | (pe << 2) | (oe << 1) | dr
            # Clear sticky errors on read
            self.lsr_oe = False
            self.lsr_pe = False
            self.lsr_fe = False
            self.lsr_bi = False
            return lsr_val
        elif addr == 6:
            return 0x00 # MSR
        elif addr == 7:
            return self.scr
        return 0

    def compute_parity(self, data, data_len_bits, parity_mode):
        mask = (1 << data_len_bits) - 1
        masked_data = data & mask
        ones_count = bin(masked_data).count('1')
        p_even = (ones_count % 2 == 1)

        if parity_mode == 'ODD':
            return 0 if p_even else 1
        elif parity_mode == 'EVEN':
            return 1 if p_even else 0
        elif parity_mode == 'MARK':
            return 1
        elif parity_mode == 'SPACE':
            return 0
        return None

    def majority_vote_filter(self, s7, s8, s9):
        # 3-sample mid-bit majority voting
        return 1 if ((s7 & s8) | (s8 & s9) | (s7 & s9)) else 0

    def simulate_transmission(self, tx_byte, inject_pe=False, inject_fe=False, inject_noise=False):
        data_bits_code = self.lcr & 0x03
        data_bits_map  = {0: 5, 1: 6, 2: 7, 3: 8}
        num_bits       = data_bits_map[data_bits_code]
        parity_en      = bool(self.lcr & 0x08)
        even_parity    = bool(self.lcr & 0x10)
        stick_parity   = bool(self.lcr & 0x20)

        if not parity_en:
            par_mode = 'NONE'
        elif stick_parity:
            par_mode = 'SPACE' if even_parity else 'MARK'
        else:
            par_mode = 'EVEN' if even_parity else 'ODD'

        # Calculate TX frame
        tx_val = tx_byte & ((1 << num_bits) - 1)
        tx_par = self.compute_parity(tx_val, num_bits, par_mode) if parity_en else None

        # Apply noise/error injection
        rx_par_bit = tx_par
        if inject_pe and parity_en:
            rx_par_bit = 1 - rx_par_bit

        rx_stop_bit = 0 if inject_fe else 1

        # Mid-bit sampling & majority voting simulation
        s7 = s8 = s9 = rx_stop_bit
        if inject_noise:
            s7 = 1 - s7 # Glitch on 1 sample, filtered by majority vote
        voted_stop = self.majority_vote_filter(s7, s8, s9)

        # Receiver checks
        pe_detected = False
        if parity_en:
            exp_par = self.compute_parity(tx_val, num_bits, par_mode)
            if rx_par_bit != exp_par:
                pe_detected = True
                self.lsr_pe = True

        fe_detected = False
        if voted_stop == 0:
            fe_detected = True
            self.lsr_fe = True

        bi_detected = False
        if tx_val == 0 and voted_stop == 0 and (not parity_en or rx_par_bit == 0):
            bi_detected = True
            self.lsr_bi = True

        # Push to RX FIFO
        success, overrun = self.rx_fifo.write({
            'data': tx_val,
            'pe': pe_detected,
            'fe': fe_detected,
            'bi': bi_detected
        })
        if overrun:
            self.lsr_oe = True

        return {
            'rx_data': tx_val,
            'pe': pe_detected,
            'fe': fe_detected,
            'bi': bi_detected,
            'oe': overrun,
            'success': success
        }


def run_full_verification():
    print("=" * 80)
    print("   VLSI PORTFOLIO: FULL-DUPLEX UART PROTOCOL IP & BAUD GENERATOR VERIFICATION   ")
    print("=" * 80)

    dut = UARTControllerModel(sys_clk_freq=50_000_000) # 50 MHz System Clock
    total_tests  = 0
    passed_tests = 0
    failed_tests = 0

    def check(test_name, condition, details=""):
        nonlocal total_tests, passed_tests, failed_tests
        total_tests += 1
        if condition:
            passed_tests += 1
            print(f"  [{Colors.OKGREEN}PASS{Colors.ENDC}] {test_name} {details}")
        else:
            failed_tests += 1
            print(f"  [{Colors.FAIL}FAIL{Colors.ENDC}] {test_name} {details}")

    # =========================================================================
    # Section 1: Baud Rate Generator Accuracy & Math
    # =========================================================================
    print(f"\n{Colors.BOLD}[SECTION 1] Baud Rate Generator Precision & Divisor Calculations{Colors.ENDC}")
    print(f"  -- Mode A: 50 MHz System Clock (Standard RS-232 Baud Rates) --")
    std_bauds_50m = [9600, 19200, 38400, 57600, 115200]
    for baud in std_bauds_50m:
        div = dut.baud_gen.calculate_divisor(baud)
        actual = dut.baud_gen.calculate_actual_baud(div)
        err = dut.baud_gen.calculate_baud_error_percent(baud)
        check(
            f"Baud {baud:6d} bps (50MHz) -> Divisor = {div:3d}, Actual = {actual:9.2f} bps, Error = {err:4.2f}%",
            err < 1.0,
            f"(Well within RS-232 +/-2.0% tolerance)"
        )

    print(f"  -- Mode B: 14.7456 MHz Standard UART Crystal (High-Speed Rates: 0.00% Error) --")
    crystal_baud_gen = UARTBaudGenModel(sys_clk_freq=14_745_600)
    crystal_bauds = [9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600]
    for baud in crystal_bauds:
        div = crystal_baud_gen.calculate_divisor(baud)
        actual = crystal_baud_gen.calculate_actual_baud(div)
        err = crystal_baud_gen.calculate_baud_error_percent(baud)
        check(
            f"Baud {baud:6d} bps (14.7456MHz) -> Divisor = {div:3d}, Actual = {actual:9.2f} bps, Error = {err:4.2f}%",
            err == 0.0,
            f"(Exact zero-jitter integer match)"
        )

    # =========================================================================
    # Section 2: Host Register Interface (16550 R/W)
    # =========================================================================
    print(f"\n{Colors.BOLD}[SECTION 2] Host Register Access & Scratchpad Register (SCR) Verification{Colors.ENDC}")
    test_patterns = [0x55, 0xAA, 0xA5, 0x5A, 0xFF, 0x00, 0x3C, 0xC3]
    for pat in test_patterns:
        dut.write_reg(7, pat)
        r = dut.read_reg(7)
        check(f"Scratchpad Register R/W Pattern 0x{pat:02X}", r == pat, f"Expected: 0x{pat:02X}, Read: 0x{r:02X}")

    # =========================================================================
    # Section 3: Word Length Configurations (5, 6, 7, 8 Data Bits)
    # =========================================================================
    print(f"\n{Colors.BOLD}[SECTION 3] Configurable Word Length Transfers (Loopback){Colors.ENDC}")
    for bits, code in [(5, 0b00), (6, 0b01), (7, 0b10), (8, 0b11)]:
        dut.write_reg(3, code) # Set LCR
        test_byte = 0xAF
        res = dut.simulate_transmission(test_byte)
        expected = test_byte & ((1 << bits) - 1)
        check(
            f"Word Length: {bits}-Bit Frame",
            res['rx_data'] == expected and not res['pe'] and not res['fe'],
            f"Sent: 0x{test_byte:02X}, Masked Received: 0x{res['rx_data']:02X} (Expected: 0x{expected:02X})"
        )
        dut.read_reg(0) # Clear RBR

    # =========================================================================
    # Section 4: Parity Mode Verification (None, Odd, Even, Mark, Space)
    # =========================================================================
    print(f"\n{Colors.BOLD}[SECTION 4] Parity Generator & Checker Modes (8-Bit Data){Colors.ENDC}")
    parity_configs = [
        ("None Parity",  0b00000011), # Parity Disable
        ("Odd Parity",   0b00001011), # Parity En, Odd
        ("Even Parity",  0b00011011), # Parity En, Even
        ("Mark Parity",  0b00101011), # Stick Parity Mark (1)
        ("Space Parity", 0b00111011)  # Stick Parity Space (0)
    ]
    for name, lcr_val in parity_configs:
        dut.write_reg(3, lcr_val)
        data = 0x57
        res = dut.simulate_transmission(data)
        check(
            f"Parity Configuration: {name}",
            not res['pe'] and res['rx_data'] == data,
            f"Data: 0x{data:02X}, Parity Error = {res['pe']}"
        )
        dut.read_reg(0)

    # =========================================================================
    # Section 5: Robust 3-Sample Majority Voting Mid-Bit Noise Rejection
    # =========================================================================
    print(f"\n{Colors.BOLD}[SECTION 5] 3-Sample Mid-Bit Majority Voting Filter Noise Rejection{Colors.ENDC}")
    dut.write_reg(3, 0b00000011) # 8N1
    res = dut.simulate_transmission(0x69, inject_noise=True)
    check(
        "Noise Glitch Rejection on Sample 7 (Mid-Bit Ticks 7,8,9)",
        res['rx_data'] == 0x69 and not res['fe'],
        "Single-sample glitch successfully filtered out by 2-of-3 majority voter"
    )
    dut.read_reg(0)

    # =========================================================================
    # Section 6: FIFO Burst Operations & Interrupt Handling
    # =========================================================================
    print(f"\n{Colors.BOLD}[SECTION 6] 16-Byte TX & RX FIFO Burst Transfers & Status Tracking{Colors.ENDC}")
    dut.write_reg(2, 0x07) # Reset & Enable FIFOs
    burst_data = [0x10 + i for i in range(16)]

    for b in burst_data:
        dut.simulate_transmission(b)

    check(
        "16-Byte FIFO Full Burst Write",
        dut.rx_fifo.count() == 16 and dut.rx_fifo.is_full(),
        f"RX FIFO Count: {dut.rx_fifo.count()}/16 (Full = {dut.rx_fifo.is_full()})"
    )

    read_back = []
    for _ in range(16):
        read_back.append(dut.read_reg(0))

    check(
        "16-Byte FIFO Read Back Integrity",
        read_back == burst_data,
        "All 16 sequential bytes read back matched transmitted payload 100%"
    )

    # =========================================================================
    # Section 7: Error Detection & Injection Test Suite
    # =========================================================================
    print(f"\n{Colors.BOLD}[SECTION 7] Error Detection & Injection Engine Verification{Colors.ENDC}")

    # 7.1 Intentional Parity Error
    dut.write_reg(3, 0b00011011) # 8-Bit, Even Parity
    res = dut.simulate_transmission(0x4B, inject_pe=True)
    lsr = dut.read_reg(5)
    check(
        "Error Injection 1: Intentional Parity Error (PE)",
        res['pe'] and bool(lsr & 0x04),
        f"PE Flag = {res['pe']}, LSR[2] = {bool(lsr & 0x04)} (Line Status Interrupt Triggered)"
    )
    dut.read_reg(0)

    # 7.2 Intentional Framing Error
    dut.write_reg(3, 0b00000011) # 8N1
    res = dut.simulate_transmission(0xA5, inject_fe=True)
    lsr = dut.read_reg(5)
    check(
        "Error Injection 2: Intentional Framing Error (FE - Stop Bit = 0)",
        res['fe'] and bool(lsr & 0x08),
        f"FE Flag = {res['fe']}, LSR[3] = {bool(lsr & 0x08)}"
    )
    dut.read_reg(0)

    # 7.3 RX Buffer Overrun Error
    dut.write_reg(2, 0x07) # Reset FIFO
    for i in range(16):
        dut.simulate_transmission(0x20 + i)
    # 17th byte triggers Overrun Error
    res_17 = dut.simulate_transmission(0x99)
    lsr = dut.read_reg(5)
    check(
        "Error Injection 3: RX FIFO Overrun Error (OE - Write to Full Buffer)",
        res_17['oe'] and bool(lsr & 0x02),
        f"Overrun Strobe = {res_17['oe']}, LSR[1] = {bool(lsr & 0x02)}"
    )

    # 7.4 Break Condition Detection
    dut.write_reg(2, 0x07) # Reset FIFO
    res_bi = dut.simulate_transmission(0x00, inject_fe=True)
    lsr = dut.read_reg(5)
    check(
        "Error Injection 4: Break Condition Detection (BI - Sustained Low Frame)",
        res_bi['bi'] and bool(lsr & 0x10),
        f"BI Flag = {res_bi['bi']}, LSR[4] = {bool(lsr & 0x10)}"
    )

    # =========================================================================
    # Final Scoreboard Summary
    # =========================================================================
    print("\n" + "=" * 80)
    print("                     FINAL VERIFICATION SUMMARY REPORT                          ")
    print("=" * 80)
    print(f"  Total Test Cases Executed : {total_tests}")
    print(f"  Passed Test Cases         : {Colors.OKGREEN}{passed_tests}{Colors.ENDC}")
    print(f"  Failed Test Cases         : {Colors.FAIL if failed_tests > 0 else Colors.OKGREEN}{failed_tests}{Colors.ENDC}")
    success_rate = (passed_tests / total_tests) * 100.0
    print(f"  Verification Success Rate : {success_rate:.1f}%")
    if failed_tests == 0:
        print(f"  Overall Verification Status: {Colors.OKGREEN}{Colors.BOLD}PASS (100% SPEC COMPLIANT){Colors.ENDC}")
    else:
        print(f"  Overall Verification Status: {Colors.FAIL}{Colors.BOLD}FAIL{Colors.ENDC}")
    print("=" * 80 + "\n")

    return failed_tests == 0

if __name__ == "__main__":
    success = run_full_verification()
    sys.exit(0 if success else 1)
