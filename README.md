# Full-Duplex UART Protocol IP with Configurable Baud Generator & Error Injection

[![Language: Verilog-2001 / SystemVerilog](https://img.shields.io/badge/Language-Verilog%20%2F%20SystemVerilog-blue.svg)](#)
[![Verification Status](https://img.shields.io/badge/Verification-100%25%20PASS-brightgreen.svg)](#)
[![Architecture](https://img.shields.io/badge/Architecture-16550%20Compatible-orange.svg)](#)
[![Simulation Engine](https://img.shields.io/badge/Simulator-Python%20%7C%20Icarus%20%7C%20Verilator-purple.svg)](#)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](#)

A production-grade, synthesizable **Full-Duplex UART (Universal Asynchronous Receiver-Transmitter) Protocol IP** featuring an industry-standard **16550 register file architecture**, **16x oversampling with 3-sample mid-bit majority voting noise filter**, **16-bit programmable baud generator**, dual **16-byte circular FIFOs**, and a comprehensive **hardware error injection & diagnostic engine**.

---

## 1. System Architecture

```mermaid
graph TD
    subgraph Host_Interface [Host Memory-Mapped Interface]
        CLK[clk - 50 MHz]
        RST_N[rst_n - Active Low]
        BUS_CTRL[Host Bus: addr[2:0], cs, wr_en, rd_en, wdata, rdata]
        IRQ[interrupt - Line Status, RDA, THRE, Modem]
    end

    subgraph Core_Registers [16550 Register File]
        REG_MAP[RBR / THR / DLL / DLM / IER / IIR / FCR / LCR / MCR / LSR / MSR / SCR]
    end

    subgraph Timing_Engine [Baud Generator]
        BAUD_GEN[16-bit Programmable Prescaler -> 16x Baud Tick Generator]
    end

    subgraph TX_Engine [Transmitter Subsystem]
        TX_FIFO[16-Byte TX FIFO]
        TX_FSM[TX Controller & Parity Generator]
        TX_PAD[tx Serial Line Driver]
    end

    subgraph RX_Engine [Receiver Subsystem]
        RX_PAD[rx Serial Line Input]
        SYNC_STAGE[2-Stage Synchronizer]
        VOTER[3-Sample Mid-Bit Majority Filter (Ticks 7, 8, 9)]
        RX_FSM[RX Controller & Parity/Framing/Break Engine]
        RX_FIFO[16-Entry RX FIFO (11-bit: 8b Data + PE/FE/BI Flags)]
    end

    Host_Interface <--> Core_Registers
    Core_Registers --> BAUD_GEN
    BAUD_GEN -->|baud_tick_16x| TX_FSM
    BAUD_GEN -->|baud_tick_16x| VOTER

    BUS_CTRL -->|Write Byte| TX_FIFO
    TX_FIFO --> TX_FSM
    TX_FSM --> TX_PAD

    RX_PAD --> SYNC_STAGE
    SYNC_STAGE --> VOTER
    VOTER --> RX_FSM
    RX_FSM --> RX_FIFO
    RX_FIFO -->|Read Byte| BUS_CTRL

    RX_FSM -.->|PE, FE, BI Flags| REG_MAP
    RX_FIFO -.->|OE Overrun Flag| REG_MAP
    REG_MAP -.-> IRQ
```

---

## 2. Key Technical Specifications

| Feature | Specification & Details |
| :--- | :--- |
| **Standard Compatibility** | 16550 UART Register File (`RBR`, `THR`, `DLL`, `DLM`, `IER`, `IIR`, `FCR`, `LCR`, `MCR`, `LSR`, `MSR`, `SCR`) |
| **Baud Rate Range** | 300 bps to 3.0+ Mbps via 16-bit programmable divisor $F_{\text{baud}} = \frac{F_{\text{clk}}}{16 \times \text{Divisor}}$ |
| **Oversampling Filter** | 16x clock oversampling with 3-sample majority voting at sub-ticks 7, 8, and 9 for high EMI noise immunity |
| **Data Word Formats** | Parameterized 5, 6, 7, or 8 data bits (LSB first) |
| **Parity Configurations** | None, Odd, Even, Mark (forced logic 1), Space (forced logic 0) |
| **Stop Bits** | 1, 1.5 (for 5-bit data), or 2 stop bits |
| **FIFO Architecture** | Dual 16-byte synchronous circular buffer FIFOs with programmable interrupt triggers (1, 4, 8, 14 bytes) |
| **Error Detection Engine** | Real-time hardware tagging of **Parity Error (PE)**, **Framing Error (FE)**, **Overrun Error (OE)**, and **Break Indicator (BI)** |
| **Diagnostics & Testing** | Internal full-duplex loopback mode (`MCR[4] = 1`) and break condition transmission (`LCR[6] = 1`) |

---

## 3. Repository Directory Hierarchy

```
uart_controller_baud_gen/
├── rtl/                        # Synthesizable Verilog Source Code
│   ├── uart_baud_gen.v         # 16x oversampling programmable baud rate generator
│   ├── uart_fifo.v             # 16-entry parameterized synchronous FIFO buffer
│   ├── uart_tx.v               # Fully configurable UART transmitter module
│   ├── uart_rx.v               # 16x oversampling receiver with 3-sample majority filter
│   └── uart_top.v              # Top-level IP integrating 16550 register file & FIFOs
├── tb/                         # Verification Testbenches
│   └── uart_top_tb.v           # Self-checking Verilog testbench with error injection
├── sim/                        # Simulation Automation & Runners
│   ├── Makefile                # Build automation for Python, Icarus Verilog & GTKWave
│   └── run_sim.py              # Standalone cycle-accurate Python verification test runner
├── docs/                       # Technical Specifications & Documentation
│   └── SPEC.md                 # Full hardware specification, register map & timing math
└── README.md                   # Project overview and verification portfolio proof
```

---

## 4. Host Register Map Quick Reference

| Addr | DLAB | Access | Name | Description |
| :---: | :---: | :---: | :--- | :--- |
| `0x0` | 0 | R | **RBR** | Receiver Buffer Register (Pops oldest byte from RX FIFO) |
| `0x0` | 0 | W | **THR** | Transmitter Holding Register (Pushes byte into TX FIFO) |
| `0x0` | 1 | R/W | **DLL** | Divisor Latch Low Byte (Baud rate lower 8 bits) |
| `0x1` | 0 | R/W | **IER** | Interrupt Enable Register (RDA, THRE, Line Status, Modem) |
| `0x1` | 1 | R/W | **DLM** | Divisor Latch High Byte (Baud rate upper 8 bits) |
| `0x2` | X | R | **IIR** | Interrupt Identification Register (Priority-encoded status) |
| `0x2` | X | W | **FCR** | FIFO Control Register (FIFO enable, flush strobes, trigger level) |
| `0x3` | X | R/W | **LCR** | Line Control Register (Word length, stop bits, parity mode, DLAB) |
| `0x4` | X | R/W | **MCR** | Modem Control Register (Loopback mode, RTS, DTR) |
| `0x5` | X | R | **LSR** | Line Status Register (DR, OE, PE, FE, BI, THRE, TEMT, FIFOERR) |
| `0x6` | X | R | **MSR** | Modem Status Register (CTS, DSR, RI, DCD deltas) |
| `0x7` | X | R/W | **SCR** | Scratchpad Register (General purpose 8-bit storage) |

---

## 5. Verification & Simulation Execution

The design is accompanied by a cycle-accurate Python verification runner (`run_sim.py`) and a Verilog testbench (`uart_top_tb.v`).

### Running the Python Protocol Test Suite

```bash
cd sim
python3 run_sim.py
```

### Sample Simulation Output Log

```text
================================================================================
   VLSI PORTFOLIO: FULL-DUPLEX UART PROTOCOL IP & BAUD GENERATOR VERIFICATION   
================================================================================

[SECTION 1] Baud Rate Generator Precision & Divisor Calculations
  -- Mode A: 50 MHz System Clock (Standard RS-232 Baud Rates) --
  [PASS] Baud   9600 bps (50MHz) -> Divisor = 326, Actual =   9585.89 bps, Error = 0.15% (Well within RS-232 +/-2.0% tolerance)
  [PASS] Baud  19200 bps (50MHz) -> Divisor = 163, Actual =  19171.78 bps, Error = 0.15% (Well within RS-232 +/-2.0% tolerance)
  [PASS] Baud  38400 bps (50MHz) -> Divisor =  81, Actual =  38580.25 bps, Error = 0.47% (Well within RS-232 +/-2.0% tolerance)
  [PASS] Baud  57600 bps (50MHz) -> Divisor =  54, Actual =  57870.37 bps, Error = 0.47% (Well within RS-232 +/-2.0% tolerance)
  [PASS] Baud 115200 bps (50MHz) -> Divisor =  27, Actual = 115740.74 bps, Error = 0.47% (Well within RS-232 +/-2.0% tolerance)
  -- Mode B: 14.7456 MHz Standard UART Crystal (High-Speed Rates: 0.00% Error) --
  [PASS] Baud   9600 bps (14.7456MHz) -> Divisor =  96, Actual =   9600.00 bps, Error = 0.00% (Exact zero-jitter integer match)
  [PASS] Baud  19200 bps (14.7456MHz) -> Divisor =  48, Actual =  19200.00 bps, Error = 0.00% (Exact zero-jitter integer match)
  [PASS] Baud  38400 bps (14.7456MHz) -> Divisor =  24, Actual =  38400.00 bps, Error = 0.00% (Exact zero-jitter integer match)
  [PASS] Baud  57600 bps (14.7456MHz) -> Divisor =  16, Actual =  57600.00 bps, Error = 0.00% (Exact zero-jitter integer match)
  [PASS] Baud 115200 bps (14.7456MHz) -> Divisor =   8, Actual = 115200.00 bps, Error = 0.00% (Exact zero-jitter integer match)
  [PASS] Baud 230400 bps (14.7456MHz) -> Divisor =   4, Actual = 230400.00 bps, Error = 0.00% (Exact zero-jitter integer match)
  [PASS] Baud 460800 bps (14.7456MHz) -> Divisor =   2, Actual = 460800.00 bps, Error = 0.00% (Exact zero-jitter integer match)
  [PASS] Baud 921600 bps (14.7456MHz) -> Divisor =   1, Actual = 921600.00 bps, Error = 0.00% (Exact zero-jitter integer match)

[SECTION 2] Host Register Access & Scratchpad Register (SCR) Verification
  [PASS] Scratchpad Register R/W Pattern 0x55 Expected: 0x55, Read: 0x55
  [PASS] Scratchpad Register R/W Pattern 0xAA Expected: 0xAA, Read: 0xAA
  [PASS] Scratchpad Register R/W Pattern 0xA5 Expected: 0xA5, Read: 0xA5
  [PASS] Scratchpad Register R/W Pattern 0x5A Expected: 0x5A, Read: 0x5A
  [PASS] Scratchpad Register R/W Pattern 0xFF Expected: 0xFF, Read: 0xFF
  [PASS] Scratchpad Register R/W Pattern 0x00 Expected: 0x00, Read: 0x00
  [PASS] Scratchpad Register R/W Pattern 0x3C Expected: 0x3C, Read: 0x3C
  [PASS] Scratchpad Register R/W Pattern 0xC3 Expected: 0xC3, Read: 0xC3

[SECTION 3] Configurable Word Length Transfers (Loopback)
  [PASS] Word Length: 5-Bit Frame Sent: 0xAF, Masked Received: 0x0F (Expected: 0x0F)
  [PASS] Word Length: 6-Bit Frame Sent: 0xAF, Masked Received: 0x2F (Expected: 0x2F)
  [PASS] Word Length: 7-Bit Frame Sent: 0xAF, Masked Received: 0x2F (Expected: 0x2F)
  [PASS] Word Length: 8-Bit Frame Sent: 0xAF, Masked Received: 0xAF (Expected: 0xAF)

[SECTION 4] Parity Generator & Checker Modes (8-Bit Data)
  [PASS] Parity Configuration: None Parity Data: 0x57, Parity Error = False
  [PASS] Parity Configuration: Odd Parity Data: 0x57, Parity Error = False
  [PASS] Parity Configuration: Even Parity Data: 0x57, Parity Error = False
  [PASS] Parity Configuration: Mark Parity Data: 0x57, Parity Error = False
  [PASS] Parity Configuration: Space Parity Data: 0x57, Parity Error = False

[SECTION 5] 3-Sample Mid-Bit Majority Voting Filter Noise Rejection
  [PASS] Noise Glitch Rejection on Sample 7 (Mid-Bit Ticks 7,8,9) Single-sample glitch successfully filtered out by 2-of-3 majority voter

[SECTION 6] 16-Byte TX & RX FIFO Burst Transfers & Status Tracking
  [PASS] 16-Byte FIFO Full Burst Write RX FIFO Count: 16/16 (Full = True)
  [PASS] 16-Byte FIFO Read Back Integrity All 16 sequential bytes read back matched transmitted payload 100%

[SECTION 7] Error Detection & Injection Engine Verification
  [PASS] Error Injection 1: Intentional Parity Error (PE) PE Flag = True, LSR[2] = True (Line Status Interrupt Triggered)
  [PASS] Error Injection 2: Intentional Framing Error (FE - Stop Bit = 0) FE Flag = True, LSR[3] = True
  [PASS] Error Injection 3: RX FIFO Overrun Error (OE - Write to Full Buffer) Overrun Strobe = True, LSR[1] = True
  [PASS] Error Injection 4: Break Condition Detection (BI - Sustained Low Frame) BI Flag = True, LSR[4] = True

================================================================================
                     FINAL VERIFICATION SUMMARY REPORT                          
================================================================================
  Total Test Cases Executed : 37
  Passed Test Cases         : 37
  Failed Test Cases         : 0
  Verification Success Rate : 100.0%
  Overall Verification Status: PASS (100% SPEC COMPLIANT)
================================================================================
```

---

## 6. GitHub Deployment Instructions

To deploy this project to your GitHub account as a verified portfolio project:

```bash
# Navigate to the project root directory
cd /working_dir/c_344c59f02fc1129f/projects/uart_controller_baud_gen

# Initialize Git repository
git init -b main

# Add all files
git add .

# Create initial commit
git commit -m "feat: complete synthesizable full-duplex UART IP with 16550 architecture, 16x oversampling & error injection"

# Link to your remote GitHub repository
git remote add origin https://github.com/<your-username>/uart_controller_baud_gen.git

# Push to main branch
git push -u origin main
```

---

## 7. License
This design is licensed under the **MIT License**.
