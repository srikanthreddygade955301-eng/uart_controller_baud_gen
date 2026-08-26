# Full-Duplex UART Protocol IP Specification Document

## 1. Architectural Overview

The **Full-Duplex UART Protocol IP with Configurable Baud Generator & Error Injection** is a synthesizable, industry-standard 16550-compatible Universal Asynchronous Receiver-Transmitter core. Designed for high-reliability embedded system interconnects, FPGA SoC integration, and ASIC verification testbenches, the IP provides robust asynchronous serial communications with extensive hardware error detection, 16-level deep FIFOs, programmable oversampling filtering, and software-controlled error injection capabilities.

```mermaid
graph TB
    subgraph Host_Bus_Interface [Host Bus Interface]
        CLK[clk]
        RST_N[rst_n]
        CS[cs]
        WR_EN[wr_en]
        RD_EN[rd_en]
        ADDR[addr[2:0]]
        WDATA[wdata[7:0]]
        RDATA[rdata[7:0]]
        IRQ[interrupt]
    end

    subgraph Register_File [16550 Host Register File]
        RBR_THR[RBR / THR (0x0)]
        IER_DLM[IER / DLM (0x1)]
        IIR_FCR[IIR / FCR (0x2)]
        LCR[LCR (0x3)]
        MCR[MCR (0x4)]
        LSR[LSR (0x5)]
        MSR[MSR (0x6)]
        SCR[SCR (0x7)]
    end

    subgraph Baud_Rate_Generator [Baud Generator]
        DIV[16-bit Divisor Latch]
        TICK_GEN[16x Oversampling Prescaler]
    end

    subgraph Transmit_Datapath [Transmitter Datapath]
        TX_FIFO[16-Byte TX FIFO]
        TX_FSM[TX Controller & Parity Gen]
        TX_PIN[tx Output Driver]
    end

    subgraph Receive_Datapath [Receiver Datapath]
        RX_SYNC[2-Stage Synchronizer]
        VOTER[3-Sample Mid-Bit Majority Voter]
        RX_FSM[RX Controller & Error Checker]
        RX_FIFO[16-Entry RX FIFO (11-bit: Data + PE/FE/BI)]
    end

    Host_Bus_Interface --> Register_File
    Register_File --> DIV
    DIV --> TICK_GEN
    TICK_GEN -->|baud_tick| TX_FSM
    TICK_GEN -->|baud_tick| VOTER

    WDATA --> TX_FIFO
    TX_FIFO --> TX_FSM
    TX_FSM --> TX_PIN

    RX_PIN[rx Input] --> RX_SYNC
    RX_SYNC --> VOTER
    VOTER --> RX_FSM
    RX_FSM --> RX_FIFO
    RX_FIFO --> RDATA

    RX_FSM -.->|PE / FE / BI| LSR
    RX_FIFO -.->|OE| LSR
    LSR -.-> IRQ
```

---

## 2. Feature Summary

- **Standard Compliance**: Industry-standard National Semiconductor 16550 register compatibility.
- **Baud Rate Precision**: 16-bit programmable fractional/integer prescaler supporting standard rates from 300 bps to 3 Mbps.
- **16x Oversampling Receiver**: High noise-immunity architecture utilizing a 3-sample mid-bit majority voting filter (samples at clock sub-ticks 7, 8, and 9).
- **Flexible Frame Formatting**:
  - Word Length: 5, 6, 7, or 8 data bits (LCR[1:0]).
  - Parity Generation & Checking: None, Odd, Even, Mark (forced 1), and Space (forced 0).
  - Stop Bit Selection: 1, 1.5 (for 5-bit word), or 2 stop bits.
  - Break Condition Control: Software-driven continuous spacing generation on TX line (LCR[6]).
- **Dual 16-Byte FIFOs**:
  - Dedicated 16-byte Transmit FIFO with empty/full status flags.
  - Dedicated 16-entry Receive FIFO storing 8-bit data alongside 3 error status bits (PE, FE, BI).
  - Programmable RX interrupt trigger thresholds (1, 4, 8, or 14 bytes via FCR[7:6]).
- **Multi-Source Error Detection Engine**:
  - **Parity Error (PE)**: Dynamic hardware parity calculation and verification.
  - **Framing Error (FE)**: Detection of missing or corrupted stop bits.
  - **Overrun Error (OE)**: Real-time detection when RX FIFO overflows.
  - **Break Indicator (BI)**: Detection of continuous low signaling across character frame.
- **Diagnostic Loopback Mode**: Internal TX-to-RX and modem control crossbar for self-test and hardware-in-the-loop diagnostics.

---

## 3. Host Register Map

The host interface is accessible via a 3-bit memory-mapped address bus (`addr[2:0]`) with active-high read/write strobes:

| Address | DLAB | Access | Register Name | Description | Reset Value |
| :---: | :---: | :---: | :--- | :--- | :---: |
| `0x0` | 0 | R | **RBR** | Receiver Buffer Register (Reads from RX FIFO) | `0x00` |
| `0x0` | 0 | W | **THR** | Transmitter Holding Register (Writes into TX FIFO) | `0x00` |
| `0x0` | 1 | R/W | **DLL** | Divisor Latch LSB (Baud rate generator lower 8 bits) | `0x00` |
| `0x1` | 0 | R/W | **IER** | Interrupt Enable Register | `0x00` |
| `0x1` | 1 | R/W | **DLM** | Divisor Latch MSB (Baud rate generator upper 8 bits) | `0x00` |
| `0x2` | X | R | **IIR** | Interrupt Identification Register | `0x01` |
| `0x2` | X | W | **FCR** | FIFO Control Register (FIFO enable, flush & trigger) | `0x00` |
| `0x3` | X | R/W | **LCR** | Line Control Register (Frame format, parity, DLAB) | `0x00` |
| `0x4` | X | R/W | **MCR** | Modem Control Register (Loopback, RTS, DTR) | `0x00` |
| `0x5` | X | R | **LSR** | Line Status Register (Error flags, DR, THRE, TEMT) | `0x60` |
| `0x6` | X | R | **MSR** | Modem Status Register (CTS, DSR, RI, DCD) | `0x00` |
| `0x7` | X | R/W | **SCR** | Scratchpad Register (User general-purpose byte) | `0x00` |

---

## 4. Register Bitfield Definitions

### 4.1 Line Control Register (LCR - Address 0x3)
```
  7       6       5       4       3       2       1       0
+-------+-------+-------+-------+-------+-------+-------+-------+
| DLAB  | BREAK | STICK | EVEN  | PAR_EN| STOP  | WLEN1 | WLEN0 |
+-------+-------+-------+-------+-------+-------+-------+-------+
```
- **Bits [1:0] (WLEN)**: Word Length Select
  - `00`: 5 Data Bits
  - `01`: 6 Data Bits
  - `10`: 7 Data Bits
  - `11`: 8 Data Bits
- **Bit 2 (STOP)**: Number of Stop Bits
  - `0`: 1 Stop Bit
  - `1`: 2 Stop Bits (or 1.5 Stop Bits if WLEN = 5)
- **Bit 3 (PAR_EN)**: Parity Enable (`1` = Enabled, `0` = Disabled)
- **Bit 4 (EVEN)**: Even Parity Select (`1` = Even, `0` = Odd)
- **Bit 5 (STICK)**: Stick Parity (`1` = Force Parity bit to `~LCR[4]`)
- **Bit 6 (BREAK)**: Set Break (`1` = Drive TX serial line continuously to 0)
- **Bit 7 (DLAB)**: Divisor Latch Access Bit (`1` = Enable access to DLL and DLM at 0x0 and 0x1)

### 4.2 Line Status Register (LSR - Address 0x5)
```
  7       6       5       4       3       2       1       0
+-------+-------+-------+-------+-------+-------+-------+-------+
| FIFOER| TEMT  | THRE  |  BI   |  FE   |  PE   |  OE   |  DR   |
+-------+-------+-------+-------+-------+-------+-------+-------+
```
- **Bit 0 (DR)**: Data Ready. `1` when RX FIFO contains at least 1 character.
- **Bit 1 (OE)**: Overrun Error. `1` when character arrived while RX FIFO was full.
- **Bit 2 (PE)**: Parity Error. `1` when parity mismatch was detected in received byte.
- **Bit 3 (FE)**: Framing Error. `1` when received stop bit was 0 (invalid framing).
- **Bit 4 (BI)**: Break Indicator. `1` when incoming RX remained 0 for full character frame.
- **Bit 5 (THRE)**: Transmitter Holding Register Empty. `1` when TX FIFO is empty.
- **Bit 6 (TEMT)**: Transmitter Empty. `1` when TX FIFO and shift register are both empty.
- **Bit 7 (FIFOERR)**: Error in RX FIFO. `1` if any character in RX FIFO has PE, FE, or BI.
*(Note: Reading LSR automatically clears sticky OE, PE, FE, and BI flags).*

### 4.3 Interrupt Enable Register (IER - Address 0x1, DLAB=0)
- **Bit 0 (ERBFI)**: Enable Received Data Available Interrupt.
- **Bit 1 (ETBEI)**: Enable Transmitter Holding Register Empty Interrupt.
- **Bit 2 (ELSI)**: Enable Receiver Line Status Interrupt (OE, PE, FE, BI).
- **Bit 3 (EDSSI)**: Enable Modem Status Interrupt.

### 4.4 Interrupt Identification Register (IIR - Address 0x2, Read Only)
- **Bit 0 (IPEND)**: `0` = Interrupt Pending, `1` = No Interrupt Pending.
- **Bits [3:1] (IID)**: Interrupt Priority Code:
  - `3'b011` (Priority 1): Receiver Line Status (OE / PE / FE / BI) -> Cleared by reading LSR.
  - `3'b010` (Priority 2): Received Data Available (FIFO Trigger reached) -> Cleared by reading RBR.
  - `3'b110` (Priority 2): Character Timeout Indication -> Cleared by reading RBR.
  - `3'b001` (Priority 3): THR Empty -> Cleared by reading IIR or writing THR.
  - `3'b000` (Priority 4): Modem Status Change -> Cleared by reading MSR.
- **Bits [7:6]**: `2'b11` indicating 16550 FIFO mode active.

---

## 5. Baud Rate Generator Calculations

The core uses a 16x oversampling prescaler. The divisor calculation formula is:

$$\text{Divisor} = \text{round}\left(\frac{F_{\text{clk}}}{16 \times \text{Baud Rate}}\right)$$

$$\text{Actual Baud Rate} = \frac{F_{\text{clk}}}{16 \times \text{Divisor}}$$

$$\text{Error (\%)} = \left|\frac{\text{Actual Baud Rate} - \text{Target Baud Rate}}{\text{Target Baud Rate}}\right| \times 100$$

### Divisor Lookup Table (50 MHz vs 14.7456 MHz Crystal)

| Target Baud (bps) | 50 MHz Divisor | 50 MHz Actual (bps) | 50 MHz Error (%) | 14.7456 MHz Divisor | 14.7456 MHz Actual (bps) | 14.7456 MHz Error (%) |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **9600** | 326 | 9,585.89 | 0.15% | 96 | 9,600.00 | **0.00%** |
| **19200** | 163 | 19,171.78 | 0.15% | 48 | 19,200.00 | **0.00%** |
| **38400** | 81 | 38,580.25 | 0.47% | 24 | 38,400.00 | **0.00%** |
| **57600** | 54 | 57,870.37 | 0.47% | 16 | 57,600.00 | **0.00%** |
| **115200** | 27 | 115,740.74 | 0.47% | 8 | 115,200.00 | **0.00%** |
| **230400** | 14 | 223,214.29 | 3.12% | 4 | 230,400.00 | **0.00%** |
| **460800** | 7 | 446,428.57 | 3.12% | 2 | 460,800.00 | **0.00%** |
| **921600** | 3 | 1,041,666.67 | 13.0% | 1 | 921,600.00 | **0.00%** |

---

## 6. Receiver 16x Oversampling & 3-Sample Majority Voting

To ensure industrial-grade noise immunity against high-frequency line glitches, electromagnetic interference (EMI), and ground bounces, the UART receiver implements an oversampling pipeline:

```
Baud Tick (16x):  0  1  2  3  4  5  6  7  8  9 10 11 12 13 14 15
Bit Window:      [-------- Nominal Bit Duration (16 Ticks) --------]
Sampling Window:                        [S7|S8|S9]
                                         ^  ^  ^
                                         |  |  |
                               3-Sample Mid-Bit Majority Vote:
                     Voted = (S7 & S8) | (S8 & S9) | (S7 & S9)
```

1. **Start Bit Detection**: Upon detecting a falling edge on `rx_sync2`, the receiver enters `STATE_START` and resets its 16x sub-tick counter.
2. **Mid-Bit Sample Capture**: At sub-ticks 7, 8, and 9, three consecutive samples (`sample_7`, `sample_8`, `sample_9`) are registered into dedicated flip-flops.
3. **Boolean Majority Evaluation**: At sub-tick 15, the voted logic level is determined using the 2-out-of-3 majority function.
4. **False Start Glitch Rejection**: If the voted start bit is `1'b1`, the receiver identifies the transition as a noise glitch and immediately returns to `STATE_IDLE` without corrupting FIFO contents.

---

## 7. State Machine Transition Diagrams

### 7.1 Transmitter Finite State Machine (TX FSM)

```mermaid
stateDiagram-v2
    [*] --> STATE_IDLE
    STATE_IDLE --> STATE_START : tx_start == 1 (Load Shift Reg & Calc Parity)
    STATE_START --> STATE_DATA : tick_count == 15 (Start bit = 0 sent)
    STATE_DATA --> STATE_DATA : tick_count == 15 & bit_index < num_bits
    STATE_DATA --> STATE_PARITY : tick_count == 15 & bit_index == num_bits & parity_en == 1
    STATE_DATA --> STATE_STOP : tick_count == 15 & bit_index == num_bits & parity_en == 0
    STATE_PARITY --> STATE_STOP : tick_count == 15 (Parity bit sent)
    STATE_STOP --> STATE_IDLE : tick_count >= stop_ticks (Assert tx_done pulse)
```

### 7.2 Receiver Finite State Machine (RX FSM)

```mermaid
stateDiagram-v2
    [*] --> STATE_IDLE
    STATE_IDLE --> STATE_START : rx_sync falling edge (rx == 0)
    STATE_START --> STATE_DATA : tick_count == 15 & voted_start == 0 (Valid Start)
    STATE_START --> STATE_IDLE : tick_count == 15 & voted_start == 1 (False Start Glitch)
    STATE_DATA --> STATE_DATA : tick_count == 15 & bit_index < num_bits (Sample & Shift)
    STATE_DATA --> STATE_PARITY : tick_count == 15 & bit_index == num_bits & parity_en == 1
    STATE_DATA --> STATE_STOP : tick_count == 15 & bit_index == num_bits & parity_en == 0
    STATE_PARITY --> STATE_STOP : tick_count == 15 (Check received vs expected parity)
    STATE_STOP --> STATE_IDLE : tick_count == 15 (Check stop bit == 1, PE, FE, BI, push RX FIFO)
```
