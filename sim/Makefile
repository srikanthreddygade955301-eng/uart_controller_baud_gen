#===============================================================================
# Makefile for UART Protocol IP Simulation and Verification
# Supports: Icarus Verilog (iverilog/vvp), Python Protocol Runner, Verilator, VCS
#===============================================================================

RTL_DIR = ../rtl
TB_DIR  = ../tb
SIM_DIR = .
DOC_DIR = ../docs

RTL_SRCS = $(RTL_DIR)/uart_baud_gen.v \
           $(RTL_DIR)/uart_fifo.v \
           $(RTL_DIR)/uart_tx.v \
           $(RTL_DIR)/uart_rx.v \
           $(RTL_DIR)/uart_top.v

TB_SRCS  = $(TB_DIR)/uart_top_tb.v

OUT_EXEC = uart_sim.vvp
VCD_FILE = uart_waves.vcd

.PHONY: all sim sim_py clean view help

all: sim_py

help:
	@echo "------------------------------------------------------------------"
	@echo " UART IP Makefile Targets:"
	@echo "   make sim_py  : Run complete Python standalone verification suite"
	@echo "   make sim     : Compile and run Verilog simulation using iverilog/vvp"
	@echo "   make view    : Open GTKWave to inspect generated VCD waveforms"
	@echo "   make clean   : Remove simulation executables, logs, and VCD dumps"
	@echo "------------------------------------------------------------------"

sim_py:
	@echo "[SIM] Executing Python protocol verification runner..."
	python3 run_sim.py

sim: $(RTL_SRCS) $(TB_SRCS)
	@if command -v iverilog >/dev/null 2>&1; then \
		echo "[IVERILOG] Compiling RTL and Testbench..."; \
		iverilog -g2012 -o $(OUT_EXEC) -I$(RTL_DIR) $(RTL_SRCS) $(TB_SRCS); \
		echo "[VVP] Running simulation..."; \
		vvp $(OUT_EXEC); \
	else \
		echo "[NOTE] iverilog not found in system PATH. Falling back to Python cycle-accurate test runner:"; \
		python3 run_sim.py; \
	fi

view:
	@if [ -f $(VCD_FILE) ]; then \
		gtkwave $(VCD_FILE) & \
	else \
		echo "[ERROR] Waveform file $(VCD_FILE) not found. Run 'make sim' first."; \
	fi

clean:
	rm -f $(OUT_EXEC) $(VCD_FILE) *.log *.dump
