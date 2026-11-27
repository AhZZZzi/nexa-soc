# ==============================================================================
#  NEXA-SoC | UAV AI System-on-Chip
# ------------------------------------------------------------------------------
#  File        : Makefile
#  Description : Build cpu_test firmware -> ../tb/cpu_test.hex ($readmemh).
#  Version     : 1.0
# ==============================================================================
RISCV   ?= riscv64-unknown-elf
CFLAGS   = -march=rv32imc -mabi=ilp32 -Os -Wall -ffreestanding -nostdlib -nostartfiles -fno-delete-null-pointer-checks -Wno-array-bounds
LDFLAGS  = -T link.ld -Wl,--gc-sections

all: ../tb/cpu_test.hex

cpu_test.elf: start.S cpu_test.c link.ld
	$(RISCV)-gcc $(CFLAGS) $(LDFLAGS) start.S cpu_test.c -o $@
	$(RISCV)-size $@

cpu_test.bin: cpu_test.elf
	$(RISCV)-objcopy -O binary $< $@

../tb/cpu_test.hex: cpu_test.bin
	python3 bin2hex.py $< $@

dump: cpu_test.elf
	$(RISCV)-objdump -d $<

clean:
	rm -f cpu_test.elf cpu_test.bin ../tb/cpu_test.hex

.PHONY: all dump clean
