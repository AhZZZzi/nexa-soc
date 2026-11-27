# ==============================================================================
#  NEXA-SoC | UAV AI System-on-Chip
# ------------------------------------------------------------------------------
#  File        : Makefile
#  Description : Builds every firmware of soc/fw with one Makefile.
#                Sources : boot/*.c (bootloader) and tests/*.c (one per block)
#                Shared  : common/start.S, common/link.ld, common/nexa_map.h
#                Output  : build/<name>.elf .bin .hex   (build/ is generated)
#  Usage       : make               build everything
#                make test_cam      build one program
#                make list          show the programs
#                make dump P=test_cam   disassemble one program
#                make clean
#  Notes       : A new test = drop tests/test_xxx.c, it is picked up
#                automatically. Each program has its own .hex file name.
# ==============================================================================
RISCV   ?= riscv64-unknown-elf
CC      := $(RISCV)-gcc
OBJCOPY := $(RISCV)-objcopy
OBJDUMP := $(RISCV)-objdump
SIZE    := $(RISCV)-size

BUILD   := build
TESTS   := $(basename $(notdir $(wildcard tests/*.c)))
PROGS   := boot $(TESTS)

CFLAGS  := -march=rv32imc -mabi=ilp32 -Os -Wall -ffreestanding -nostdlib \
           -nostartfiles -fno-delete-null-pointer-checks -Wno-array-bounds -Icommon
LDFLAGS := -T common/link.ld -Wl,--gc-sections

vpath %.c boot tests

all: $(PROGS:%=$(BUILD)/%.hex)

# "make test_cam" builds build/test_cam.hex
$(PROGS): %: $(BUILD)/%.hex

$(BUILD)/%.elf: %.c common/start.S common/link.ld common/nexa_map.h | $(BUILD)
	$(CC) $(CFLAGS) $(LDFLAGS) common/start.S $< -o $@
	@$(SIZE) $@

$(BUILD)/%.bin: $(BUILD)/%.elf
	$(OBJCOPY) -O binary $< $@

$(BUILD)/%.hex: $(BUILD)/%.bin
	python3 tools/bin2hex.py $< $@
	@echo "  -> $@ ($$(wc -l < $@) words)"

$(BUILD):
	mkdir -p $(BUILD)

list:
	@echo $(PROGS)

dump: $(BUILD)/$(P).elf
	$(OBJDUMP) -d $<

clean:
	rm -rf $(BUILD)

.PHONY: all list dump clean $(PROGS)
.PRECIOUS: $(BUILD)/%.elf $(BUILD)/%.bin