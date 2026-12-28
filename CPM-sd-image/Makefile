# Build Grant Searle monitor with SjASMPlus
TARGET := cpmboot
SRC    := cpmboot.asm
BUILD  := build

BIN := $(BUILD)/$(TARGET).bin
HEX := $(BUILD)/$(TARGET).hex
LST := $(BUILD)/$(TARGET).lst
SYM := $(BUILD)/$(TARGET).sym

.PHONY: all clean info

all: $(BIN)

$(BUILD):
	mkdir -p $(BUILD)

$(BIN): $(SRC) | $(BUILD)
	sjasmplus \
		--raw=$(BIN) \
		--hex=$(HEX) \
		--lst=$(LST) \
		--sym=$(SYM) \
		--cleanonerror \
		$(SRC)
	echo now go to ROMS directory and splice it in

clean:
	rm -rf $(BUILD)

info:
	@echo "SRC=$(SRC)"
	@echo "BIN=$(BIN)"
	@echo "HEX=$(HEX)"
	@echo "LST=$(LST)"
	@echo "SYM=$(SYM)"

ccp.asm:
	z80dasm --origin=0xD000 --labels --address --source --output=ccp.asm ccp_bdos_cbios.img
