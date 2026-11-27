CC      := arm-none-eabi-gcc
OBJCOPY := arm-none-eabi-objcopy
SIZE    := arm-none-eabi-size

BUILD_DIR := out
ELF       := $(BUILD_DIR)/grblhal.elf
BIN       := $(BUILD_DIR)/grblhal.bin

GRBL_DIR  := ../..
CMSIS_INC := ../../../cmsis/include
CMSIS_DRV := ../../../cmsis/drivers

CFLAGS := -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 \
          -Os -Wall -Wno-unused-parameter -ffunction-sections -fdata-sections \
          -DNDEBUG -DOVERRIDE_MY_MACHINE -I. -I$(GRBL_DIR) -I$(CMSIS_INC)

LDFLAGS := -T linker.ld --specs=nano.specs --specs=nosys.specs \
           -nostartfiles -Wl,--gc-sections

GRBL_SRCS := \
	$(GRBL_DIR)/alarms.c \
	$(GRBL_DIR)/canbus.c \
	$(GRBL_DIR)/coolant_control.c \
	$(GRBL_DIR)/crc.c \
	$(GRBL_DIR)/crossbar.c \
	$(GRBL_DIR)/errors.c \
	$(GRBL_DIR)/gcode.c \
	$(GRBL_DIR)/grbllib.c \
	$(GRBL_DIR)/ioports.c \
	$(GRBL_DIR)/machine_limits.c \
	$(GRBL_DIR)/messages.c \
	$(GRBL_DIR)/modbus.c \
	$(GRBL_DIR)/motion_control.c \
	$(GRBL_DIR)/ngc_expr.c \
	$(GRBL_DIR)/ngc_flowctrl.c \
	$(GRBL_DIR)/ngc_params.c \
	$(GRBL_DIR)/nuts_bolts.c \
	$(GRBL_DIR)/nvs_buffer.c \
	$(GRBL_DIR)/override.c \
	$(GRBL_DIR)/pid.c \
	$(GRBL_DIR)/planner.c \
	$(GRBL_DIR)/probe.c \
	$(GRBL_DIR)/protocol.c \
	$(GRBL_DIR)/regex.c \
	$(GRBL_DIR)/report.c \
	$(GRBL_DIR)/settings.c \
	$(GRBL_DIR)/sleep.c \
	$(GRBL_DIR)/spindle_control.c \
	$(GRBL_DIR)/state_machine.c \
	$(GRBL_DIR)/stepper.c \
	$(GRBL_DIR)/stream.c \
	$(GRBL_DIR)/strutils.c \
	$(GRBL_DIR)/system.c \
	$(GRBL_DIR)/tool_change.c \
	$(GRBL_DIR)/utf8.c \
	$(GRBL_DIR)/vfs.c

DRV_SRCS := \
	startup.c \
	driver.c \
	$(CMSIS_DRV)/gpio_imx.c

SRCS := $(GRBL_SRCS) $(DRV_SRCS)
OBJS := $(patsubst %.c,$(BUILD_DIR)/%.o,$(notdir $(SRCS)))

vpath %.c . $(GRBL_DIR) $(CMSIS_DRV)

.PHONY: all build upload bridge install-bridge clean

all: build

build: $(BIN)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/%.o: %.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(ELF): $(OBJS) linker.ld
	$(CC) $(CFLAGS) $(OBJS) $(LDFLAGS) -lm -o $@
	$(SIZE) $@

$(BIN): $(ELF)
	$(OBJCOPY) -O binary $< $@

bridge: grbl_bridge.c shm_stream.h
	gcc -O2 -Wall grbl_bridge.c -o $(BUILD_DIR)/grbl_bridge

install-bridge: bridge
	sudo install -o root -g dialout -m 4750 $(BUILD_DIR)/grbl_bridge /usr/local/bin/grbl_bridge

UPLOAD_TIMEOUT ?= 45

upload: $(BIN)
	timeout $(UPLOAD_TIMEOUT) udooneo-m4uploader $(BIN)

clean:
	rm -rf $(BUILD_DIR)
