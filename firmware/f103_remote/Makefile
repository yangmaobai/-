# f103_remote 加固版固件：arm-none-eabi-gcc + STM32F10x 标准外设库 v3.5
#   make spl     下载标准外设库（只需一次）
#   make         生成 build/f103_remote.{elf,hex,bin}
#   make test    纯逻辑主机测试（普通 gcc）
#   make sim     整机主循环仿真（Linux/WSL，pthread）
CROSS  ?= arm-none-eabi-
CC      = $(CROSS)gcc
OBJCOPY = $(CROSS)objcopy
SIZE    = $(CROSS)size
SPL    ?= third_party/spl/Libraries
DEV     = $(SPL)/CMSIS/CM3/DeviceSupport/ST/STM32F10x
DRV     = $(SPL)/STM32F10x_StdPeriph_Driver

BUILD   = build
TARGET  = $(BUILD)/f103_remote

SRCS = f103_remote_main.c f103_logic.c \
       $(DEV)/system_stm32f10x.c \
       $(DRV)/src/stm32f10x_gpio.c $(DRV)/src/stm32f10x_rcc.c \
       $(DRV)/src/stm32f10x_tim.c $(DRV)/src/stm32f10x_usart.c $(DRV)/src/misc.c
ASRC = $(DEV)/startup/gcc_ride7/startup_stm32f10x_md.s

MCU     = -mcpu=cortex-m3 -mthumb
DEFS    = -DSTM32F10X_MD -DUSE_STDPERIPH_DRIVER -DHSE_VALUE=8000000
INCS    = -I. -I$(SPL)/CMSIS/CM3/CoreSupport -I$(DEV) -I$(DRV)/inc
CFLAGS  = $(MCU) $(DEFS) $(INCS) -std=gnu99 -Os -g -Wall -ffunction-sections -fdata-sections
LDFLAGS = $(MCU) -T stm32f103c8.ld -nostartfiles --specs=nano.specs --specs=nosys.specs \
          -Wl,--gc-sections -Wl,-Map=$(TARGET).map

OBJS = $(addprefix $(BUILD)/,$(notdir $(SRCS:.c=.o))) $(BUILD)/startup_stm32f10x_md.o
vpath %.c . $(DEV) $(DRV)/src
vpath %.s $(DEV)/startup/gcc_ride7

all: $(TARGET).hex $(TARGET).bin
	$(SIZE) $(TARGET).elf

$(BUILD):
	mkdir -p $@

$(BUILD)/%.o: %.c | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/%.o: %.s | $(BUILD)
	$(CC) $(MCU) -c $< -o $@

$(TARGET).elf: $(OBJS)
	$(CC) $(LDFLAGS) $^ -o $@

$(TARGET).hex: $(TARGET).elf
	$(OBJCOPY) -O ihex $< $@

$(TARGET).bin: $(TARGET).elf
	$(OBJCOPY) -O binary $< $@

spl:
	./fetch_spl.sh

test: | $(BUILD)
	gcc -std=c11 -Wall -Wextra -Werror -pedantic -I. f103_logic.c test_f103_logic.c -o $(BUILD)/test_f103_logic
	$(BUILD)/test_f103_logic

sim: | $(BUILD)
	gcc -std=gnu11 -O1 -pthread -Wall -Wextra -Wno-sign-compare -Werror -Ihost_sim -I. -Dmain=fw_main \
	    host_sim/sim_f103.c f103_logic.c -o $(BUILD)/sim_f103
	$(BUILD)/sim_f103

clean:
	rm -rf $(BUILD)

.PHONY: all spl test sim clean
