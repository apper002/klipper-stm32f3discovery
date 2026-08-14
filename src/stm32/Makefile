# STM32F303-specific build rules for Klipper 0.13.0.
# Target: STM32F303VC (STM32F303xC). Uses the bundled STM32F3 headers.

CROSS_PREFIX=arm-none-eabi-

# Override this when using another STM32Cube F3 installation.
dirs-y += src/stm32 src/generic lib/fast-hash lib/stm32f3

MCU := $(shell echo $(CONFIG_MCU))
MCU_UPPER := $(shell echo $(CONFIG_MCU) | tr a-z A-Z | tr X x)

CFLAGS += $(CFLAGS-y)
CFLAGS += -mcpu=cortex-m4 -mthumb
CFLAGS += -mfpu=fpv4-sp-d16 -mfloat-abi=hard
CFLAGS += -D$(MCU_UPPER)
CFLAGS += -Ilib/stm32f3/include
CFLAGS += -Ilib/cmsis-core -Ilib/fast-hash

CFLAGS_klipper.elf += -nostdlib -lgcc -lc_nano
CFLAGS_klipper.elf += -T $(OUT)src/generic/armcm_link.ld
$(OUT)src/generic/armcm_link.ld: src/generic/armcm_link.lds.S $(OUT)autoconf.h
	@echo "  Preprocessing $@"
	$(Q)mkdir -p $(dir $@)
	$(Q)$(CPP) -I$(OUT) -P -MD -MT $@ $< -o $@

$(OUT)klipper.elf: $(OUT)src/generic/armcm_link.ld

src-y += stm32/watchdog.c stm32/clockline.c stm32/dfu_reboot.c
src-y += ../lib/stm32f3/system_stm32f3xx.c
src-y += generic/crc16_ccitt.c
src-y += generic/armcm_boot.c generic/armcm_irq.c generic/armcm_reset.c
src-y += stm32/stm32f3.c

timer-src-y := generic/armcm_timer.c
gpio-src-y := stm32/gpio.c stm32/gpioperiph.c
src-y += $(timer-src-y) $(gpio-src-y)

adc-src-y := stm32/stm32f3_adc.c
src-$(CONFIG_HAVE_GPIO_ADC) += $(adc-src-y)

src-$(CONFIG_WANT_SPI) += stm32/spi.c
src-$(CONFIG_WANT_I2C) += stm32/i2c.c

serial-src-y := stm32/stm32f3_serial.c
src-$(CONFIG_SERIAL) += $(serial-src-y) generic/serial_irq.c

usb-src-$(CONFIG_HAVE_STM32_USBFS) := stm32/usbfs.c
src-$(CONFIG_USBSERIAL) += $(usb-src-y) stm32/chipid.c generic/usb_cdc.c

canbus-src-y := generic/canserial.c ../lib/fast-hash/fasthash.c
canbus-src-$(CONFIG_HAVE_STM32_CANBUS) += stm32/can.c
src-$(CONFIG_CANSERIAL) += $(canbus-src-y) generic/canbus.c stm32/chipid.c
src-$(CONFIG_USBCANBUS) += $(usb-src-y) $(canbus-src-y)
src-$(CONFIG_USBCANBUS) += stm32/chipid.c generic/usb_canbus.c

src-$(CONFIG_HAVE_GPIO_HARD_PWM) += stm32/hard_pwm.c

target-y += $(OUT)klipper.bin

$(OUT)klipper.bin: $(OUT)klipper.elf
	@echo "  Creating bin file $@"
	$(Q)$(OBJCOPY) -O binary $< $@

lib/hidflash/hid-flash:
	@echo "  Building hid-flash"
	$(Q)make -C lib/hidflash

flash: $(OUT)klipper.bin lib/hidflash/hid-flash
	@echo "  Flashing $< to $(FLASH_DEVICE)"
	$(Q)$(PYTHON) ./scripts/flash_usb.py -t $(CONFIG_MCU) -d "$(FLASH_DEVICE)" -s "$(CONFIG_FLASH_APPLICATION_ADDRESS)" $(if $(NOSUDO),--no-sudo) $(OUT)klipper.bin

serialflash: $(OUT)klipper.bin
	@echo "  Flashing $< to $(FLASH_DEVICE) via stm32flash"
	$(Q)stm32flash -w $< -v -g 0 $(FLASH_DEVICE)
