# builds the serial port test, run with:
#   ./build/usb_port_echo /dev/cu.usbserial-10

CC ?= cc
CFLAGS := -Wall -Wextra -std=gnu11

SRC   := ../src
BUILD := build

.PHONY: all clean

all: $(BUILD)/usb_port_echo

$(BUILD)/usb_port_echo: usb_port_echo.c $(SRC)/usb_port.c $(SRC)/usb_port.h
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS) -I$(SRC) -o $@ usb_port_echo.c $(SRC)/usb_port.c

clean:
	rm -rf $(BUILD)
