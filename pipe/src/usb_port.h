/*
	This will be used to declare the serial port helper functions for the pipe program:
	usb_port_open, usb_port_read_line, and usb_port_close. Same code on Linux and macOS.

	Input: none

	Output: declarations for "usb_port_open", "usb_port_read_line", "usb_port_close"

	Interfaces with: usb_port.c, pipe_bridge.lf
*/
#ifndef USB_PORT_H
#define USB_PORT_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// same as Serial.begin() in receiver.ino
#define USB_PORT_BAUD 115200

#define USB_PORT_MAX_LINE 256

// opens the port in raw mode. returns fd, or -1 (prints why)
int usb_port_open(const char *path);

// blocks until a full line comes in. strips \n and \r, returns length.
// lines that don't fit get skipped. -1 = port closed / unplugged
int usb_port_read_line(int fd, char *line, size_t cap);

void usb_port_close(int fd);

#ifdef __cplusplus
}
#endif

#endif
