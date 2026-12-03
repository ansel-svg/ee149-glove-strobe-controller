/*
	This declares the serial port helper functions for the pipe program:
	usb_port_open, usb_port_read_line, and usb_port_close. Same code on Linux and macOS.

	Input: none

	Output: declarations for "usb_port_open", "usb_port_read_line", and "usb_port_close"

	Interfaces with: usb_port.c, pipe_bridge.lf
*/
#ifndef USB_PORT_H
#define USB_PORT_H

#include <stdbool.h>
#include <stddef.h>

// usb_port_read_line results other than a line length.
#define USB_PORT_ERROR (-1)   // read error or end of file: the port is gone (unplugged)
#define USB_PORT_WOKEN (-2)   // wake_fd became readable: the caller asked the reader to stop

// Opens the port at 115200 baud, raw, no echo, no hang-up on close. Returns the fd, or -1.
// The fd is close-on-exec, so programs the pipe starts never hold the port open.
int usb_port_open(const char *path);

// Reads one line into buf (capacity cap, NUL-terminated, every '\r' dropped). Returns the
// line length, USB_PORT_ERROR, or USB_PORT_WOKEN. Blocks until a whole line arrives, unless
// wake_fd (pass -1 for none) becomes readable first. A line longer than cap-1 bytes keeps its
// first cap-1 bytes, sets *too_long, and the rest is read and discarded so the stream stays in step.
int usb_port_read_line(int fd, int wake_fd, char *buf, size_t cap, bool *too_long);

void usb_port_close(int fd);

#endif
