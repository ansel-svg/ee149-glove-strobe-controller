/*
	This opens and reads the receiver's serial port with termios settings
	(cfmakeraw, 115200 baud, CLOCAL, HUPCL off, VMIN 1, VTIME 0). It strips \r from
	read lines so the pipe program always sees \n-only endings. A wake fd lets the
	pipe program stop a reader that is blocked waiting for the port.

	Input: "path": const char* (serial port path, e.g. /dev/serial/by-id/...),
	"wake_fd": int (readable when the reader should stop)

	Output: "fd": int (file descriptor for the opened port),
	"line": char[] (one line per call, \r stripped; USB_PORT_ERROR on error/EOF,
	USB_PORT_WOKEN when woken)

	Interfaces with: usb_port.h, pipe_bridge.lf (SerialReader reactor)
*/
#define _DEFAULT_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <sys/select.h>
#include <termios.h>
#include <unistd.h>
#include "usb_port.h"

int usb_port_open(const char *path) {
  int fd = open(path, O_RDWR | O_NOCTTY | O_CLOEXEC);
  if (fd < 0) return -1;

  struct termios t;
  if (tcgetattr(fd, &t) != 0) {
    close(fd);
    return -1;
  }
  cfmakeraw(&t);
  cfsetispeed(&t, B115200);
  cfsetospeed(&t, B115200);
  t.c_cflag |= CLOCAL | CREAD;
  t.c_cflag &= ~HUPCL;   // closing the port must not drop the board's DTR
  t.c_cc[VMIN] = 1;
  t.c_cc[VTIME] = 0;
  if (tcsetattr(fd, TCSANOW, &t) != 0) {
    close(fd);
    return -1;
  }
  return fd;
}

// Waits until fd has a byte or wake_fd is readable. select, not poll: macOS's poll does
// not support tty devices.
static int wait_readable(int fd, int wake_fd) {
  for (;;) {
    fd_set set;
    FD_ZERO(&set);
    FD_SET(fd, &set);
    int top = fd;
    if (wake_fd >= 0) {
      FD_SET(wake_fd, &set);
      if (wake_fd > top) top = wake_fd;
    }
    int r = select(top + 1, &set, NULL, NULL, NULL);
    if (r < 0 && errno == EINTR) continue;
    if (r < 0) return USB_PORT_ERROR;
    if (wake_fd >= 0 && FD_ISSET(wake_fd, &set)) return USB_PORT_WOKEN;
    return 0;
  }
}

int usb_port_read_line(int fd, int wake_fd, char *buf, size_t cap, bool *too_long) {
  size_t n = 0;
  *too_long = false;
  for (;;) {
    int w = wait_readable(fd, wake_fd);
    if (w != 0) return w;
    char c;
    ssize_t r = read(fd, &c, 1);
    if (r < 0 && (errno == EINTR || errno == EAGAIN)) continue;
    if (r <= 0) return USB_PORT_ERROR;
    if (c == '\r') continue;
    if (c == '\n') {
      buf[n] = '\0';
      return (int)n;
    }
    if (n + 1 < cap) {
      buf[n++] = c;
    } else {
      *too_long = true;
    }
  }
}

void usb_port_close(int fd) {
  close(fd);
}
