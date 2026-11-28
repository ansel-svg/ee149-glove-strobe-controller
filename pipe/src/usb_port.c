/*
	This will be used to open and read the receiver's serial port with termios settings
	(cfmakeraw, 115200 baud, CLOCAL, HUPCL off, VMIN 1, VTIME 0). It strips \r from
	read lines so the pipe program always sees \n-only endings.

	Input: "path": const char* (serial port path, e.g. /dev/serial/by-id/...)

	Output: "fd": int (file descriptor for the opened port),
	"line": char[] (one line per call, \r stripped, -1 on error/EOF)

	Interfaces with: usb_port.h, pipe_bridge.lf (SerialReader reactor)
*/
#include "usb_port.h"

#include <errno.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

int usb_port_open(const char *path) {
  if (path == NULL || path[0] == '\0') {
    fprintf(stderr, "usb_port: no serial port path given\n");
    return -1;
  }

  // nonblock just for open() so it doesnt hang, turned off again below
  int fd = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) {
    fprintf(stderr, "usb_port: open %s failed: %s\n", path, strerror(errno));
    return -1;
  }

  // lock it so olad can't grab the esp32 port too
  if (ioctl(fd, TIOCEXCL) < 0) {
    fprintf(stderr, "usb_port: TIOCEXCL on %s failed: %s\n", path, strerror(errno));
    close(fd);
    return -1;
  }

  struct termios tio;
  if (tcgetattr(fd, &tio) < 0) {
    fprintf(stderr, "usb_port: tcgetattr on %s failed: %s\n", path, strerror(errno));
    close(fd);
    return -1;
  }

  cfmakeraw(&tio);
  tio.c_cflag |= CLOCAL | CREAD;
  tio.c_cflag &= ~HUPCL;   // otherwise closing resets the board
  tio.c_cflag &= ~CSTOPB;
#ifdef CRTSCTS
  tio.c_cflag &= ~CRTSCTS;
#endif
  tio.c_cc[VMIN] = 1;
  tio.c_cc[VTIME] = 0;

  if (cfsetispeed(&tio, B115200) < 0 || cfsetospeed(&tio, B115200) < 0) {
    fprintf(stderr, "usb_port: setting baud on %s failed: %s\n", path, strerror(errno));
    close(fd);
    return -1;
  }

  if (tcsetattr(fd, TCSANOW, &tio) < 0) {
    fprintf(stderr, "usb_port: tcsetattr on %s failed: %s\n", path, strerror(errno));
    close(fd);
    return -1;
  }

  int flags = fcntl(fd, F_GETFL);
  if (flags < 0 || fcntl(fd, F_SETFL, flags & ~O_NONBLOCK) < 0) {
    fprintf(stderr, "usb_port: clearing O_NONBLOCK on %s failed: %s\n", path, strerror(errno));
    close(fd);
    return -1;
  }

  // esp32 might reset when the port opens so first couple lines can be junk
  tcflush(fd, TCIFLUSH);

  return fd;
}

int usb_port_read_line(int fd, char *line, size_t cap) {
  if (fd < 0 || line == NULL || cap < 2) return -1;

  size_t len = 0;
  bool overflow = false;

  for (;;) {
    char c;
    // 1 byte at a time, slow but we only get like 1KB/s
    ssize_t n = read(fd, &c, 1);

    if (n < 0) {
      if (errno == EINTR) continue;
      return -1;  // unplugged
    }
    if (n == 0) return -1;

    if (c == '\r') continue;

    if (c == '\n') {
      if (overflow) {
        overflow = false;
        len = 0;
        continue;
      }
      line[len] = '\0';
      return (int)len;
    }

    if (overflow) continue;

    if (len < cap - 1) {
      line[len++] = c;
    } else {
      // too long, toss the whole line instead of returning half a frame
      overflow = true;
    }
  }
}

void usb_port_close(int fd) {
  if (fd >= 0) close(fd);
}
