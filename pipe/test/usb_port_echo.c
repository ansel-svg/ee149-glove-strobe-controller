// prints whatever the esp32 sends, one line at a time
#include <stdio.h>
#include "usb_port.h"

int main(int argc, char **argv) {
  if (argc != 2) {
    fprintf(stderr,
            "usage: %s <serial port>\n"
            "  find the esp32 with: ls /dev/cu.*\n"
            "  (the enttec shows up as cu.usbserial-EN..., don't pick that one)\n",
            argv[0]);
    return 2;
  }

  int fd = usb_port_open(argv[1]);
  if (fd < 0) return 1;

  printf("opened %s at %d baud, waiting for lines...\n", argv[1], USB_PORT_BAUD);
  fflush(stdout);

  char line[USB_PORT_MAX_LINE];
  unsigned long count = 0;
  int len;
  while ((len = usb_port_read_line(fd, line, sizeof line)) >= 0) {
    printf("[%lu] %s\n", ++count, line);
    fflush(stdout);
  }

  // probably pulled the cable
  fprintf(stderr, "port closed after %lu lines\n", count);
  usb_port_close(fd);
  return 0;
}
