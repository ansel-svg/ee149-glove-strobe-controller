/*
	Writes every line the receiver prints, in serial line format v1: DMX: frames, the
	HELLO line and LOG lines. No other module calls printf.

	Input: "channels": uint8_t[] {range of 0-255, DMX values}, "count": int; LOG text
	Output: "DMX:v1,...,vN\n", "HELLO ...\n" and "LOG ...\n" lines on Serial (115200 baud)

	Interfaces with: dmx_line.h, receiver.ino, receiver_config.h, led_profile.h
*/

#include <stdarg.h>
#include <stdio.h>
#include "dmx_line.h"
#include "led_profile.h"
#include "receiver_config.h"

// Serial line format version, printed in HELLO. Bump it when any line's format changes.
#define LINE_FORMAT_VERSION 1

void dmx_line_print(const uint8_t *channels, int num_channels) {
  printf("DMX:");
  for (int i = 0; i < num_channels; i++) {
    if (i > 0) printf(",");
    printf("%u", (unsigned)channels[i]);
  }
  printf("\n");
}

void boot_newline_print(void) {
  printf("\n");
}

void hello_print(void) {
  printf("HELLO receiver v%d fixture=%s test=%d\n",
         LINE_FORMAT_VERSION, FIXTURE_PROFILE.name, RECEIVER_TEST_MODE);
}

void log_print(const char *fmt, ...) {
  va_list args;
  va_start(args, fmt);
  printf("LOG ");
  vprintf(fmt, args);
  printf("\n");
  va_end(args);
}
