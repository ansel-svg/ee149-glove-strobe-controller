/*
	The only code that writes to the receiver's serial port. Every line follows serial line
	format v1 (design section 2): a DMX: frame, the HELLO line, or a LOG line.
	Lines end in "\n" only; the sketch never uses Serial.println, which adds "\r".

	Input: "channels": uint8_t[] (DMX channel values 0-255), "count": int; LOG text

	Output: "DMX:v1,...,vN\n", "HELLO receiver v1 fixture=<name> test=<0|1>\n" and
	"LOG <text>\n" lines on Serial (115200 baud)

	Interfaces with: dmx_line.c, receiver.ino, state.c, calibration.c, espnow_link.c,
	receiver_config.h, led_profile.h
*/
#ifndef DMX_LINE_H
#define DMX_LINE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// One DMX frame: "DMX:" then the values, comma-separated.
void dmx_line_print(const uint8_t *channels, int num_channels);

// Ends any partial line left by the UART at boot, so the next line starts cleanly.
void boot_newline_print(void);

// "HELLO receiver v1 fixture=<profile name> test=<RECEIVER_TEST_MODE>", once at boot.
void hello_print(void);

// "LOG " + the formatted text + "\n". Pass the text without "LOG " or a newline.
void log_print(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

#ifdef __cplusplus
}
#endif

#endif
