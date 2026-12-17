/*
	This will be used to declare the calibration routines: BOOT long-press detection,
	capture averaging, finger checks, and storage load/save.

	Input: none

	Output: declarations for the calibration functions and the calibration data type

	Interfaces with: calibration.c, state.c, receiver_config.h
*/
#ifndef CALIBRATION_H
#define CALIBRATION_H

#include <stdbool.h>
#include <stdint.h>
#include "src/glove_packet.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  float pitch_zero;                         // flat-hand pitch, degrees
  float roll_zero;                          // flat-hand roll, degrees
  uint16_t flex_open[GLOVE_FINGER_COUNT];   // raw ADC reading, finger open
  uint16_t flex_closed[GLOVE_FINGER_COUNT]; // raw ADC reading, finger closed
  uint8_t enabled_mask;                     // bit i set: finger i counts toward the fist
  float pitch_pts[3];                       // pitch offset from flat at 0%, 50%, 100% brightness
  float roll_pts[5];                        // roll offset at red, yellow, green, blue, purple (hue 0, 60, 120, 240, 300)
} CalData;

typedef enum { CAL_OK, CAL_NO_SAMPLES, CAL_NO_FINGER, CAL_SAVE_FAILED } CalResult;

// The eight poses, in the order the wearer holds them.
typedef enum {
  POSE_BRIGHT_0, POSE_BRIGHT_MAX, POSE_BRIGHT_50,
  POSE_RED, POSE_YELLOW, POSE_GREEN, POSE_BLUE, POSE_PURPLE,
  POSE_COUNT
} PoseId;

typedef enum {
  POSE_EVT_NONE,        // nothing to report this pass
  POSE_EVT_RECORDED,    // one pose recorded, more to go
  POSE_EVT_NO_SAMPLES,  // press ignored: no packets in the averaging window
  POSE_EVT_DONE,        // all poses recorded and saved
  POSE_EVT_FAILED,      // all poses recorded but not usable (order or save): old values kept
  POSE_EVT_TIMEOUT      // no press for CAL_POSE_TIMEOUT_MS: step abandoned
} PoseEvent;

// Test mode: built-in values from receiver_config.h. Otherwise: loads from NVS, if a valid
// calibration is saved. Prints LOG CAL loaded enabled=<mask> or LOG CAL none.
void calibration_begin(void);

bool calibration_valid(void);

// NULL when there is no calibration.
const CalData *calibration_get(void);

// True once BOOT has been held for CAL_HOLD_MS. Fires once per press; false in test mode.
bool cal_button_held(uint32_t now_ms);

// Capture sums for one step. Clear at the start of each step; add one packet per pass.
void cal_capture_clear(void);
void cal_capture_add(const GlovePacket *p);

// Flat-hand step: stores pitch and roll zero and each finger's open reading. False if no samples.
bool cal_finish_flat(void);

// Fist step: stores each finger's closed reading, checks the fingers, and saves to NVS.
// On any failure the old calibration stays.
CalResult cal_finish_fist(void);

// Default input curves (the old straight-line ranges in receiver_config.h).
void cal_set_defaults(CalData *c);

// True once per quick BOOT press: released after at least CAL_TAP_MIN_MS and before CAL_HOLD_MS.
// Call once per pass. False in test mode.
bool cal_button_tapped(uint32_t now_ms);

// Pose step. Begin it once; sample every packet; call step once per pass with tapped = the result
// of cal_button_tapped.
void cal_pose_begin(uint32_t now_ms);
void cal_pose_sample(uint32_t now_ms, const GlovePacket *p);
PoseEvent cal_pose_step(uint32_t now_ms, bool tapped);

#ifdef __cplusplus
}
#endif

#endif
