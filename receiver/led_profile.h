/*
	This will be used to define the UKing ZQ06121's 6-channel profile (6H mode) at DMX address 1,
	as static const data: channel numbers, fixed values for channels the glove does not
	drive, and the start address. Fixture data only; the output table is in light_map.c.

	Input: none
	Output: "FixtureProfile" static const tables
	Interfaces with: light_map.c, receiver_config.h (FIXTURE_PROFILE picks one)
*/
#ifndef LED_PROFILE_H
#define LED_PROFILE_H

#include <stdint.h>

// What drives each fixture channel.
//   SLOT_BRIGHTNESS  the aura dimmer. If a profile has one, brightness drives it and R, G, B
//                    carry the hue at full value; with none, R, G, B are scaled by brightness.
//   SLOT_HUE_R/G/B   the aura colour
//   SLOT_STROBE      strobe rate (not light-emitting: clamped to STROBE_MAX, not capped or faded)
//   SLOT_WHITE       the white strobe tubes' intensity
//   SLOT_FIXED       a constant (mode, macro, effect); 0 in the BLACK column
typedef enum { SLOT_FIXED, SLOT_BRIGHTNESS, SLOT_HUE_R, SLOT_HUE_G, SLOT_HUE_B, SLOT_STROBE, SLOT_WHITE } SlotKind;

typedef struct {
  SlotKind kind;
  uint8_t value;   // used by SLOT_FIXED only
} Slot;

typedef struct {
  const char *name;
  uint16_t start;                    // DMX start address (1-based)
  uint8_t count;                     // channels used, starting at start
  uint8_t strobe_off, strobe_min, strobe_max;
  Slot slot[14];                     // slot[i] is DMX channel start + i
} FixtureProfile;

// our actual light. set the menu to 6H and leave the display on A001.
// every channel checked by hand with ola_streaming_client
static const FixtureProfile PROFILE_ZQ06121_6CH = {
  "zq06121_6ch", 1, 6,
  0, 1, 255,                         // strobe_off, strobe_min, strobe_max (0 = steady, 1-255 slow to fast)
  {
    { SLOT_BRIGHTNESS, 0 },          // 1  dimmer
    { SLOT_STROBE, 0 },              // 2  strobe
    { SLOT_HUE_R, 0 },               // 3  red
    { SLOT_HUE_G, 0 },               // 4  green
    { SLOT_HUE_B, 0 },               // 5  blue
    { SLOT_WHITE, 0 },               // 6  white center bar
  },
};

#endif
