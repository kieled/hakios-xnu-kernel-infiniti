/*
 * The arithmetic of the display's colour matrix (board/backlight.c hakios_display_colour()), apart from any hardware.
 * Integers only, nothing of the kernel's: workbench/colour_test.c compiles the same file.
 *
 * Ported from melvincarroz/ios-hyper (drivers/board/colour_core.h).
 *
 * iOS gives the display a 3x3 matrix for Night Shift and True Tone (IOMobileFramebufferSetMatrix): row by row, out = m * in,
 * signed 64-bit numbers with 32 fraction bits, for LINEAR light. The mixers' colour block (PCC) multiplies the pixels as they
 * are, gamma-encoded, so the same numbers there would be far too strong: half the light is 0.73 of an encoded value, not 0.5.
 * Here each row is made anew for encoded values: white comes out exactly where iOS wants it (its linear gain, encoded), and
 * the shares of red, green and blue within the row are kept.
 */
#ifndef _HAKIOS_COLOUR_CORE_H
#define _HAKIOS_COLOUR_CORE_H

#include <stdint.h>
#include <stdbool.h>

#define COLOUR_ONE              (1ll << 32)     /* 1.0 as iOS gives it */
#define COLOUR_PCC_ONE          (1u << 15)      /* 1.0 in the hardware's registers */

static inline uint64_t
colour_mul_q30(uint64_t a, uint64_t b)
{
	return (a * b) >> 30;
}

/* a linear gain (1/32 to 1, 30 fraction bits: below it the powers run out of bits) as a gain of encoded values, 15 fraction bits: x ^ (1 / 2.2), the y with y^11 = x^5 */
static inline uint32_t
colour_encode(uint32_t x)
{
	uint64_t x2 = colour_mul_q30(x, x), want = colour_mul_q30(colour_mul_q30(x2, x2), x);
	uint32_t low = 0, high = COLOUR_PCC_ONE;

	while (low < high) {
		uint32_t mid = (low + high + 1) / 2;
		uint64_t y = (uint64_t)mid << 15, y2 = colour_mul_q30(y, y), y4 = colour_mul_q30(y2, y2);

		if (colour_mul_q30(colour_mul_q30(colour_mul_q30(y4, y4), y2), y) <= want) {
			low = mid;
		} else {
			high = mid - 1;
		}
	}
	return low;
}

/*
 * The registers' nine numbers for iOS's nine; *neutral: they change nothing. False (and nothing said) for a matrix that cannot
 * be one of these: a number beyond +-4, or a colour whose white would be darker than 1/32 of itself or twice as bright. A gain
 * a little over 1 is taken as 1 (a pixel cannot be brighter than the panel's white). Numbers below 0 are left out of the row:
 * they are small where they occur, and white is right without them.
 */
static inline bool
colour_matrix(const int64_t in[9], uint32_t out[9], bool *neutral)
{
	uint32_t made[9];

	*neutral = true;
	for (unsigned row = 0; row < 3; row++) {
		int64_t white = 0, positive = 0;
		uint32_t gain, left;

		for (unsigned i = 0; i < 3; i++) {
			int64_t v = in[3 * row + i];

			if (v > 4 * COLOUR_ONE || v < -4 * COLOUR_ONE) {
				return false;
			}
			white += v;
			positive += v > 0 ? v : 0;
		}
		if (white < COLOUR_ONE / 32 || white > 2 * COLOUR_ONE) {
			return false;
		}
		gain = colour_encode((uint32_t)((white > COLOUR_ONE ? COLOUR_ONE : white) >> 2));
		left = gain;
		for (unsigned i = 0; i < 3; i++) {
			int64_t v = in[3 * row + i];

			made[3 * row + i] = v > 0 && i != row ? (uint32_t)(((uint64_t)v >> 8) * gain / ((uint64_t)positive >> 8)) : 0;
			left -= made[3 * row + i];
		}
		made[3 * row + row] = left;             /* (the row's own colour takes the rounding: the sum is the gain) */
		for (unsigned i = 0; i < 3; i++) {
			uint32_t want = i == row ? COLOUR_PCC_ONE : 0, is = made[3 * row + i];

			/* (within 1/1024: nobody sees it) */
			*neutral = *neutral && (is > want ? is - want : want - is) <= COLOUR_PCC_ONE / 1024;
		}
	}
	for (unsigned i = 0; i < 9; i++) {
		out[i] = made[i];
	}
	return true;
}

#endif /* _HAKIOS_COLOUR_CORE_H */
