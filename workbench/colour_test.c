/*
 * The display's colour matrix (drivers/board/colour_core.h): iOS's numbers for linear light made the hardware's.
 * Ported from melvincarroz/ios-hyper (workbench/colour_test.c).
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "board/colour_core.h"

static int checks, failures;
#define CHECK(cond, ...) do { checks++; if (!(cond)) { failures++; printf("FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	printf(__VA_ARGS__); printf("\n"); } } while (0)

static bool
made(const double m[9], uint32_t out[9], bool *neutral)
{
	int64_t in[9];

	for (int i = 0; i < 9; i++) {
		in[i] = (int64_t)llround(m[i] * 4294967296.0);
	}
	return colour_matrix(in, out, neutral);
}

int
main(void)
{
	uint32_t out[9], before[9];
	bool neutral = false;

	for (int i = 32; i <= 1000; i++) {
		double want = pow(i / 1000.0, 1 / 2.2);
		double is = colour_encode((uint32_t)(i / 1000.0 * (1 << 30))) / 32768.0;

		CHECK(fabs(is - want) < 0.001, "%d/1000: %f, %f wanted", i, is, want);
	}
	CHECK(colour_encode(1u << 30) == COLOUR_PCC_ONE, "one is one");

	CHECK(made((const double[9]){ 1, 0, 0, 0, 1, 0, 0, 0, 1 }, out, &neutral) && neutral, "nothing to change");
	CHECK(out[0] == 0x8000 && out[4] == 0x8000 && out[8] == 0x8000 && out[1] == 0 && out[3] == 0 && out[5] == 0, "one is one");

	/* a warm one: red as it was, green and blue less, in this order */
	CHECK(made((const double[9]){ 1, 0, 0, 0, 0.75, 0, 0, 0, 0.4 }, out, &neutral) && !neutral, "warm");
	CHECK(out[0] == 0x8000, "red %x", out[0]);
	CHECK(fabs(out[4] / 32768.0 - pow(0.75, 1 / 2.2)) < 0.001, "green %f", out[4] / 32768.0);
	CHECK(fabs(out[8] / 32768.0 - pow(0.4, 1 / 2.2)) < 0.001, "blue %f", out[8] / 32768.0);

	/* shares of other colours, one of them below 0: each row adds up to its white, nothing wraps round */
	{
		const double m[9] = { 0.96, 0.05, -0.02, 0.01, 0.80, 0.03, 0.002, 0.04, 0.50 };

		CHECK(made(m, out, &neutral) && !neutral, "shares");
		for (int r = 0; r < 3; r++) {
			double white = m[3 * r] + m[3 * r + 1] + m[3 * r + 2];
			double is = (out[3 * r] + out[3 * r + 1] + out[3 * r + 2]) / 32768.0;

			CHECK(fabs(is - pow(white, 1 / 2.2)) < 0.001, "row %d: white %f", r, is);
			for (int i = 0; i < 3; i++) {
				CHECK(out[3 * r + i] <= 0x8000, "%d,%d: %x", r, i, out[3 * r + i]);
			}
		}
		CHECK(out[2] == 0 && out[1] > 0 && out[7] > out[6], "the shares: %x %x %x %x", out[2], out[1], out[7], out[6]);
	}
	CHECK(made((const double[9]){ 1.0003, 0, 0, 0, 1, 0, 0, 0, 0.9999 }, out, &neutral) && neutral, "as good as nothing");
	CHECK(made((const double[9]){ 1.2, 0, 0, 0, 1, 0, 0, 0, 1 }, out, &neutral) && out[0] == 0x8000, "not brighter than white");

	/* what cannot be one is refused, and what was there stays */
	memcpy(before, out, sizeof(before));
	CHECK(!made((const double[9]){ 0, 0, 0, 0, 0, 0, 0, 0, 0 }, out, &neutral), "all nothing: a black screen");
	CHECK(!made((const double[9]){ 1, 0, 0, 0, 1, 0, 0, 0, 0.001 }, out, &neutral), "no blue");
	CHECK(!made((const double[9]){ 65536, 0, 0, 0, 1, 0, 0, 0, 1 }, out, &neutral), "another kind of number");
	CHECK(!made((const double[9]){ 1, 0, 0, 0, -1, 0, 0, 0, 1 }, out, &neutral), "below 0");
	CHECK(!colour_matrix((const int64_t[9]){ INT64_MIN, INT64_MAX, 1, 1, 1, 1, 1, 1, 1 }, out, &neutral), "the ends of 64 bits");
	CHECK(memcmp(before, out, sizeof(before)) == 0, "refused, and nothing written");

	printf("colour_test: %d checks, %d failed\n", checks, failures);
	return failures != 0;
}
