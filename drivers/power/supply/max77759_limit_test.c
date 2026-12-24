// SPDX-License-Identifier: GPL-2.0-only
/* KUnit for the decision in max77759_limit.h */

#include <kunit/test.h>
#include <linux/module.h>

#include "max77759_limit.h"

static void limit_off_by_default(struct kunit *test)
{
	struct max77759_limit l = { .start = 0, .end = 100 };
	int soc;

	for (soc = 0; soc <= 100; soc++)
		KUNIT_EXPECT_FALSE(test, max77759_limit_rests(&l, soc));
}

static void limit_zeroed(struct kunit *test)
{
	struct max77759_limit l = {};

	KUNIT_EXPECT_FALSE(test, max77759_limit_rests(&l, 50));
}

static void limit_hysteresis(struct kunit *test)
{
	struct max77759_limit l = { .start = 70, .end = 80 };

	KUNIT_EXPECT_FALSE(test, max77759_limit_rests(&l, 75));
	KUNIT_EXPECT_FALSE(test, max77759_limit_rests(&l, 79));
	KUNIT_EXPECT_TRUE(test, max77759_limit_rests(&l, 80));
	KUNIT_EXPECT_TRUE(test, max77759_limit_rests(&l, 71));
	KUNIT_EXPECT_FALSE(test, max77759_limit_rests(&l, 70));
	KUNIT_EXPECT_FALSE(test, max77759_limit_rests(&l, 75));
	KUNIT_EXPECT_TRUE(test, max77759_limit_rests(&l, 95));
}

/* start 0 (PowerDevil) and a start that is not below the end: end - 1 */
static void limit_start_right_below_end(struct kunit *test)
{
	static const int starts[] = { 0, 80, 90, 100 };
	int i;

	for (i = 0; i < ARRAY_SIZE(starts); i++) {
		struct max77759_limit l = { .start = starts[i], .end = 80 };

		KUNIT_EXPECT_FALSE(test, max77759_limit_rests(&l, 79));
		KUNIT_EXPECT_TRUE(test, max77759_limit_rests(&l, 80));
		KUNIT_EXPECT_FALSE(test, max77759_limit_rests(&l, 79));
	}
}

static void limit_removed_while_paused(struct kunit *test)
{
	struct max77759_limit l = { .start = 70, .end = 80 };

	KUNIT_EXPECT_TRUE(test, max77759_limit_rests(&l, 85));
	l.end = 100;
	KUNIT_EXPECT_FALSE(test, max77759_limit_rests(&l, 85));
}

static struct kunit_case max77759_limit_cases[] = {
	KUNIT_CASE(limit_off_by_default),
	KUNIT_CASE(limit_zeroed),
	KUNIT_CASE(limit_hysteresis),
	KUNIT_CASE(limit_start_right_below_end),
	KUNIT_CASE(limit_removed_while_paused),
	{ }
};

static struct kunit_suite max77759_limit_suite = {
	.name = "max77759-limit",
	.test_cases = max77759_limit_cases,
};
kunit_test_suite(max77759_limit_suite);

MODULE_DESCRIPTION("KUnit test for the MAX77759 charge limit");
MODULE_LICENSE("GPL");
