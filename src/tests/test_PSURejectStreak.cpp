#include "psu/PSURejectStreak.hpp"

#include <cstddef>

#include <gtest/gtest.h>

using Action = PSURejectStreak::Action;

constexpr size_t threshold = 5;

TEST(PSURejectStreak, SteadyRejectionMarksUnavailableOnce)
{
    PSURejectStreak rejects(threshold);
    for (size_t i = 1; i < threshold; i++)
    {
        EXPECT_EQ(rejects.rejected(), Action::countAsError);
    }
    EXPECT_EQ(rejects.rejected(), Action::markUnavailable);
    // Later rejections do not mark it again, so the shared error count of the
    // sensor is not cleared on every poll
    EXPECT_EQ(rejects.rejected(), Action::none);
    EXPECT_EQ(rejects.rejected(), Action::none);
}

TEST(PSURejectStreak, OtherOutcomeEndsTheStreak)
{
    PSURejectStreak rejects(threshold);
    for (size_t i = 1; i < threshold; i++)
    {
        EXPECT_EQ(rejects.rejected(), Action::countAsError);
    }
    // An EIO (or an unparsable reading) between rejections
    rejects.otherOutcome();
    EXPECT_EQ(rejects.rejected(), Action::countAsError);
}

TEST(PSURejectStreak, AlternatingFailuresNeverMarkUnavailable)
{
    PSURejectStreak rejects(threshold);
    for (size_t i = 0; i < 4 * threshold; i++)
    {
        EXPECT_EQ(rejects.rejected(), Action::countAsError);
        rejects.otherOutcome();
    }
}

TEST(PSURejectStreak, ReopenAfterSaturatedStreakStartsOver)
{
    PSURejectStreak rejects(threshold);
    for (size_t i = 1; i < threshold; i++)
    {
        rejects.rejected();
    }
    EXPECT_EQ(rejects.rejected(), Action::markUnavailable);
    EXPECT_TRUE(rejects.firstWarning());
    EXPECT_EQ(rejects.rejected(), Action::none);

    // Power-off deactivates the sensor, power-on activates it again
    rejects.reset();
    EXPECT_EQ(rejects.rejected(), Action::countAsError);
    for (size_t i = 2; i < threshold; i++)
    {
        EXPECT_EQ(rejects.rejected(), Action::countAsError);
    }
    EXPECT_EQ(rejects.rejected(), Action::markUnavailable);
    // The new session warns again
    EXPECT_TRUE(rejects.firstWarning());
    EXPECT_FALSE(rejects.firstWarning());
}

TEST(PSURejectStreak, GoodReadingResetsTheWarning)
{
    PSURejectStreak rejects(threshold);
    for (size_t i = 0; i < threshold; i++)
    {
        rejects.rejected();
    }
    EXPECT_TRUE(rejects.firstWarning());
    rejects.reset();
    for (size_t i = 1; i < threshold; i++)
    {
        EXPECT_EQ(rejects.rejected(), Action::countAsError);
    }
    EXPECT_EQ(rejects.rejected(), Action::markUnavailable);
    EXPECT_TRUE(rejects.firstWarning());
}
