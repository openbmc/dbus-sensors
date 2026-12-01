#pragma once

#include <cstddef>

// Consecutive reads of one sensor that the device rejected (EPROTOTYPE).
// Rejections below the threshold count as ordinary read errors; the
// threshold-th rejection in a row marks the sensor not available, once.
// Any other read outcome ends the streak.
class PSURejectStreak
{
  public:
    enum class Action
    {
        countAsError,
        markUnavailable,
        none,
    };

    explicit PSURejectStreak(size_t threshold) : threshold(threshold) {}

    // A read was rejected: what the sensor has to do about it
    Action rejected()
    {
        if (count >= threshold)
        {
            // Already marked not available for this streak
            return Action::none;
        }
        count++;
        return count < threshold ? Action::countAsError
                                 : Action::markUnavailable;
    }

    // A read failed for another reason, or could not be parsed
    void otherOutcome()
    {
        count = 0;
    }

    // A good reading, or the sensor was (re)activated
    void reset()
    {
        count = 0;
        warned = false;
    }

    // True once per unavailable period, for the warning that names the path
    bool firstWarning()
    {
        if (warned)
        {
            return false;
        }
        warned = true;
        return true;
    }

  private:
    size_t threshold;
    size_t count = 0;
    bool warned = false;
};
