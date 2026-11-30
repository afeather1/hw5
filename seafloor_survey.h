#pragma once

#include <cstddef>
#include <vector>
#include "mothership.h"

class SeafloorSurvey
{
public:
    void reset(int robotCount);
    void recordDebris(Location location);
    int getSignalStrength(Location location) const;
    // Call only when all robots that could use older debris have passed it.
    void discardBefore(int robot, int segment);

private:
    struct History
    {
        std::vector<int> segments;
        std::size_t first = 0;
    };
    std::vector<History> histories;
};
