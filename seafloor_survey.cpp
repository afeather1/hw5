#include "seafloor_survey.h"

#include <algorithm>

void SeafloorSurvey::reset(int robotCount)
{
    histories.clear();
    histories.resize(robotCount);
}

void SeafloorSurvey::recordDebris(Location location)
{
    // Each path is explored only forward so the discoveries arrive sorted.
    auto& segments = histories[location.robot].segments;
    if (segments.empty() || segments.back() != location.segment)
        segments.push_back(location.segment);
}

int SeafloorSurvey::getSignalStrength(Location location) const
{
    const int n = static_cast<int>(histories.size());
    if (n == 0)
        return 0;
    const int paths[] = {location.robot, (location.robot + n - 1) % n,
                         (location.robot + 1) % n};
    int strength = 0;
    for (int i = 0; i < 3; ++i)
    {
        // W/ one or two robots a neighboring path can happen twice
        bool duplicate = false;
        for (int j = 0; j < i; ++j)
            duplicate = duplicate || paths[j] == paths[i];
        if (duplicate)
            continue;
        const History& history = histories[paths[i]];
        const auto begin = history.segments.begin() + history.first;
        const auto low = std::lower_bound(begin, history.segments.end(),
                                          location.segment - SIGNAL_RANGE);
        const auto high = std::upper_bound(low, history.segments.end(),
                                           location.segment + SIGNAL_RANGE);
        strength += static_cast<int>(high - low);
    }
    return strength;
}

void SeafloorSurvey::discardBefore(int robot, int segment)
{
    History& history = histories[robot];
    history.first = static_cast<std::size_t>(
        std::lower_bound(history.segments.begin() + history.first,
                         history.segments.end(), segment) - history.segments.begin());
    if (history.first == history.segments.size())
    {
        std::vector<int>().swap(history.segments);
        history.first = 0;
    }
    else if (history.first >= 64 && history.first >= history.segments.size() / 2)
    {
        std::vector<int> remaining(history.segments.begin() + history.first,
                                   history.segments.end());
        history.segments.swap(remaining);
        history.first = 0;
    }
}
