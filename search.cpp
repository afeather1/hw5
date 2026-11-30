#include "search.h"

#include <algorithm>
#include <vector>

namespace
{
// One heap entry per robot, wont accumulate stale entries.
class RobotHeap
{
public:
    explicit RobotHeap(int count) : index(count, -1), priority(count, 0) {}

    bool empty() const { return heap.empty(); }
    int top() const { return heap.front(); }
    long long key(int robot) const { return priority[robot]; }

    void update(int robot, long long value)
    {
        priority[robot] = value;
        if (index[robot] == -1)
        {
            index[robot] = static_cast<int>(heap.size());
            heap.push_back(robot);
        }
        rise(index[robot]);
        sink(index[robot]);
    }

    void remove(int robot)
    {
        const int slot = index[robot];
        if (slot == -1)
            return;
        const int moved = heap.back();
        swapSlots(slot, static_cast<int>(heap.size()) - 1);
        heap.pop_back();
        index[robot] = -1;
        if (slot < static_cast<int>(heap.size()))
        {
            rise(index[moved]);
            sink(index[moved]);
        }
    }

private:
    std::vector<int> heap;
    std::vector<int> index;
    std::vector<long long> priority;

    bool better(int a, int b) const
    {
        return priority[a] != priority[b] ? priority[a] > priority[b] : a < b;
    }

    void swapSlots(int a, int b)
    {
        std::swap(heap[a], heap[b]);
        index[heap[a]] = a;
        index[heap[b]] = b;
    }

    void rise(int slot)
    {
        while (slot > 0)
        {
            const int parent = (slot - 1) / 2;
            if (!better(heap[slot], heap[parent]))
                break;
            swapSlots(slot, parent);
            slot = parent;
        }
    }

    void sink(int slot)
    {
        const int size = static_cast<int>(heap.size());
        while (slot * 2 + 1 < size)
        {
            int child = slot * 2 + 1;
            if (child + 1 < size && better(heap[child + 1], heap[child]))
                ++child;
            if (!better(heap[child], heap[slot]))
                break;
            swapSlots(slot, child);
            slot = child;
        }
    }
};
}

Search::Search(Mothership& mothership) : mothership(mothership) {}

SearchResult Search::findShipwreck()
{
    const int n = mothership.getRobotCount();
    if (n <= 0)
        return {false, Location{}};

    // A single pass finds the first abyss on every path even tho the input
    // contains several abysses per robot in arbitrary order
    std::vector<int> limit(n, TETHER_LENGTH);
    std::vector<int> position(n);
    for (const Location& abyss : mothership.getAbysses())
        limit[abyss.robot] = std::min(limit[abyss.robot], abyss.segment - 1);

    seafloorSurvey.reset(n);
    RobotHeap candidates(n);
    for (int r = 0; r < n; ++r)
    {
        position[r] = mothership.getRobotPosition(r);
        if (position[r] < limit[r])
            candidates.update(r, -static_cast<long long>(position[r]));
    }

    // One debris discovery is worth exploring two signal radii farther.
    // The distance penalty favors less explored paths
    constexpr long long SIGNAL_WEIGHT =
    static_cast<long long>(TETHER_LENGTH) + 1;
    constexpr long long STAY_BONUS = 5LL * SWITCH_COST;

    auto refresh = [&](int r)
    {
        if (position[r] < limit[r])
            candidates.update(r, SIGNAL_WEIGHT *
                seafloorSurvey.getSignalStrength({r, position[r]}) - position[r]);
    };

    while (!candidates.empty())
    {
        int robot = candidates.top();
        const int active = mothership.getActiveRobot();
        if (active >= 0 && active < n && position[active] < limit[active] &&
            candidates.key(active) + STAY_BONUS >= candidates.key(robot))
            robot = active;

        if (robot != active)
            mothership.switchToRobot(robot);
        const int distance = std::min(MAX_SEGMENTS_PER_DRIVE,
                                       limit[robot] - position[robot]);
        const DriveResult result = mothership.driveActiveRobot(distance);
        position[robot] = mothership.getRobotPosition(robot);
        if (result.reason == DriveStopReason::ShipwreckFound)
            return {true, Location{robot, position[robot]}};

        const int left = (robot + n - 1) % n;
        const int right = (robot + 1) % n;
        const int affected[] = {robot, left, right};
        const bool debris = result.reason == DriveStopReason::DebrisFound;
        if (debris)
            seafloorSurvey.recordDebris({robot, position[robot]});

        if (position[robot] >= limit[robot])
            candidates.remove(robot);
        refresh(robot);
        if (debris)
        {
            if (left != robot)
                refresh(left);
            if (right != robot && right != left)
                refresh(right);
        }

        // Moving this robot can make old debris on these three path types useless
        // Keep it until all the unfinished robot that could count it has passed
        for (int path : affected)
        {
            const int observers[] = {path, (path + n - 1) % n, (path + 1) % n};
            int oldestNeeded = TETHER_LENGTH + 1;
            for (int observer : observers)
                if (position[observer] < limit[observer])
                    oldestNeeded = std::min(oldestNeeded,
                                             position[observer] - SIGNAL_RANGE);
            seafloorSurvey.discardBefore(path, oldestNeeded);
        }
    }

    // Every reachable segment before the first abyss/tether end was visited
    return {false, Location{}};
}
