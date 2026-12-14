#include "relay_support.hpp"

#include <algorithm>

namespace relay {

Level trainingLevel() {
    return {
        {"#####", "..###", ".....", "..##.", "#####"},
        {1, 0}, {3, 0}, {2, 0}, // Engineer, Scout, Runner
        {1, 1}, {2, 2}, {3, 1}, // Plate, gate, switch
        {2, 3}, {2, 4}, {3, 4}  // Core, exit, parking
    };
}

Plans trainingPlan() {
    return {
        {Cell{1, 1}, std::nullopt, std::nullopt, Cell{1, 0}},
        {Cell{3, 1}},
        {Cell{2, 1}, Cell{2, 2}, Cell{2, 3}, Cell{2, 4}}
    };
}

std::vector<SupportPlacement> supportPlacements(
    const std::vector<Cell>& reachable, const std::vector<Cell>& runnerRoute) {
    std::vector<Cell> candidates;
    for (Cell cell : reachable) {
        if (std::find(runnerRoute.begin(), runnerRoute.end(), cell) == runnerRoute.end()) {
            candidates.push_back(cell);
        }
    }
    std::sort(candidates.begin(), candidates.end(), [](Cell a, Cell b) {
        return a.row == b.row ? a.col < b.col : a.row < b.row;
    });
    candidates.erase(std::unique(candidates.begin(), candidates.end()), candidates.end());

    std::vector<SupportPlacement> placements;
    for (Cell engineer : candidates) {
        for (Cell plate : candidates) {
            if (plate == engineer) continue;
            for (Cell scout : candidates) {
                if (scout == engineer || scout == plate) continue;
                for (Cell switchTile : candidates) {
                    if (switchTile == engineer || switchTile == plate || switchTile == scout) continue;
                    placements.push_back({engineer, plate, scout, switchTile});
                }
            }
        }
    }
    return placements;
}

std::optional<WinningReplay> validateReplay(
    const Level& level, const Plans& directRoutes, const ReplayHooks& replay) {
    for (int delay = 0; delay < tickLimit; ++delay) {
        Plans candidate = directRoutes;
        candidate.scout.insert(candidate.scout.begin(), delay, std::nullopt);
        replay.start(level, candidate);
        for (int tick = 1; tick <= tickLimit; ++tick) {
            const ReplayResult result = replay.step();
            if (result == ReplayResult::Delivered) return WinningReplay{candidate, tick};
            if (result == ReplayResult::Failed) break;
        }
    }
    return std::nullopt;
}

} // namespace relay
