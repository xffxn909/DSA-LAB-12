#include "relay_sim.hpp"

#include <iostream>
#include <string>
#include <vector>

namespace {

void printPathResult(const std::string& label, const std::optional<std::vector<relay::Cell>>& path) {
    std::cout << label << " -> ";
    if (!path.has_value()) {
        std::cout << "Rejected (nullopt)\n";
        return;
    }
    if (path->empty()) {
        std::cout << "0 moves (already at destination)\n";
        return;
    }
    for (std::size_t i = 0; i < path->size(); ++i) {
        if (i > 0) std::cout << ", ";
        std::cout << relay::cellName((*path)[i]);
    }
    std::cout << " (" << path->size() << " moves)\n";
}

void runTask1Demo() {
    std::cout << "=== Task 1: Board Representation & BFS Checkpoint ===\n";
    const relay::Level lvl = relay::trainingLevel();
    std::cout << "Gate closed at " << relay::cellName(lvl.gate)
              << " | Runner start: " << relay::cellName(lvl.runner) << "\n";

    printPathResult("Query A3 -> E3", relay::findPath(lvl, {2, 0}, {2, 4}));
    printPathResult("Query A3 -> A3", relay::findPath(lvl, {2, 0}, {2, 0}));
    printPathResult("Query A3 -> C2 (wall)", relay::findPath(lvl, {2, 0}, {1, 2}));
    printPathResult("Query A3 -> (-1, 0) (out of bounds)", relay::findPath(lvl, {2, 0}, {-1, 0}));
}

} // namespace

int main() {
    runTask1Demo();
    return 0;
}
