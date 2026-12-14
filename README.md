# Core Relay Starter

CS-250 Data Structures and Algorithms

The starter opens a raylib window with a single line of text. Use that launch to check the lab PC setup, then follow the Raylib warm-up in the manual.

## Build and run

Use CMake 3.16 or newer, a C++17 toolchain, and either raylib installed with its CMake package or a local unpacked raylib source tree. On Windows, Visual Studio with the Desktop development with C++ workload provides the compiler. Run these commands in the extracted project folder.

```sh
cmake -S . -B build
cmake --build build --config Debug
```

With a Visual Studio generator, run `build\Debug\core_relay.exe`. With a single-configuration generator, run `build/core_relay` or `build\core_relay.exe` on Windows.

If the raylib package is installed outside CMake's search paths, configure with `-DCMAKE_PREFIX_PATH="C:/path/to/raylib/install"`. If you have unpacked the raylib source, configure with `-DRELAY_RAYLIB_SOURCE_DIR="C:/path/to/raylib"` instead. Use a fresh build folder when changing the compiler or dependency location. The starter uses local dependencies, so the lab PCs can build offline after raylib and the compiler are in place.

### Windows example with Visual Studio 2022

Install CMake and Visual Studio 2022 or its Build Tools with the **Desktop development with C++** workload. Download and extract the raylib 5.5 source archive. The raylib path in the command must point to the folder containing its top-level `CMakeLists.txt`.

In PowerShell, open the extracted starter folder (the one containing the starter's `CMakeLists.txt`). Replace the example raylib path with your own.

```powershell
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 -DRELAY_RAYLIB_SOURCE_DIR="C:/Libraries/raylib-5.5"
cmake --build build --config Debug
.\build\Debug\core_relay.exe
```

The setup check is a window titled **Core Relay Starter**. Start the manual's raylib warm-up once that window opens.

To compile just the instructor helpers without a raylib installation, configure a separate build folder with `cmake -S . -B build-core -DRELAY_BUILD_WINDOW=OFF` and build it with `cmake --build build-core`.

[Official raylib releases](https://github.com/raysan5/raylib/releases) · [Raylib examples](https://www.raylib.com/examples.html)

## Provided files

| File | Purpose |
|---|---|
| `src/main.cpp` | Minimal raylib window and frame loop |
| `include/relay_support.hpp` | Shared types and helper declarations |
| `src/relay_support.cpp` | Training-map data, reference plan, support placement and replay validation |

The project leaves the practice grid, click handling, playback controls, BFS, command queues, tick simulation, and DFS maze generation to you. Keep simulation code independent of raylib so the console checks and the window can both call your implementation.

## Training data

`trainingLevel()` and `trainingPlan()` return fresh copies. Coordinates are zero-based. The manual's A3 is `Cell{2, 0}`.

| Tick | Engineer | Scout and cart | Runner |
|---|---|---|---|
| 1 | Moves to B2 and opens gate | Scout reaches B4 and freezes cart at E4 | Moves to B3 |
| 2 | Waits on B2 | Cart stays at E4 | Enters C3 |
| 3 | Waits on B2 | Cart stays at E4 | Collects core at D3 |
| 4 | Returns to A2 | Cart stays at E4 | Delivers at E3 |

## Connect the helpers in Task 6

1. Use your BFS to collect floor positions reachable from the Runner with the gate blocked. Pass those positions and the entire Runner route, including the start and exit, to `supportPlacements()`.
2. Try the returned placements in order. Each puts four distinct support positions off the Runner's route. Use your BFS with the gate blocked to plan Engineer-to-plate and Scout-to-switch routes. Skip any placement missing a route. The helper returns placement candidates in a fixed order for repeatable results.
3. For a placement with valid paths, form a `Plans` value from the three direct routes. Each route excludes its starting tile. Leave the Engineer's queue empty once it reaches the plate so it holds that position.
4. Pass the level, direct plans, and your `ReplayHooks` to `validateReplay()`. Your `start` callback creates fresh simulation state and copies the supplied commands into its queues. Your `step` callback executes one tick and reports Running, Delivered, or Failed. Use a separate simulation instance for these trials so the player’s board stays untouched.
5. The helper tries Scout delays from 0 through 11. It returns the first winning plan and delivery tick, or an empty result. Try the next placement after a rejected replay. If all placements fail, the generator can try the next maze.
