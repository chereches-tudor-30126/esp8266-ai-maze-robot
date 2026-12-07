# Maze solver: flood fill + turn-optimised speed run

The autonomous maze mode uses the strategy that wins micromouse competitions: **explore with flood fill, prove the shortest route, then run it as fast as the robot can**. The implementation is [`include/maze_solver.h`](../include/maze_solver.h): header-only, no STL, no heap, no Arduino dependency, so the exact same code is unit-tested on a PC and runs on the ESP8266.

## Why not "wall following" or random avoidance?

The original reactive mode (`Stop & Look`, still available as a baseline) has no memory of the maze: it turns toward the freer side and uses a small oscillation detector to escape corners. That works in simple spaces but can loop indefinitely and never gets faster on a second attempt. A flood-fill solver builds a wall map, always knows the distance to its target, and gives a **provably shortest route** that can be replayed.

## Model

- The maze is a `MAZE_COLS x MAZE_ROWS` grid of square cells (`config.h`). `x` grows East, `y` grows North, headings are `0=N 1=E 2=S 3=W`.
- Each cell stores a 4-bit *wall* mask and a 4-bit *known* mask (an edge can be *unknown*, *known wall* or *known open*). Every observation is mirrored on the neighbouring cell so the two views of an edge never disagree.
- The **exit** is an opening in the outer wall. It can be unknown (the robot finds it) or configured (`MAZE_EXIT_KNOWN`).

## Algorithm

| Phase | What happens | Target of the flood |
|---|---|---|
| **SEARCH** | At each new cell the robot scans front/left/right (turret at 90°/180°/0°), updates the map, recomputes the flood (BFS) and steps to the neighbour with a distance one lower. Unknown edges are treated as open (*optimistic* flood). | Exit unknown: nearest **unvisited boundary cell** (the exit can only be on the boundary, so interior cells are crossed but never detoured to). Exit known: the exit cell. |
| **REFINE** | After the exit is reached, keep exploring only cells that lie on some optimistic shortest route start→exit (`fs + fe == dOpt`). Stop when the shortest *known* route equals the optimistic bound. | Unvisited cells on a potential shorter route. |
| **RETURN** | Drive back to the start over known open edges (*conservative* flood: unknown = wall). | Start cell. |
| **SPEED RUN** | Dijkstra-style (SPFA) search over `(cell, heading)` states with costs *1 cell = `TIME_CELL_MS`*, *90° = `TIME_TURN_90_MS`*, *180° = `TIME_TURN_180_MS`*. A slightly longer path with fewer turns can win. Consecutive forward moves are merged into one continuous drive. | Exit, then one more step out. |

Details that matter on a real robot:

- **No rescans.** Walls of visited cells are known, so revisited cells only get one front-distance measurement used to correct position drift.
- **Dead-reckoning reset.** With no encoders, every scan with a wall ahead nudges the robot to the calibrated distance from that wall (`FRONT_WALL_TARGET_CM`), and the speed run re-aligns after each straight segment.
- **Tie-breaking.** When several neighbours have the same flood value the solver prefers going straight, then right, then left, then back, which reduces slow stop-and-turn manoeuvres.
- **Failure modes are explicit:** `NO_EXIT` (every boundary cell visited, no opening) and `STUCK` (no route to the target, which means sensor errors or pose drift).

Complexity is tiny: one flood is `O(cells)`; the speed-run planner is `O(4·cells)` states. Memory is about `51 bytes x cells` (4x4 = 0.8 KB, 8x8 = 3.3 KB, 16x16 = 13 KB).

## Verification on a PC

`test/host/test_maze_solver.cpp` drives the solver with a simulated robot (perfect motion and sensing) on thousands of random mazes, both *perfect* (tree) and *braided* (15 % of interior walls removed, so loops exist). On every maze it asserts that:

1. the exit is found and reached, and the solver never commands a move through a wall;
2. after SEARCH+REFINE the shortest **known** route (in cells) equals the **true** shortest route of the ground-truth maze;
3. the speed-run path is physically valid, ends by driving out through the exit, and its cost matches the planner's cost and is never below the ground-truth time optimum;
4. the *known-exit* and *just-exit* (`MAZE_FULL_RUN false`) modes also work.

Run it with:

```bash
g++ -std=c++11 -O2 -Wall -Wextra -I include test/host/test_maze_solver.cpp -o test_maze && ./test_maze
```

Results (1000 mazes per 4x4 / 8x8 row, 200 per 16x16 row; start in a corner, random exit on the boundary). Times come from a time model, **not from hardware**: 1.0 s per cell, 0.3 s per 90° turn, 0.6 s per 180° turn, 1.2 s to scan a new cell, 0.25 s to align in a visited cell.

| Maze | First exit | Full exploration (SEARCH+REFINE+RETURN) | Speed run | Speed run vs exploration | Gap to time-optimal path | Left-wall follower (first exit) |
|---|---|---|---|---|---|---|
| 4x4 perfect | 21.3 s | 32.5 s | 10.6 s | 2.9x faster | +6.2 % | 39.0 s |
| 4x4 braided | 18.5 s | 26.9 s | 7.6 s | 3.5x faster | +8.2 % | 26.0 s |
| 8x8 perfect | 82.2 s | 118.8 s | 31.5 s | 3.7x faster | +2.7 % | 156.3 s |
| 8x8 braided | 50.9 s | 76.6 s | 13.9 s | 5.5x faster | +5.1 % | 63.8 s |
| 16x16 perfect | 305.9 s | 435.0 s | 108.0 s | 4.5x faster | +1.0 % | 601.8 s |
| 16x16 braided | 128.7 s | 229.3 s | 25.4 s | 9.4x faster | +3.2 % | 135.9 s |

Reading the table honestly:

- The speed run is the point of the algorithm: **3x to 9x faster** than the exploration run, and within 1 to 8 % of the best path that exists in the whole maze (the gap exists because the explored part of the maze does not always contain the time-optimal route).
- The wall follower reaches the exit in every test maze **because the start is a boundary cell and the exit is on the boundary**; it would loop forever from an interior start in a maze with loops. It also never produces a faster second run. In the 16x16 braided case it is nearly tied on the first exit (135.9 s vs 128.7 s), so flood fill's advantage is mostly the map and the speed run, not the first arrival.
- All numbers assume perfect execution. Real motion drift is the dominant risk (see below).

## Calibrating for your robot

The solver is exact; the robot is not. Open-loop timing is the weakest link, so tune in this order (the web UI has buttons for the first three):

1. **`TIME_CELL_MS`**: press *1 CELL* and adjust until the robot advances exactly one cell (`CELL_CM`). Recalibrate if the battery level changes noticeably.
2. **`TIME_TURN_90_MS`** and **`TIME_TURN_180_MS`**: press *TURN 90°* / *TURN 180°* until the heading is exact.
3. **`FRONT_WALL_TARGET_CM`**: place the robot centred in a cell facing a wall and read the front distance in the *CALIBRATE* panel; use that value.
4. **`WALL_DETECT_CM`** (default 0.75 x cell): must be larger than the centred-wall reading and smaller than the distance to the wall of the *next* cell.
5. Set `MAZE_COLS`, `MAZE_ROWS`, `CELL_CM`, the start pose and (optionally) the known exit.

## Known limitations

- **Open-loop motion.** No encoders, no gyroscope: drift accumulates over long runs. The wall-ahead alignment bounds it, but a maze with long straight corridors without a front wall to align to will drift more. Wheel encoders or an IMU are the first upgrade.
- **Wall decisions rely on a single median reading** per side; a false "open" on a boundary cell would be taken as an exit.
- **Uniform speed.** Search and speed run use the same PWM. Faster speed-run speeds need their own `TIME_CELL_MS`, plus acceleration profiles, diagonal moves and curved turns for competition-level times.
- **Refinement criterion is in cells**, then the final path is optimised in time over what was explored.
- Validation so far is in simulation with ideal motion and sensing; real-world results depend on calibrating the timing constants above. Start with a small maze.
