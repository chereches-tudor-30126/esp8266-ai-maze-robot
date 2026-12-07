/*
 * maze_solver.h - hardware-independent maze exploration and speed-run planner
 *
 * Micromouse-style solver for a grid maze, written for small MCUs:
 * no STL, no heap, fixed-size arrays, C++11.
 *
 * Strategy (the classic competition recipe, adapted to a maze whose exit is
 * an opening in the outer wall that may or may not be known in advance):
 *
 *   1. SEARCH  - flood fill (BFS "contour map") over the walls discovered so
 *                far. Unknown walls are assumed open (optimistic), so the
 *                robot is always pulled toward the nearest unexplored
 *                BOUNDARY cell (exit unknown - the exit can only be an
 *                opening in the outer wall) or toward the exit (exit known).
 *                The map is refined every time a new cell is scanned.
 *   2. REFINE  - after the exit is reached, keep exploring ONLY cells that
 *                could still shorten the route (cells lying on an optimistic
 *                shortest path), until the shortest known route start->exit
 *                is provably as short as any route the unknown walls allow.
 *   3. RETURN  - go back to the start over known passages.
 *   4. SPEED   - plan the fastest run start->exit over the known map with a
 *                time-weighted search over (cell, heading) states, so that a
 *                path with fewer/cheaper turns can beat a slightly shorter
 *                zig-zag path. Straight segments are merged by the caller.
 *
 * Conventions: x grows East, y grows North. Headings: 0=N 1=E 2=S 3=W.
 * Turn +1 = clockwise (right), -1 = counter-clockwise (left).
 *
 * Typical call sequence (see src/main.cpp):
 *     solver.reset(x, y, heading);
 *     solver.observeBack(...); solver.observe(front, left, right);
 *     loop { st = solver.nextStep(step);
 *            if (st == ST_MOVE) { drive(step); solver.commit(step);
 *                                 solver.observe(...); }          // scan only new cells
 *            else if (st == ST_READY) { solver.planSpeedRun(); ... break; }
 *            else break; }
 */
#ifndef MAZE_SOLVER_H
#define MAZE_SOLVER_H

#include <stdint.h>

namespace maze {

enum Dir : uint8_t { NORTH = 0, EAST = 1, SOUTH = 2, WEST = 3 };

enum Phase : uint8_t { PH_SEARCH = 0, PH_REFINE = 1, PH_RETURN = 2, PH_READY = 3, PH_FAILED = 4 };

enum Status : uint8_t {
  ST_MOVE = 0,     // 'out' holds the next step
  ST_READY = 1,    // exploration finished -> call planSpeedRun()
  ST_NO_EXIT = 2,  // every reachable cell explored, no exit found
  ST_STUCK = 3     // no route to the current target (bad sensor data / pose drift)
};

enum Cmd : uint8_t { CMD_FORWARD = 0, CMD_LEFT = 1, CMD_RIGHT = 2, CMD_UTURN = 3 };

struct Step {
  int8_t  turn;     // quarter turns to perform first: 0, +1 (right), -1 (left), 2 (U-turn)
  uint8_t heading;  // heading after the turn = direction of the one-cell move
};

const uint16_t INF16 = 0xFFFF;
const uint32_t INF32 = 0xFFFFFFFFu;

template <uint8_t COLS, uint8_t ROWS>
class MazeSolver {
 public:
  enum { N = COLS * ROWS, STATES = 4 * N, MAX_PATH = 4 * N + 2 };

  MazeSolver() : stepCost_(1000), turn90Cost_(300), turn180Cost_(600), fullRun_(true) {
    reset(0, 0, NORTH);
  }

  /* Costs in any consistent unit (milliseconds recommended): one cell forward,
   * one 90-degree turn, one 180-degree turn. Used by planSpeedRun(). */
  void setCosts(uint16_t step, uint16_t turn90, uint16_t turn180) {
    stepCost_ = step; turn90Cost_ = turn90; turn180Cost_ = turn180;
  }

  /* true : SEARCH -> REFINE -> RETURN -> READY at start (then speed run)
   * false: SEARCH -> READY at the exit cell (just drive out)               */
  void setFullRun(bool full) { fullRun_ = full; }

  void reset(uint8_t x, uint8_t y, uint8_t heading) {
    for (uint16_t i = 0; i < N; i++) { wall_[i] = 0; known_[i] = 0; visited_[i] = 0; }
    startX_ = x_ = x; startY_ = y_ = y; startHeading_ = heading_ = heading & 3;
    exitFound_ = false; exitX_ = exitY_ = exitDir_ = 0;
    phase_ = PH_SEARCH; failStatus_ = ST_STUCK;
    pathLen_ = 0; planCost_ = 0;
  }

  /* Optional: the exit is known in advance. (x,y) is the boundary cell and
   * 'dir' the side that opens to the outside. Returns false if invalid. */
  bool setKnownExit(uint8_t x, uint8_t y, uint8_t dir) {
    uint8_t nx = 0, ny = 0;
    if (x >= COLS || y >= ROWS || dir > 3 || neighbor(x, y, dir, nx, ny)) return false;
    exitFound_ = true; exitX_ = x; exitY_ = y; exitDir_ = dir;
    return true;
  }

  /* ---- sensing ------------------------------------------------------- */

  /* Walls seen from the current cell, relative to the current heading.
   * Marks the cell as visited. Detects an exit when a boundary side is open. */
  void observe(bool wallFront, bool wallLeft, bool wallRight) {
    visited_[idx(x_, y_)] = 1;
    const uint8_t f = heading_, l = (heading_ + 3) & 3, r = (heading_ + 1) & 3;
    setEdge(x_, y_, f, wallFront);
    setEdge(x_, y_, l, wallLeft);
    setEdge(x_, y_, r, wallRight);
    if (!wallFront) checkExit(f);
    if (!wallLeft)  checkExit(l);
    if (!wallRight) checkExit(r);
  }

  /* Rear wall (only needed in the start cell: elsewhere the cell we came
   * from is known to be open). An open rear side is treated as the entrance,
   * never as the exit. */
  void observeBack(bool wallBack) { setEdge(x_, y_, (heading_ + 2) & 3, wallBack); }

  /* ---- planning ------------------------------------------------------ */

  Status nextStep(Step& out) {
    for (uint8_t guard = 0; guard < 8; guard++) {
      switch (phase_) {
        case PH_SEARCH: {
          const uint16_t cur = idx(x_, y_);
          bfsInit(dist_);
          if (exitFound_) {
            const uint16_t e = idx(exitX_, exitY_);
            if (cur == e) { phase_ = fullRun_ ? PH_REFINE : PH_READY; continue; }
            bfsSeed(dist_, e);
          } else {
            // The exit is an opening in the OUTER wall, so only boundary cells
            // can ever reveal it: flood from the unvisited boundary cells.
            // Interior cells are crossed on the way but never need a detour.
            uint16_t targets = 0;
            for (uint16_t i = 0; i < N; i++)
              if (!visited_[i] && isBoundary(i)) { bfsSeed(dist_, i); targets++; }
            if (targets == 0) return fail(ST_NO_EXIT);
          }
          bfsRun(dist_, true);
          if (dist_[cur] == INF16) return fail(exitFound_ ? ST_STUCK : ST_NO_EXIT);
          return stepDownhill(dist_, true, out);
        }
        case PH_REFINE:
          if (!prepareRefine()) { phase_ = PH_RETURN; continue; }
          return stepDownhill(dist_, true, out);
        case PH_RETURN: {
          const uint16_t s = idx(startX_, startY_);
          if (idx(x_, y_) == s) { phase_ = PH_READY; continue; }
          bfsInit(dist_); bfsSeed(dist_, s); bfsRun(dist_, false);
          return stepDownhill(dist_, false, out);
        }
        case PH_READY:  return ST_READY;
        case PH_FAILED: return failStatus_;
      }
    }
    return fail(ST_STUCK);
  }

  /* Update the pose after the robot physically executed 'step'. The edge
   * crossed is known to be open. Call observe() afterwards. */
  void commit(const Step& step) {
    heading_ = step.heading & 3;
    setEdge(x_, y_, heading_, false);
    uint8_t nx = 0, ny = 0;
    if (neighbor(x_, y_, heading_, nx, ny)) { x_ = nx; y_ = ny; }
  }

  /* Fastest route from the current pose to the exit over KNOWN open edges,
   * minimising the sum of step/turn costs. The result ends with the move
   * through the exit opening. Returns false if no route exists. */
  bool planSpeedRun() {
    pathLen_ = 0; planCost_ = 0;
    if (!exitFound_) return false;
    const uint16_t startState = state(idx(x_, y_), heading_);
    const uint16_t goalState  = state(idx(exitX_, exitY_), exitDir_);

    for (uint16_t s = 0; s < STATES; s++) { cost_[s] = INF32; pred_[s] = 0xFFFF; inq_[s] = 0; }
    uint16_t head = 0, tail = 0, count = 0;
    cost_[startState] = 0; sq_[tail] = startState; tail = (tail + 1) % STATES; count++; inq_[startState] = 1;

    while (count > 0) {
      const uint16_t s = sq_[head]; head = (head + 1) % STATES; count--; inq_[s] = 0;
      const uint16_t cell = s >> 2; const uint8_t dir = s & 3;
      uint8_t nx = 0, ny = 0;
      if (passable(cell, dir, false) && neighbor(cell % COLS, cell / COLS, dir, nx, ny))
        relax(s, state(idx(nx, ny), dir), stepCost_, tail, count);
      relax(s, state(cell, (dir + 3) & 3), turn90Cost_,  tail, count);
      relax(s, state(cell, (dir + 1) & 3), turn90Cost_,  tail, count);
      relax(s, state(cell, (dir + 2) & 3), turn180Cost_, tail, count);
    }
    if (cost_[goalState] == INF32) return false;

    uint16_t n = 0, s = goalState;
    while (s != startState) {
      const uint16_t p = pred_[s];
      if (p == 0xFFFF || n >= MAX_PATH - 1) return false;
      path_[n++] = cmdBetween(p, s);
      s = p;
    }
    for (uint16_t i = 0; i < n / 2; i++) { uint8_t t = path_[i]; path_[i] = path_[n - 1 - i]; path_[n - 1 - i] = t; }
    path_[n++] = CMD_FORWARD;                        // drive out through the exit
    pathLen_ = n;
    planCost_ = cost_[goalState] + stepCost_;
    return true;
  }

  /* ---- accessors ----------------------------------------------------- */
  uint16_t pathLength() const { return pathLen_; }
  Cmd      pathCmd(uint16_t i) const { return (Cmd)path_[i]; }
  uint32_t planCost() const { return planCost_; }

  uint8_t x() const { return x_; }
  uint8_t y() const { return y_; }
  uint8_t heading() const { return heading_; }
  uint8_t startX() const { return startX_; }
  uint8_t startY() const { return startY_; }
  uint8_t startHeading() const { return startHeading_; }
  Phase   phase() const { return phase_; }
  bool    exitFound() const { return exitFound_; }
  uint8_t exitX() const { return exitX_; }
  uint8_t exitY() const { return exitY_; }
  uint8_t exitDir() const { return exitDir_; }
  bool    isVisited(uint8_t x, uint8_t y) const { return visited_[idx(x, y)] != 0; }
  uint8_t wallBits(uint16_t cell) const { return wall_[cell]; }
  uint8_t knownBits(uint16_t cell) const { return known_[cell]; }
  uint16_t visitedCount() const { uint16_t c = 0; for (uint16_t i = 0; i < N; i++) c += visited_[i]; return c; }

 private:
  static uint16_t idx(uint8_t x, uint8_t y) { return (uint16_t)y * COLS + x; }
  static uint16_t state(uint16_t cell, uint8_t dir) { return (uint16_t)((cell << 2) | dir); }
  static bool isBoundary(uint16_t cell) {
    const uint8_t x = cell % COLS, y = cell / COLS;
    return x == 0 || y == 0 || x == COLS - 1 || y == ROWS - 1;
  }
  static uint8_t  bit(uint8_t d) { return (uint8_t)(1u << d); }
  static int8_t   dx(uint8_t d) { return d == EAST ? 1 : (d == WEST ? -1 : 0); }
  static int8_t   dy(uint8_t d) { return d == NORTH ? 1 : (d == SOUTH ? -1 : 0); }

  static bool neighbor(uint8_t x, uint8_t y, uint8_t d, uint8_t& nx, uint8_t& ny) {
    const int ix = (int)x + dx(d), iy = (int)y + dy(d);
    if (ix < 0 || iy < 0 || ix >= COLS || iy >= ROWS) return false;
    nx = (uint8_t)ix; ny = (uint8_t)iy;
    return true;
  }

  Status fail(Status s) { phase_ = PH_FAILED; failStatus_ = s; return s; }

  void setEdge(uint8_t x, uint8_t y, uint8_t d, bool isWall) {
    const uint16_t i = idx(x, y);
    known_[i] |= bit(d);
    if (isWall) wall_[i] |= bit(d); else wall_[i] &= (uint8_t)~bit(d);
    uint8_t nx = 0, ny = 0;
    if (neighbor(x, y, d, nx, ny)) {                 // mirror on the neighbouring cell
      const uint16_t j = idx(nx, ny); const uint8_t o = (d + 2) & 3;
      known_[j] |= bit(o);
      if (isWall) wall_[j] |= bit(o); else wall_[j] &= (uint8_t)~bit(o);
    }
  }

  void checkExit(uint8_t d) {
    uint8_t nx = 0, ny = 0;
    if (!exitFound_ && !neighbor(x_, y_, d, nx, ny)) {
      exitFound_ = true; exitX_ = x_; exitY_ = y_; exitDir_ = d;
    }
  }

  /* An edge can be crossed if it is known open, or - in optimistic mode -
   * if its state is still unknown. Edges leaving the grid are never part
   * of the flood graph. */
  bool passable(uint16_t cell, uint8_t d, bool optimistic) const {
    uint8_t nx = 0, ny = 0;
    if (!neighbor(cell % COLS, cell / COLS, d, nx, ny)) return false;
    if (known_[cell] & bit(d)) return !(wall_[cell] & bit(d));
    return optimistic;
  }

  /* --- breadth-first flood fill ("contour map") ---------------------- */
  void bfsInit(uint16_t* out) { for (uint16_t i = 0; i < N; i++) out[i] = INF16; qh_ = qt_ = 0; }
  void bfsSeed(uint16_t* out, uint16_t c) { if (out[c] != 0) { out[c] = 0; q_[qt_++] = c; } }
  void bfsRun(uint16_t* out, bool optimistic) {
    while (qh_ < qt_) {
      const uint16_t c = q_[qh_++];
      for (uint8_t d = 0; d < 4; d++) {
        if (!passable(c, d, optimistic)) continue;
        uint8_t nx = 0, ny = 0;
        neighbor(c % COLS, c / COLS, d, nx, ny);
        const uint16_t n = idx(nx, ny);
        if (out[n] == INF16) { out[n] = out[c] + 1; q_[qt_++] = n; }
      }
    }
  }

  /* Move to the neighbour whose flood value is one lower. Ties are broken
   * in favour of going straight, then right, then left, then back. */
  Status stepDownhill(const uint16_t* d, bool optimistic, Step& out) {
    const uint16_t cur = idx(x_, y_);
    if (d[cur] == INF16 || d[cur] == 0) return fail(ST_STUCK);
    static const uint8_t order[4] = {0, 1, 3, 2};
    for (uint8_t k = 0; k < 4; k++) {
      const uint8_t rel = order[k];
      const uint8_t dir = (heading_ + rel) & 3;
      uint8_t nx = 0, ny = 0;
      if (!neighbor(x_, y_, dir, nx, ny) || !passable(cur, dir, optimistic)) continue;
      if ((uint16_t)(d[idx(nx, ny)] + 1) == d[cur]) {
        out.heading = dir;
        out.turn = (rel == 0) ? 0 : (rel == 1) ? 1 : (rel == 3) ? -1 : 2;
        return ST_MOVE;
      }
    }
    return fail(ST_STUCK);
  }

  /* After the exit has been reached: is the best route still improvable?
   * A cell can improve it only if it is unvisited and lies on some
   * optimistic shortest start->exit route (fs + fe == dOpt). If the known
   * shortest route already equals the optimistic bound, we are done. */
  bool prepareRefine() {
    const uint16_t s = idx(startX_, startY_), e = idx(exitX_, exitY_);
    bfsInit(fs_); bfsSeed(fs_, s); bfsRun(fs_, true);
    bfsInit(fe_); bfsSeed(fe_, e); bfsRun(fe_, true);
    bfsInit(dist_); bfsSeed(dist_, s); bfsRun(dist_, false);
    const uint16_t dOpt = fs_[e], dKnown = dist_[e];
    if (dOpt == INF16 || dKnown == dOpt) return false;
    bfsInit(dist_);
    uint16_t seeds = 0;
    for (uint16_t i = 0; i < N; i++)
      if (!visited_[i] && fs_[i] != INF16 && fe_[i] != INF16 && (uint32_t)fs_[i] + fe_[i] == dOpt) {
        bfsSeed(dist_, i); seeds++;
      }
    if (!seeds) return false;
    bfsRun(dist_, true);
    return true;
  }

  void relax(uint16_t from, uint16_t to, uint16_t w, uint16_t& tail, uint16_t& count) {
    const uint32_t nc = cost_[from] + w;
    if (nc < cost_[to]) {
      cost_[to] = nc; pred_[to] = from;
      if (!inq_[to]) { inq_[to] = 1; sq_[tail] = to; tail = (tail + 1) % STATES; count++; }
    }
  }

  static uint8_t cmdBetween(uint16_t p, uint16_t s) {
    if ((p >> 2) != (s >> 2)) return CMD_FORWARD;
    const uint8_t diff = ((s & 3) - (p & 3)) & 3;
    return diff == 1 ? CMD_RIGHT : (diff == 3 ? CMD_LEFT : CMD_UTURN);
  }

  uint8_t  wall_[N], known_[N], visited_[N];
  uint16_t dist_[N], fs_[N], fe_[N], q_[N];
  uint16_t qh_, qt_;
  uint32_t cost_[STATES];
  uint16_t pred_[STATES], sq_[STATES];
  uint8_t  inq_[STATES];
  uint8_t  path_[MAX_PATH];
  uint16_t pathLen_;
  uint32_t planCost_;

  uint16_t stepCost_, turn90Cost_, turn180Cost_;
  bool     fullRun_;
  uint8_t  x_, y_, heading_, startX_, startY_, startHeading_;
  bool     exitFound_;
  uint8_t  exitX_, exitY_, exitDir_;
  Phase    phase_;
  Status   failStatus_;
};

}  // namespace maze

#endif  // MAZE_SOLVER_H
