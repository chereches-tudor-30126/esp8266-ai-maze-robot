/*
 * Host-side test and benchmark for include/maze_solver.h
 *
 *   g++ -std=c++11 -O2 -Wall -Wextra -I include test/host/test_maze_solver.cpp -o test_maze && ./test_maze
 *
 * For thousands of random mazes (perfect and "braided" with loops) a simulated
 * robot with perfect motion and perfect sensing is driven by the solver. The
 * test asserts:
 *   - the exit is always found and reached;
 *   - after SEARCH+REFINE the shortest KNOWN route (in cells) equals the true
 *     shortest route of the ground-truth maze (provably optimal in cells);
 *   - the planned speed-run path is physically valid (never crosses a wall),
 *     ends by driving out through the exit, and its cost is never below the
 *     ground-truth optimum (sanity) - the gap above it is reported;
 *   - known-exit mode and "just exit" mode (no speed run) also work.
 * It also reports a time model and compares against a left-hand wall follower.
 */
#include "maze_solver.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <queue>
#include <random>
#include <vector>

using namespace maze;

// time model (milliseconds) - same defaults as config.h
static const uint32_t T_CELL = 1000, T_T90 = 300, T_T180 = 600;
static const uint32_t T_SCAN = 1200;   // 3 sonar scans in a NEW cell
static const uint32_t T_ALIGN = 250;   // single front measurement in a revisited cell

#define CHECK(cond, ...) do { if (!(cond)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); \
    std::printf(__VA_ARGS__); std::printf("\n"); std::exit(1); } } while (0)

static int DX(int d) { return d == EAST ? 1 : (d == WEST ? -1 : 0); }
static int DY(int d) { return d == NORTH ? 1 : (d == SOUTH ? -1 : 0); }

template <uint8_t C, uint8_t R>
struct Maze {
  uint8_t w[C * R];          // ground-truth walls, bit d = wall on side d
  int exitCell, exitDir;
  bool inside(int x, int y) const { return x >= 0 && y >= 0 && x < C && y < R; }

  void generate(std::mt19937& rng, int braidPercent) {
    for (int i = 0; i < C * R; i++) w[i] = 15;
    std::vector<int> stack; std::vector<char> seen(C * R, 0);
    stack.push_back(0); seen[0] = 1;
    while (!stack.empty()) {                       // randomised DFS -> perfect maze
      int c = stack.back(), x = c % C, y = c / C;
      int dirs[4] = {0, 1, 2, 3}; std::shuffle(dirs, dirs + 4, rng);
      bool moved = false;
      for (int k = 0; k < 4; k++) {
        int d = dirs[k], nx = x + DX(d), ny = y + DY(d);
        if (!inside(nx, ny) || seen[ny * C + nx]) continue;
        w[c] &= ~(1 << d); w[ny * C + nx] &= ~(1 << ((d + 2) & 3));
        seen[ny * C + nx] = 1; stack.push_back(ny * C + nx); moved = true; break;
      }
      if (!moved) stack.pop_back();
    }
    for (int c = 0; c < C * R; c++)                // braid: knock down random interior walls
      for (int d = 0; d < 4; d++) {
        int x = c % C, y = c / C, nx = x + DX(d), ny = y + DY(d);
        if (inside(nx, ny) && (w[c] & (1 << d)) && (int)(rng() % 100) < braidPercent) {
          w[c] &= ~(1 << d); w[ny * C + nx] &= ~(1 << ((d + 2) & 3));
        }
      }
    // exit: random boundary edge, not in the start cell (0,0)
    for (;;) {
      int c = rng() % (C * R), d = rng() % 4, x = c % C, y = c / C;
      if (c == 0 || inside(x + DX(d), y + DY(d))) continue;
      w[c] &= ~(1 << d); exitCell = c; exitDir = d; break;
    }
  }
  bool wall(int c, int d) const { return (w[c] >> d) & 1; }
};

// shortest route in cells over a graph given by an 'open' predicate
template <uint8_t C, uint8_t R, class Open>
static int bfsCells(int from, int to, Open open) {
  std::vector<int> dist(C * R, -1); std::queue<int> q; dist[from] = 0; q.push(from);
  while (!q.empty()) {
    int c = q.front(); q.pop();
    for (int d = 0; d < 4; d++) {
      int x = c % C + DX(d), y = c / C + DY(d);
      if (x < 0 || y < 0 || x >= C || y >= R || !open(c, d)) continue;
      int n = y * C + x; if (dist[n] < 0) { dist[n] = dist[c] + 1; q.push(n); }
    }
  }
  return dist[to];
}

// ground-truth time-optimal cost start->exit (+ final move out), Dijkstra on (cell, heading)
template <uint8_t C, uint8_t R>
static uint32_t gtOptimalCost(const Maze<C, R>& m, int startHeading) {
  const int S = C * R * 4; std::vector<uint32_t> dist(S, 0xFFFFFFFFu); std::vector<char> done(S, 0);
  dist[0 * 4 + startHeading] = 0;
  for (;;) {
    int best = -1; for (int s = 0; s < S; s++) if (!done[s] && dist[s] != 0xFFFFFFFFu && (best < 0 || dist[s] < dist[best])) best = s;
    if (best < 0) break;
    done[best] = 1;
    int c = best >> 2, d = best & 3, x = c % C, y = c / C;
    auto rel = [&](int t, uint32_t w) { if (dist[best] + w < dist[t]) dist[t] = dist[best] + w; };
    int nx = x + DX(d), ny = y + DY(d);
    if (m.inside(nx, ny) && !m.wall(c, d)) rel(((ny * C + nx) << 2) | d, T_CELL);
    rel((c << 2) | ((d + 3) & 3), T_T90); rel((c << 2) | ((d + 1) & 3), T_T90); rel((c << 2) | ((d + 2) & 3), T_T180);
  }
  return dist[(m.exitCell << 2) | m.exitDir] + T_CELL;
}

struct Stats { int n = 0; double searchMs = 0, speedMs = 0, optMs = 0, gap = 0, searchMoves = 0, wfMs = 0; int wfOk = 0, wfTried = 0; double wfCommonFlood = 0; int commonN = 0; double speedVsSearch = 0, firstExitMs = 0; };

template <uint8_t C, uint8_t R>
static void runOne(std::mt19937& rng, int braid, bool knownExit, bool fullRun, Stats& st) {
  Maze<C, R> m; m.generate(rng, braid);
  static MazeSolver<C, R> s;
  s.reset(0, 0, NORTH); s.setCosts(T_CELL, T_T90, T_T180); s.setFullRun(fullRun);
  if (knownExit) CHECK(s.setKnownExit(m.exitCell % C, m.exitCell / C, m.exitDir), "setKnownExit");

  auto sense = [&]() {
    const int c = s.y() * C + s.x(), f = s.heading();
    s.observe(m.wall(c, f), m.wall(c, (f + 3) & 3), m.wall(c, (f + 1) & 3));
  };
  s.observeBack(m.wall(0, SOUTH)); sense();

  uint64_t ms = 0, firstExit = 0; bool seenExit = false; int moves = 0; const int limit = 50 * C * R;
  for (int it = 0; it < limit; it++) {
    Step step; Status r = s.nextStep(step);
    if (!seenExit && s.exitFound() && s.x() == s.exitX() && s.y() == s.exitY()) { seenExit = true; firstExit = ms; }
    if (r == ST_READY) break;
    CHECK(r == ST_MOVE, "solver status %d (it=%d, exit known=%d)", (int)r, it, (int)s.exitFound());
    const int c = s.y() * C + s.x();
    CHECK(!m.wall(c, step.heading), "solver tried to drive through a wall");   // physical validity
    ms += (step.turn == 0 ? 0 : step.turn == 2 ? T_T180 : T_T90) + T_CELL; moves++;
    s.commit(step);
    if (s.isVisited(s.x(), s.y())) ms += T_ALIGN; else { ms += T_SCAN; sense(); }
  }
  CHECK(s.phase() == PH_READY, "did not finish");
  CHECK(s.exitFound() && s.exitX() == m.exitCell % C && s.exitY() == m.exitCell / C && s.exitDir() == m.exitDir, "wrong exit");

  if (fullRun) {
    CHECK(s.x() == 0 && s.y() == 0, "not back at start");
    // shortest KNOWN route (cells) must equal the true shortest route
    int known = bfsCells<C, R>(0, m.exitCell, [&](int c, int d) { return (s.knownBits(c) >> d & 1) && !(s.wallBits(c) >> d & 1); });
    int truth = bfsCells<C, R>(0, m.exitCell, [&](int c, int d) { return !m.wall(c, d); });
    CHECK(known == truth, "known shortest %d != true shortest %d", known, truth);
  }

  CHECK(s.planSpeedRun(), "no speed-run path");
  // replay the path on the ground truth
  int x = s.x(), y = s.y(), h = s.heading(); uint32_t cost = 0; const uint16_t len = s.pathLength();
  for (uint16_t i = 0; i < len; i++) {
    Cmd c = s.pathCmd(i); const int cell = y * C + x;
    if (c == CMD_FORWARD) {
      CHECK(!m.wall(cell, h), "path crosses a wall at step %d", i);
      x += DX(h); y += DY(h); cost += T_CELL;
      if (!m.inside(x, y)) { CHECK(i == len - 1 && cell == m.exitCell && h == m.exitDir, "left maze elsewhere than exit"); }
    } else if (c == CMD_LEFT)  { h = (h + 3) & 3; cost += T_T90; }
    else if (c == CMD_RIGHT)   { h = (h + 1) & 3; cost += T_T90; }
    else                       { h = (h + 2) & 3; cost += T_T180; }
  }
  CHECK(!m.inside(x, y), "path does not leave the maze");
  CHECK(cost == s.planCost(), "plan cost mismatch %u vs %u", cost, (unsigned)s.planCost());
  if (fullRun) {
    uint32_t opt = gtOptimalCost<C, R>(m, NORTH);
    CHECK(cost >= opt, "cost below ground-truth optimum?!");
    st.n++; st.searchMs += ms; st.speedMs += cost; st.optMs += opt; st.gap += (double)cost / opt; st.searchMoves += moves;
    st.speedVsSearch += (double)ms / cost; st.firstExitMs += firstExit;
  }
  if (!knownExit && fullRun) {   // wall-follower baseline (left-hand rule, scans every cell visited, incl. revisits)
    st.wfTried++;
    int bx = 0, by = 0, bh = NORTH; uint64_t wms = 0; bool out = false;
    for (int it = 0; it < 20 * C * R && !out; it++) {
      const int cell = by * C + bx; int turn;
      if (!m.wall(cell, (bh + 3) & 3)) turn = -1; else if (!m.wall(cell, bh)) turn = 0; else if (!m.wall(cell, (bh + 1) & 3)) turn = 1; else turn = 2;
      bh = (bh + turn + 4) & 3; wms += T_SCAN + (turn == 0 ? 0 : turn == 2 ? T_T180 : T_T90) + T_CELL;
      bx += DX(bh); by += DY(bh);
      if (!m.inside(bx, by)) out = true;
    }
    if (out) { st.wfOk++; st.wfMs += wms; }
  }
}

template <uint8_t C, uint8_t R>
static void suite(const char* name, int count, int braid) {
  std::mt19937 rng(12345 + C * 100 + braid);
  Stats a, b, c;
  for (int i = 0; i < count; i++) runOne<C, R>(rng, braid, false, true, a);
  for (int i = 0; i < count; i++) runOne<C, R>(rng, braid, true, true, b);
  for (int i = 0; i < count; i++) runOne<C, R>(rng, braid, false, false, c);
  std::printf("%-22s | first exit %6.1f s, full explore %6.1f s, speed run %5.1f s (%.1fx faster), "
              "time-optimal gap +%.1f%% | exit known: %6.1f s | wall-follower: %s\n",
              name, a.firstExitMs / a.n / 1000.0, a.searchMs / a.n / 1000.0, a.speedMs / a.n / 1000.0, a.speedVsSearch / a.n,
              (a.gap / a.n - 1.0) * 100.0, b.searchMs / b.n / 1000.0,
              a.wfOk == 0 ? "never exits" : "see below");
  if (a.wfTried) {
    if (a.wfOk) std::printf("%-22s |   wall-follower exits in %d/%d mazes, mean %.1f s when it does\n", "", a.wfOk, a.wfTried, a.wfMs / a.wfOk / 1000.0);
    else        std::printf("%-22s |   wall-follower exits in 0/%d mazes\n", "", a.wfTried);
  }
}

int main() {
  const int N = 1000;
  std::printf("maze solver host test: %d mazes per row, all assertions on every maze\n", N);
  suite<4, 4>("4x4  perfect",      N, 0);
  suite<4, 4>("4x4  braided 15%",  N, 15);
  suite<8, 8>("8x8  perfect",      N, 0);
  suite<8, 8>("8x8  braided 15%",  N, 15);
  suite<16, 16>("16x16 perfect",   200, 0);
  suite<16, 16>("16x16 braided 15%", 200, 15);
  std::printf("ALL TESTS PASSED\n");
  return 0;
}
