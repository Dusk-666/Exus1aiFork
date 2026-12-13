/* -----------------------------------------------------------------------------
 * astar.h - A* on the occupancy grid (brief section 5b), as a parallel option.
 *
 * TWO LAYERS, SO THE PLANNER IS TESTABLE WITHOUT A SENSOR
 * -------------------------------------------------------
 *   astar_grid_t   a small 10 cm boolean grid (blocked / unknown), either built
 *                  from the OGM by pooling + inflation, or filled directly by a
 *                  test.  Nothing in it is a pointer into the OGM.
 *   astar_plan()   the search itself: 4-neighbour, binary heap, Manhattan
 *                  heuristic, static work arrays.  No allocation, no I/O.
 *
 * WHY 10 cm AND 4-NEIGHBOUR (decision D1/D3)
 * ------------------------------------------
 * 10 cm over the same 4 m window is 40x40 = 1 600 cells, so g + came-from +
 * heap fit in ~8 KB next to the 6.4 KB OGM.  The OGM stays at 50 mm because
 * that is the mapping resolution.  4-neighbour, not 8: the controller in
 * path.c is good at axis-aligned motion and an 8-neighbour path would ask it
 * for a diagonal-plus-turn every other cell.  A diagonal step is a separate
 * work package (needs a pure-pursuit controller), not a flag.
 *
 * COSTS AND THE UNKNOWN
 * ---------------------
 * free = 1, unknown = 3.  Unknown is TRAVERSABLE on purpose: the brief says the
 * maze is unknown and the start/exit coordinates are given, so exploration is
 * "optimistic plan, drive, re-plan".  Charging 3 makes the planner prefer a
 * known corridor when one exists without ever declaring the unknown world
 * impassable - the collision guard, not the map, is the hard stop.
 *
 * INFLATION
 * ---------
 * An occupied 50 mm cell blocks every planning cell whose 2x2 OGM footprint is
 * within ASTAR_INFLATE_OGM_CELLS (3 cells = 150 mm) of it.  That is the robot
 * radius (100 mm) plus clearance (20 mm), rounded up to the OGM grid; the guard
 * uses the same 150 mm.  150 mm is exactly the self-occlusion radius measured
 * on the chassis (maze.h MAZE_SELF_RANGE_MM), which is not a coincidence: the
 * two numbers describe the same body.
 * -------------------------------------------------------------------------- */

#ifndef ASTAR_H
#define ASTAR_H

#include <stdint.h>

/* Planning resolution and capacity.  100 mm / 40x40 = 4.0 m, the same window
 * the 80x80 OGM covers after 2x2 pooling. */
#define ASTAR_PLAN_MM              100
#define ASTAR_MAX_SIDE             40U
#define ASTAR_MAX_CELLS            (ASTAR_MAX_SIDE * ASTAR_MAX_SIDE)

/* Inflation radius, in 50 mm OGM cells: 3 cells = 150 mm. */
#define ASTAR_INFLATE_OGM_CELLS    5U

/* Inner radius for hard blocking: 1 cell = 50 mm (true obstacle buffer). */
#define ASTAR_INFLATE_INNER_CELLS  1U

/* Step costs.  The heuristic must never overestimate, so it is Manhattan * 1
 * (the cheapest possible step). */
#define ASTAR_COST_FREE            1U
#define ASTAR_COST_UNKNOWN         3U
#define ASTAR_COST_HIGH            50U   /* inflation zone: passable but expensive */

typedef enum
{
  ASTAR_OK = 0,
  ASTAR_NO_PATH = 1,
  ASTAR_ERR_ARGUMENT = -1,
  ASTAR_ERR_GRID = -2,       /* grid not initialised / bad dimensions        */
  ASTAR_ERR_OUTSIDE = -3,    /* start or goal outside the planning grid      */
  ASTAR_ERR_BLOCKED = -4     /* start/goal inside an inflated obstacle       */
} astar_result_t;

typedef struct
{
  int32_t  min_x_mm;   /* pose-frame x of the left edge of column 0 */
  int32_t  min_y_mm;
  uint16_t cols;       /* 1..ASTAR_MAX_SIDE */
  uint16_t rows;
  uint8_t  from_ogm;   /* use the underlying map for path clearance */
  /* Bitmaps, one bit per cell, row-major.  blocked wins over high_cost wins over unknown. */
  uint8_t  blocked[(ASTAR_MAX_CELLS + 7U) / 8U];
  uint8_t  high_cost[(ASTAR_MAX_CELLS + 7U) / 8U];
  uint8_t  unknown[(ASTAR_MAX_CELLS + 7U) / 8U];
} astar_grid_t;

typedef struct
{
  int32_t x_mm;
  int32_t y_mm;
} astar_point_t;

typedef struct
{
  uint16_t expanded;       /* nodes popped (the A* work metric)             */
  uint16_t path_cells;     /* cells in the raw 4-neighbour path             */
  uint16_t path_points;    /* turn points actually written                  */
  uint16_t unknown_cells;  /* path cells traversed at unknown cost          */
  uint32_t path_len_mm;    /* along the cell centres, plus the two ends      */
  uint8_t  truncated;      /* the path had more turns than max_points       */
  uint8_t  start_unblocked;/* start was inside inflation and was released  */
  uint8_t  goal_unblocked;
} astar_stats_t;

/* ========================================================================== */
/* Grid construction                                                          */
/* ========================================================================== */
/* Empty grid: every cell free, origin and size as given.  Returns 0, or
 * ASTAR_ERR_ARGUMENT/ASTAR_ERR_GRID for a bad rectangle. */
int astar_grid_init(astar_grid_t *g, int32_t min_x_mm, int32_t min_y_mm,
                    uint16_t cols, uint16_t rows);

/* Set one cell.  Returns 0 on success, -1 for a null grid / out-of-range cell. */
int astar_grid_set(astar_grid_t *g, uint16_t col, uint16_t row,
                   uint8_t blocked, uint8_t unknown);

uint8_t astar_grid_blocked(const astar_grid_t *g, uint16_t col, uint16_t row);
uint8_t astar_grid_unknown(const astar_grid_t *g, uint16_t col, uint16_t row);

/* Inflation cost band: traversable, but charged ASTAR_COST_HIGH_PER_CELL.
 * Outside the hard inner ring the planner prefers a wide berth rather than
 * refusing the move, which is what keeps a 700 mm corridor passable. */
uint8_t astar_grid_high_cost(const astar_grid_t *g, uint16_t col, uint16_t row);

/* Build the planning grid from the current OGM: 2x2 pooling, occupied cells
 * inflated by ASTAR_INFLATE_OGM_CELLS, cells that are not all FREE marked
 * unknown.  Needs ogm_begin() to have been called; returns ASTAR_ERR_GRID if
 * not, or if the pooled grid would be empty. */
int astar_grid_from_ogm(astar_grid_t *g);

/* Locally relax inflation around a blocked start. Call immediately after
 * astar_grid_from_ogm(g), with that same grid. Returns 1 if the start is
 * available, 0 if it remains blocked or lies outside the grid. */
uint8_t astar_grid_relax_start(astar_grid_t *g, int32_t x_mm, int32_t y_mm);

/* ========================================================================== */
/* Search                                                                     */
/* ========================================================================== */
/* Plan from (start_x, start_y) to (goal_x, goal_y), both in the pose frame.
 *
 * Writes turn points (not every cell) into out[], which is what the existing
 * controller needs: the first point is the exact start, the last is the exact
 * goal, and intermediate points are the cell centres where the direction
 * changes.  If the path has more turns than max_points the first max_points are
 * written, stats->truncated is set and ASTAR_OK is returned - a receding-horizon
 * caller re-plans on the next cycle.
 *
 * ASTAR_NO_PATH is a normal answer, not an error: the OGM may simply not know a
 * route yet.
 *
 * Not thread-safe: the work arrays are static.  PathGen task only (single caller). */
astar_result_t astar_plan(const astar_grid_t *g,
                          int32_t start_x_mm, int32_t start_y_mm,
                          int32_t goal_x_mm, int32_t goal_y_mm,
                          astar_point_t *out, uint16_t max_points,
                          uint16_t *out_count, astar_stats_t *stats);

/* Convenience: build the planning grid from the OGM and plan in one call. */
astar_result_t astar_plan_ogm(int32_t start_x_mm, int32_t start_y_mm,
                              int32_t goal_x_mm, int32_t goal_y_mm,
                              astar_point_t *out, uint16_t max_points,
                              uint16_t *out_count, astar_stats_t *stats);

/* Human-readable result, for the console and the tests. */
const char *astar_result_text(astar_result_t r);

#endif /* ASTAR_H */
