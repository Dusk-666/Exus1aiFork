/* -----------------------------------------------------------------------------
 * path_smooth.h - A* turn points -> a dense, drivable path (continuous mode).
 *
 * 【中文】把 A* 的格子拐点变成"能边走边转"的连续路径：
 *   1. 视线简化：在膨胀后的规划栅格上，能直线连通的拐点之间直接连线
 *      （台阶状路径变成斜线）；
 *   2. 拐角圆弧：每个拐角用一段相切圆弧代替直角，半径目标 200 mm，
 *      圆弧碰到膨胀区就减半重试，太小就保留尖角（交给控制器原地转）；
 *   3. 等距重采样：每 PSM_STEP_MM 一个点，末点精确落在终点。
 *   另有三个给"滚动时域"用的工具：投影（车在路径上走到哪了）、
 *   代价（这条路现在还通不通、多贵）、时域截取（取前 16 个点进 Q_Path）。
 *
 * WHY THIS IS A SEPARATE, PURE MODULE
 * -----------------------------------
 * Everything here is geometry on an astar_grid_t: no OGM, no RTOS, no HAL.
 * The host tests feed it hand-built grids, and the closed-loop simulator feeds
 * it the grid A* actually planned on.  maze.c owns WHEN it runs; this file
 * owns only WHAT the path looks like.
 *
 * THE UNKNOWN RULE
 * ----------------
 * A* drives through UNKNOWN cells at cost 3 on purpose (optimistic
 * exploration).  A shortcut must not use that licence to cut a corner through
 * unknown space A* itself avoided: a sample in an unknown cell is accepted only
 * within PSM_UNKNOWN_SLACK_MM of the polyline it replaces.  Blocked (inflated)
 * cells are never accepted, except in the start and goal cells - the same
 * exemption astar_plan() makes, for the same reason (a car parked inside the
 * inflation ring must still be able to leave).
 * -------------------------------------------------------------------------- */

#ifndef PATH_SMOOTH_H
#define PATH_SMOOTH_H

#include <stdint.h>

#include "astar.h"
#include "path.h"

#define PSM_STEP_MM            60      /* output spacing (user spec: 50-100)  */
#define PSM_CORNER_R_MIN_MM    40.0f   /* smaller than this: keep a sharp turn*/
#define PSM_UTURN_DEG          150.0f  /* sharper turns are never rounded     */
#define PSM_UNKNOWN_SLACK_MM   100.0f  /* see "the unknown rule" above        */
#define PSM_SAMPLE_MM          25.0f   /* line-of-sight sampling step         */
#define PSM_ARC_SAMPLE_MM      20.0f   /* arc construction step               */
#define PSM_LOS_MAX_SPAN       16U     /* shortcut at most this many vertices */
/* Clearance from the round chassis centre to occupied OGM cells. */
#define PSM_WALL_MM 120.0f
#define PSM_START_WALL_MM 50.0f  /* start_blocked threshold at the current pose */
#define PSM_BODY_FORWARD_MM 45.0f

#define PSM_EXEMPT_MM          120.0f  /* psm_cost: ignore cells this close to
                                        * the car and to the path's end      */
#define PSM_MAX_POINTS         200U    /* 12 m at 60 mm                       */

#define PSM_COST_BLOCKED       0xFFFFFFFFUL

typedef struct
{
  int16_t x_mm;
  int16_t y_mm;
} psm_point_t;

typedef struct
{
  uint16_t in_points;     /* A* turn points                                 */
  uint16_t los_points;    /* after line-of-sight simplification            */
  uint16_t arcs;          /* corners rounded                               */
  uint16_t arcs_shrunk;   /* of those, with a radius below the available maximum  */
  uint16_t corners_sharp; /* corners left sharp (U-turn / no room / blocked)*/
  uint16_t out_points;
  uint8_t  truncated;     /* ran out of output slots before the goal       */
  uint32_t len_mm;        /* length of the emitted path                    */
} psm_stats_t;

/* Line-of-sight simplification.  out[0] = in[0], out[last] = in[n-1].
 * Returns the number of points written (0 on bad arguments). */
uint16_t psm_simplify(const astar_grid_t *g, const astar_point_t *in, uint16_t n,
                      astar_point_t *out, uint16_t cap);

/* Simplify + round corners + resample.  `poly` is astar_plan()'s output: the
 * exact start, turn points, the exact goal.  Returns the number of points
 * written to out (>= 1), or -1 on bad arguments.  out[0] is the start; the
 * last point is the goal unless stats->truncated. */
int psm_build(const astar_grid_t *g, const astar_point_t *poly, uint16_t n,
              psm_point_t *out, uint16_t cap, psm_stats_t *stats);

/* Index of the path point nearest (x, y), searched in [from, from + window].
 * The window is what keeps a dead-end path, which runs out and back over the
 * same floor, from snapping the car onto its own return leg.  *dist_mm may be
 * NULL.  Returns `from` for an empty range. */
/* Check clearance from the chassis centre for a given axle position and heading. */
uint8_t psm_clear(const astar_grid_t *g, float x, float y, float ux, float uy,
                  float clearance_mm);

int psm_build_without_shortcuts(const astar_grid_t *g, const astar_point_t *poly,
                                uint16_t n, psm_point_t *out, uint16_t cap,
                                psm_stats_t *stats);

uint16_t psm_project(const psm_point_t *p, uint16_t n, uint16_t from,
                     uint16_t window, float x, float y, float *dist_mm);

/* Path length from point `from` to the end, mm. */
uint32_t psm_length(const psm_point_t *p, uint16_t n, uint16_t from);

/* A*-consistent cost of the path from `from` to the end on grid g: length with
 * samples weighted by the grid's unknown and wall costs. PSM_COST_BLOCKED if any sample
 * (outside PSM_EXEMPT_MM of (ex, ey) and of the path's end) is blocked or off
 * the grid.  Used for hysteresis: "is the path I am on still good?" */
uint32_t psm_cost(const astar_grid_t *g, const psm_point_t *p, uint16_t n,
                  uint16_t from, float ex, float ey);

/* The receding horizon: up to `cap` Q_Path messages starting AFTER point
 * `from`.  Every point is PATH_FLAG_PURSUIT, except the path's last point when
 * ends_at_goal, which is PATH_FLAG_FINAL (plain law + braking).  v_cap holds a
 * braking profile to the last emitted point - so a planner that stops
 * refreshing leaves a car that slows to a halt, not one that hits the end of
 * its queue at full speed. The profile also caps speed through bends at 50% of
 * cruise and applies the v_scale limit (0..1, the governor).
 * Returns the number of messages written. */
uint16_t psm_horizon(const psm_point_t *p, uint16_t n, uint16_t from,
                     uint8_t ends_at_goal, float v_scale,
                     path_point_t *out, uint16_t cap);

#endif /* PATH_SMOOTH_H */
