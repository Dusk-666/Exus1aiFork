/* Host-side tests for the continuous-mode path pieces:
 *   - path_smooth.c : line-of-sight, corner arcs, resampling, projection,
 *                     path cost, receding horizon
 *   - path.c        : the pursuit law, FINAL braking, v_cap, wheel ceiling,
 *                     the speed ramp, lookahead arrival
 *   - closed loop   : the PID task's waypoint loop + the law + a unicycle,
 *                     driving a smoothed L and an S through a corridor grid.
 * Geometry and sign conventions, not tuning: every number that needs the real
 * chassis is 待实测 in path.h. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "path.h"
#include "path_smooth.h"
#include "ogm.h"

static int failures;
static int checks;

static void check(int cond, const char *what)
{
  checks++;
  if (!cond)
  {
    printf("FAIL  %s\n", what);
    failures++;
  }
}

#define DEG(r) ((r) * 57.2957795f)

/* ---- grid helpers -------------------------------------------------------- */
static void grid_free(astar_grid_t *g, int32_t min_x, int32_t min_y, uint16_t c, uint16_t r)
{
  (void)astar_grid_init(g, min_x, min_y, c, r);
}

static void grid_all(astar_grid_t *g, uint8_t blocked, uint8_t unknown)
{
  uint16_t c;
  uint16_t r;

  for (r = 0U; r < g->rows; r++)
  {
    for (c = 0U; c < g->cols; c++)
    {
      (void)astar_grid_set(g, c, r, blocked, unknown);
    }
  }
}

static void grid_set_xy(astar_grid_t *g, int32_t x, int32_t y, uint8_t b, uint8_t u)
{
  int32_t c = (x - g->min_x_mm) / ASTAR_PLAN_MM;
  int32_t r = (y - g->min_y_mm) / ASTAR_PLAN_MM;

  (void)astar_grid_set(g, (uint16_t)c, (uint16_t)r, b, u);
}

static uint8_t blocked_xy(const astar_grid_t *g, float x, float y)
{
  int32_t c = (int32_t)floorf((x - (float)g->min_x_mm) / (float)ASTAR_PLAN_MM);
  int32_t r = (int32_t)floorf((y - (float)g->min_y_mm) / (float)ASTAR_PLAN_MM);

  if ((c < 0) || (r < 0) || (c >= g->cols) || (r >= g->rows))
  {
    return 1U;
  }
  return astar_grid_blocked(g, (uint16_t)c, (uint16_t)r);
}

static float seg_dist(float px, float py, float ax, float ay, float bx, float by)
{
  float vx = bx - ax;
  float vy = by - ay;
  float l2 = vx * vx + vy * vy;
  float t = (l2 > 0.0f) ? ((px - ax) * vx + (py - ay) * vy) / l2 : 0.0f;

  t = (t < 0.0f) ? 0.0f : ((t > 1.0f) ? 1.0f : t);
  return hypotf(px - (ax + t * vx), py - (ay + t * vy));
}

static void grid_corridor(astar_grid_t *g, const astar_point_t *poly, int n, float half)
{
  int i;
  int k;

  for (i = 0; i < g->cols * g->rows; i++)
  {
    float x = (float)g->min_x_mm + (float)(i % g->cols) * 100.0f + 50.0f;
    float y = (float)g->min_y_mm + (float)(i / g->cols) * 100.0f + 50.0f;
    uint8_t b = 1U;

    for (k = 0; k + 1 < n; k++)
    {
      if (seg_dist(x, y, (float)poly[k].x_mm, (float)poly[k].y_mm,
                   (float)poly[k + 1].x_mm, (float)poly[k + 1].y_mm) <= half)
      {
        b = 0U;
      }
    }
    (void)astar_grid_set(g, (uint16_t)(i % g->cols), (uint16_t)(i / g->cols), b, 0U);
  }
}

static float max_turn_deg(const psm_point_t *p, int n)
{
  float worst = 0.0f;
  int i;

  for (i = 1; i + 1 < n; i++)
  {
    float a0 = atan2f((float)(p[i].y_mm - p[i - 1].y_mm), (float)(p[i].x_mm - p[i - 1].x_mm));
    float a1 = atan2f((float)(p[i + 1].y_mm - p[i].y_mm), (float)(p[i + 1].x_mm - p[i].x_mm));
    float d = DEG(a1 - a0);

    while (d > 180.0f) d -= 360.0f;
    while (d <= -180.0f) d += 360.0f;
    if (fabsf(d) > worst) worst = fabsf(d);
  }
  return worst;
}

static float max_step(const psm_point_t *p, int n)
{
  float worst = 0.0f;
  int i;

  for (i = 1; i < n; i++)
  {
    float d = hypotf((float)(p[i].x_mm - p[i - 1].x_mm), (float)(p[i].y_mm - p[i - 1].y_mm));
    if (d > worst) worst = d;
  }
  return worst;
}

/* ========================================================================== */
static void test_simplify(void)
{
  static astar_grid_t g;
  astar_point_t stair[9];
  astar_point_t out[16];
  uint16_t m;
  int i;

  grid_free(&g, -500, -500, 30, 30);
  /* A 4-neighbour staircase (0,0) -> (400,400) on free floor. */
  for (i = 0; i < 9; i++)
  {
    stair[i].x_mm = (i / 2 + (i % 2)) * 100;
    stair[i].y_mm = (i / 2) * 100;
  }
  m = psm_simplify(&g, stair, 9, out, 16);
  check(m == 2, "free floor: a staircase collapses to one segment");
  check(out[0].x_mm == 0 && out[0].y_mm == 0, "simplify keeps the exact start");
  check(out[m - 1].x_mm == 400 && out[m - 1].y_mm == 400, "simplify keeps the exact goal");

  /* Unknown floor: the diagonal is only allowed within the slack of the
   * staircase it replaces, so whatever is emitted must stay within it. */
  grid_all(&g, 0U, 1U);
  {
    astar_point_t L[3] = { { 0, 0 }, { 0, 800 }, { 800, 800 } };

    m = psm_simplify(&g, L, 3, out, 16);
    check(m == 3, "unknown floor: an L is not cut across unknown space");
  }
  m = psm_simplify(&g, stair, 9, out, 16);
  check(m == 2, "unknown floor: a 100 mm staircase may still be straightened (within slack)");

  /* A blocked cell on the diagonal forbids the shortcut. */
  grid_all(&g, 0U, 0U);
  grid_set_xy(&g, 250, 250, 1U, 0U);
  {
    astar_point_t L[3] = { { 0, 0 }, { 500, 0 }, { 500, 500 } };

    m = psm_simplify(&g, L, 3, out, 16);
    check(m == 3, "blocked cell on the diagonal keeps the corner");
  }
  check(psm_simplify(NULL, stair, 9, out, 16) == 0, "NULL grid refused");
  check(psm_simplify(&g, stair, 0, out, 16) == 0, "empty input refused");
}

static void test_build_L(void)
{
  static astar_grid_t g;
  static psm_point_t out[PSM_MAX_POINTS];
  psm_stats_t st;
  astar_point_t L[3] = { { 0, 0 }, { 0, 1400 }, { 1400, 1400 } };
  float min_corner = 1e9f;
  int n;
  int i;

  /* A corridor-only grid: free within 200 mm of the L, blocked elsewhere -
   * i.e. the inflated corridor A* would actually see. */
  grid_free(&g, -1000, -1000, 40, 40);
  for (i = 0; i < 40 * 40; i++)
  {
    float x = -1000.0f + (float)(i % 40) * 100.0f + 50.0f;
    float y = -1000.0f + (float)(i / 40) * 100.0f + 50.0f;
    float d1 = seg_dist(x, y, 0, 0, 0, 1400);
    float d2 = seg_dist(x, y, 0, 1400, 1400, 1400);
    uint8_t b = ((d1 > 200.0f) && (d2 > 200.0f)) ? 1U : 0U;

    (void)astar_grid_set(&g, (uint16_t)(i % 40), (uint16_t)(i / 40), b, 0U);
  }

  n = psm_build(&g, L, 3, out, PSM_MAX_POINTS, &st);
  printf("L build: n=%d arcs=%u shrunk=%u sharp=%u len=%lu turn=%.1f step=%.1f\n",
         n, st.arcs, st.arcs_shrunk, st.corners_sharp, (unsigned long)st.len_mm,
         max_turn_deg(out, n), max_step(out, n));
  check(n > 40, "1.4 + 1.4 m at 60 mm gives ~45 points");
  check(out[0].x_mm == 0 && out[0].y_mm == 0, "path starts at the start");
  check(out[n - 1].x_mm == 1400 && out[n - 1].y_mm == 1400, "path ends exactly at the goal");
  check(st.arcs == 1 && st.corners_sharp == 0, "the one corner is rounded");
  check(max_step(out, n) <= 1.25f * (float)PSM_STEP_MM + 1.5f,
        "no gap wider than 1.25 steps (the last one absorbs a short remainder)");
  check(max_turn_deg(out, n) < 25.0f, "no kink above 25 deg between samples (rolling turn)");
  for (i = 0; i < n; i++)
  {
    float d = hypotf((float)out[i].x_mm, (float)out[i].y_mm - 1400.0f);
    if (d < min_corner) min_corner = d;
    check(blocked_xy(&g, out[i].x_mm, out[i].y_mm) == 0U, "every sample is in free space");
  }
  check(min_corner > 70.0f, "the path really cuts the corner (R 200 -> ~83 mm inside)");
  check(st.len_mm < 2700U, "the larger clear arc shortens the L by more than 100 mm");
  check(st.truncated == 0U, "not truncated");

  /* A rolling corner has multiple resampled points between the legs. */
  {
    int on_arc = 0;
    for (i = 0; i < n; i++)
    {
      if ((out[i].x_mm > 2) && (out[i].y_mm < 1398)) on_arc++;
    }
    check(on_arc >= 3, "the larger corner is driven through multiple points");
  }

  /* Truncation. */
  n = psm_build(&g, L, 3, out, 10, &st);
  check(n == 10 && st.truncated == 1U, "a too-small buffer reports truncated");
}

static void test_build_tight(void)
{
  static astar_grid_t g;
  static psm_point_t out[PSM_MAX_POINTS];
  psm_stats_t st;
  /* On cell centres, with a ONE-cell-wide corridor: a 200 mm arc deviates
   * 0.29 R = 59 mm from the centre line at its middle and leaves the cell. */
  astar_point_t L[3] = { { 50, 50 }, { 50, 750 }, { 750, 750 } };
  int n;
  int i;

  grid_free(&g, -500, -500, 20, 20);
  grid_corridor(&g, L, 3, 10.0f);
  n = psm_build(&g, L, 3, out, PSM_MAX_POINTS, &st);
  printf("tight build: n=%d arcs=%u shrunk=%u sharp=%u\n", n, st.arcs, st.arcs_shrunk, st.corners_sharp);
  check(n > 0, "tight corridor still yields a path");
  check((st.arcs_shrunk == 1U) || (st.corners_sharp == 1U), "radius shrinks or the corner stays sharp");
  for (i = 0; i < n; i++)
  {
    check(blocked_xy(&g, out[i].x_mm, out[i].y_mm) == 0U, "tight: every sample in free space");
  }

  /* A 162 deg reversal: never rounded.  The direct start->goal line is blocked
   * so the line-of-sight pass cannot remove the corner. */
  grid_all(&g, 0U, 0U);
  grid_set_xy(&g, 150, 50, 1U, 0U);
  {
    astar_point_t U[3] = { { 0, 0 }, { 0, 600 }, { 200, 0 } };
    n = psm_build(&g, U, 3, out, PSM_MAX_POINTS, &st);
    check(st.corners_sharp == 1U && st.arcs == 0U, "a near U-turn stays sharp (the controller pivots)");
    check(out[n - 1].x_mm == 200 && out[n - 1].y_mm == 0, "U-turn ends at its goal");
  }

  /* Degenerate inputs. */
  {
    astar_point_t one[1] = { { 10, 20 } };
    n = psm_build(&g, one, 1, out, PSM_MAX_POINTS, &st);
    check(n == 1 && out[0].x_mm == 10 && out[0].y_mm == 20, "single point passes through");
  }
  check(psm_build(NULL, L, 3, out, 10, &st) == -1, "NULL grid refused");
  check(psm_build(&g, L, 3, NULL, 10, &st) == -1, "NULL output refused");
}

static void test_project_cost_horizon(void)
{
  static astar_grid_t g;
  psm_point_t p[40];
  path_point_t h[Q_PATH_CAPACITY];
  float d;
  uint16_t k;
  uint16_t n;
  int i;

  /* Out 1.2 m north, back 1.2 m south 100 mm to the side (a dead end). */
  for (i = 0; i < 20; i++)
  {
    p[i].x_mm = 0;
    p[i].y_mm = (int16_t)(i * 60);
    p[20 + i].x_mm = 100;
    p[20 + i].y_mm = (int16_t)(1140 - i * 60);
  }
  k = psm_project(p, 40, 0, 10, 90.0f, 300.0f, &d);
  check(k == 5, "windowed projection stays on the outgoing leg");
  k = psm_project(p, 40, 0, 39, 90.0f, 300.0f, &d);
  check(k == 34, "an unwindowed projection would snap to the return leg");
  check(psm_project(p, 40, 50, 5, 0, 0, &d) == 50, "out-of-range start returns from");

  check(psm_length(p, 20, 0) == 1140U, "length of a straight 19 x 60 mm run");
  check(psm_length(p, 20, 19) == 0U, "length from the last point is 0");

  grid_free(&g, -500, -500, 30, 30);
  {
    uint32_t c_free = psm_cost(&g, p, 20, 0, 0.0f, 0.0f);
    uint32_t c_unk;

    check(c_free >= 1130U && c_free <= 1150U, "free cost equals the length");
    grid_all(&g, 0U, 1U);
    c_unk = psm_cost(&g, p, 20, 0, 0.0f, 0.0f);
    check(c_unk > 2 * c_free, "unknown samples cost ~3x (exempt ends at 1x)");
    grid_all(&g, 0U, 0U);
    grid_set_xy(&g, 0, 600, 1U, 0U);
    check(psm_cost(&g, p, 20, 0, 0.0f, 0.0f) == PSM_COST_BLOCKED, "a blocked cell on the path is reported");
    check(psm_cost(&g, p, 20, 0, 0.0f, 620.0f) != PSM_COST_BLOCKED,
          "a blocked cell under the car itself is exempt");
  }

  /* Horizon from point 2 of a 20-point path that ends at the goal: 3..18. */
  n = psm_horizon(p, 20, 2, 1U, 1.0f, h, Q_PATH_CAPACITY);
  check(n == 16, "horizon fills the queue");
  check(h[0].y_mm == 180, "horizon starts after the projected point");
  for (i = 0; i < n; i++)
  {
    check((h[i].flags & PATH_FLAG_PURSUIT) != 0, "horizon points are pursuit points");
    check((h[i].flags & PATH_FLAG_FINAL) == 0, "goal is not inside this horizon");
  }
  check(path_vcap_decode(h[0].v_cap) >= PATH_V_MAX_MM_S - 2.0f, "far from the horizon end: full speed");
  for (i = 1; i < n; i++)
  {
    check(h[i].v_cap <= h[i - 1].v_cap, "v_cap never rises towards the horizon end");
  }
  check(path_vcap_decode(h[n - 1].v_cap) <= PATH_V_MIN_MM_S, "horizon end brakes to a crawl");

  n = psm_horizon(p, 20, 10, 1U, 1.0f, h, Q_PATH_CAPACITY);
  check(n == 9, "near the end: only the remaining points");
  check(h[n - 1].flags == PATH_FLAG_FINAL, "the goal point is FINAL (plain law + braking)");
  check(h[n - 1].v_cap == 0U, "the goal point carries no cap: the law brakes on the true distance");
  check(path_vcap_decode(h[n - 2].v_cap) >
        sqrtf(2.0f * PATH_DECEL_MM_S2 * 60.0f) + 1.0f,
        "into the goal the room includes the lookahead the car trails by");
  n = psm_horizon(p, 20, 10, 0U, 1.0f, h, Q_PATH_CAPACITY);
  check(h[n - 1].flags == PATH_FLAG_PURSUIT, "a truncated plan never marks FINAL");

  n = psm_horizon(p, 20, 0, 1U, 0.5f, h, Q_PATH_CAPACITY);
  check(path_vcap_decode(h[0].v_cap) <= 0.5f * PATH_V_MAX_MM_S + 2.0f, "v_scale halves the cruise cap");

  n = psm_horizon(p, 20, 19, 1U, 1.0f, h, Q_PATH_CAPACITY);
  check(n == 1 && h[0].flags == PATH_FLAG_FINAL, "at the end: the goal alone");
}

/* ========================================================================== */
static void test_law(void)
{
  pose_t pose;
  path_point_t wp;
  float v;
  float w;
  int16_t l;
  int16_t r;

  memset(&pose, 0, sizeof(pose));
  pose.heading_deg = 90.0f;

  /* Pursuit, straight ahead. */
  memset(&wp, 0, sizeof(wp));
  wp.x_mm = 0; wp.y_mm = 150; wp.flags = PATH_FLAG_PURSUIT;
  path_track_cmd(&pose, &wp, &v, &w);
  check(fabsf(v - PATH_V_MAX_MM_S) < 0.01f && fabsf(w) < 0.01f, "pursuit straight: cruise, no yaw");

  /* Pursuit, carrot 45 deg right at 150 mm: rolls, turns right, slower. */
  wp.x_mm = 106; wp.y_mm = 106;
  path_track_cmd(&pose, &wp, &v, &w);
  printf("pursuit 45R: v=%.1f w=%.1f\n", v, w);
  check(v > PATH_V_MIN_MM_S - 0.01f, "pursuit 45 deg: still rolling (no pivot)");
  check(v < PATH_V_MAX_MM_S, "pursuit 45 deg: slowed on the tight arc");
  check(w < 0.0f, "pursuit right turn: negative (clockwise) yaw");
  {
    float kappa = 2.0f * sinf(-45.0f / 57.2957795f) / 150.0f;
    check(fabsf(w / 57.2957795f - v * kappa) < 0.02f || fabsf(w) >= PATH_W_MAX_DPS - 0.01f,
          "pursuit: w = v * kappa (the arc through the carrot)");
  }

  /* Same carrot with the plain law pivots at 45+ deg - the old behaviour. */
  wp.x_mm = 120; wp.y_mm = 90; wp.flags = 0;
  path_track_cmd(&pose, &wp, &v, &w);
  check(v == 0.0f, "plain law at 53 deg still pivots (11-28 behaviour kept)");
  wp.flags = PATH_FLAG_PURSUIT;
  path_track_cmd(&pose, &wp, &v, &w);
  check(v > 0.0f, "pursuit law at 53 deg rolls");

  /* Pursuit beyond PATH_PIVOT_DEG: pivot (a 90 deg start, a U-turn). */
  wp.x_mm = 150; wp.y_mm = 0;
  path_track_cmd(&pose, &wp, &v, &w);
  check(v == 0.0f && w < 0.0f, "pursuit carrot 90 deg right: pivot clockwise");

  /* Pursuit with the carrot behind: pivot. */
  wp.x_mm = 0; wp.y_mm = -150;
  path_track_cmd(&pose, &wp, &v, &w);
  check(v == 0.0f && fabsf(fabsf(w) - (PATH_W_MAX_DPS * PATH_SLOW_TURN_SCALE)) < 0.01f,
        "pursuit turn over 90 deg: pivot yaw rate is halved");

  /* A right-angle pivot stays at the normal yaw rate. */
  wp.x_mm = 150; wp.y_mm = 0;
  path_track_cmd(&pose, &wp, &v, &w);
  check(v == 0.0f && fabsf(w + PATH_W_MAX_DPS) < 0.01f,
        "pursuit turn at 90 deg: normal pivot yaw rate");

  /* v_cap. */
  wp.x_mm = 0; wp.y_mm = 150; wp.v_cap = path_vcap_encode(100.0f);
  path_track_cmd(&pose, &wp, &v, &w);
  check(fabsf(v - 100.0f) < 0.01f, "v_cap 100 mm/s is obeyed");
  wp.v_cap = path_vcap_encode(5.0f);
  path_track_cmd(&pose, &wp, &v, &w);
  check(fabsf(v - PATH_V_MIN_MM_S) < 0.01f, "a cap below V_MIN floors at V_MIN");
  check(path_vcap_decode(0) == PATH_V_MAX_MM_S, "v_cap 0 means no cap");
  check(path_vcap_encode(1000.0f) == 255U, "v_cap saturates");

  /* FINAL braking, plain law. */
  memset(&wp, 0, sizeof(wp));
  wp.x_mm = 0; wp.y_mm = 1000; wp.flags = PATH_FLAG_FINAL;
  path_track_cmd(&pose, &wp, &v, &w);
  check(fabsf(v - PATH_V_MAX_MM_S) < 0.01f, "FINAL 1 m away: cruise");
  wp.y_mm = 80;
  path_track_cmd(&pose, &wp, &v, &w);
  printf("final 80 mm: v=%.1f (sqrt(2a*50)=%.1f)\n", v, sqrtf(2.0f * PATH_DECEL_MM_S2 * 50.0f));
  check(fabsf(v - sqrtf(2.0f * PATH_DECEL_MM_S2 * 50.0f)) < 0.5f, "FINAL 80 mm away: sqrt(2 a d) braking");
  wp.y_mm = 31;
  path_track_cmd(&pose, &wp, &v, &w);
  check(fabsf(v - PATH_V_MIN_MM_S) < 0.01f, "FINAL just outside arrival: V_MIN floor");

  /* Wheel ceiling keeps the curvature. */
  memset(&wp, 0, sizeof(wp));
  wp.x_mm = -60; wp.y_mm = 300; wp.flags = PATH_FLAG_PURSUIT;
  path_track_cmd(&pose, &wp, &v, &w);
  {
    float half = 65.0f;
    float wr = w / 57.2957795f;
    float mx = fmaxf(fabsf(v - wr * half), fabsf(v + wr * half));
    check(mx <= PATH_WHEEL_MAX_MM_S + 0.5f, "no wheel above PATH_WHEEL_MAX_MM_S");
  }

  /* Speed ramp. */
  {
    path_tracker_t t;
    float vmax_seen = 0.0f;
    int k;

    path_tracker_reset(&t);
    memset(&wp, 0, sizeof(wp));
    wp.x_mm = 0; wp.y_mm = 2000;
    for (k = 0; k < 10; k++)
    {
      path_track_step_rate(&t, &pose, &wp, &l, &r);
      if (t.v_prev_mm_s > vmax_seen) vmax_seen = t.v_prev_mm_s;
    }
    check(fabsf(vmax_seen - 10.0f * PATH_ACCEL_MM_S2 * PATH_DT_S) < 0.01f, "ramp: 10 cycles reach 10 a dt");
    for (k = 0; k < 200; k++)
    {
      path_track_step_rate(&t, &pose, &wp, &l, &r);
    }
    check(fabsf(t.v_prev_mm_s - PATH_V_MAX_MM_S) < 0.01f, "ramp settles at cruise");
    wp.y_mm = 60; wp.flags = PATH_FLAG_FINAL;
    path_track_step_rate(&t, &pose, &wp, &l, &r);
    check(t.v_prev_mm_s < 150.0f, "braking is not rate-limited (240 -> ~134 in one cycle)");
    path_tracker_reset(&t);
    check(t.v_prev_mm_s == 0.0f, "reset zeroes the ramp");

    /* Pivot entry while rolling (2026-12-06): an ordinary pivot starts at
     * once; only a near-reversal (> PATH_PIVOT_STOP_DEG) stops first. */
    {
      pose_t moving = pose;
      path_point_t side;
      path_point_t behind;

      memset(&side, 0, sizeof(side));
      side.x_mm = 150; side.y_mm = 0; side.flags = PATH_FLAG_PURSUIT;       /* 90 deg right */
      memset(&behind, 0, sizeof(behind));
      behind.x_mm = 20; behind.y_mm = -150; behind.flags = PATH_FLAG_PURSUIT; /* ~172 deg */
      moving.v_mm_s = 200.0f;
      t.pivot_holds = 0U;
      path_track_step_rate(&t, &moving, &side, &l, &r);
      check(l > 0 && r < 0, "90 deg pivot at 200 mm/s starts at once (no stop)");
      check(t.pivot_holds == 0U, "an ordinary pivot is not held");
      path_track_step_rate(&t, &moving, &behind, &l, &r);
      check(l == 0 && r == 0, "near U-turn at 200 mm/s: stop first (both wheels 0)");
      check(t.pivot_holds == 1U, "the held U-turn is counted");
      moving.v_mm_s = 10.0f;
      path_track_step_rate(&t, &moving, &behind, &l, &r);
      check((l != 0) && (l == -r), "once slow, the U-turn pivot runs");
    }
  }

  /* Arrival radii. */
  memset(&wp, 0, sizeof(wp));
  wp.x_mm = 0; wp.y_mm = 140; wp.flags = PATH_FLAG_PURSUIT;
  check(path_arrived(&pose, &wp) == 1, "pursuit point within the lookahead is reached");
  wp.y_mm = 160;
  check(path_arrived(&pose, &wp) == 0, "pursuit point beyond the lookahead is not");
  wp.y_mm = -200;
  check(path_arrived(&pose, &wp) == 1, "pursuit point passed (behind, < 2 lookaheads) is reached");
  wp.y_mm = -400;
  check(path_arrived(&pose, &wp) == 0, "a point far behind is not swallowed (U-turn path)");
  wp.y_mm = 140; wp.flags = PATH_FLAG_PURSUIT | PATH_FLAG_FINAL;
  check(path_arrived(&pose, &wp) == 0, "a FINAL point keeps the 30 mm radius");
  wp.y_mm = 25;
  check(path_arrived(&pose, &wp) == 1, "FINAL within 30 mm is reached");
}

/* ========================================================================== */
/* Closed loop: the PID task's waypoint loop, the law, a unicycle.            */
/* ========================================================================== */
typedef struct
{
  float time_s;
  float max_xte;     /* after the start transient                 */
  float mx;          /* where it happened                         */
  float my;
  float start_xte;   /* during the start transient (pivot + roll-out) */
  float end_err;
  float v_avg;
  int   pivots;      /* cycles with v == 0 after the first second */
  int   arrived;
} sim_result_t;

static sim_result_t sim_drive(const psm_point_t *p, int n, float x0, float y0, float h0)
{
  path_point_t q[PSM_MAX_POINTS];
  path_tracker_t tr;
  pose_t pose;
  path_point_t wp;
  sim_result_t res;
  int qn;
  int qi = 0;
  int have = 0;
  int settled = 0;
  int k;
  float dist = 0.0f;
  const float circ = 3.14159265f * 65.0f;

  memset(&res, 0, sizeof(res));
  memset(&pose, 0, sizeof(pose));
  pose.x_mm = x0;
  pose.y_mm = y0;
  pose.heading_deg = h0;
  path_tracker_reset(&tr);

  /* Whole path as one horizon (the firmware refreshes 16 at a time; for the
   * law that is the same stream). */
  qn = (int)psm_horizon(p, (uint16_t)n, 0, 1U, 1.0f, q, PSM_MAX_POINTS);

  for (k = 0; k < 6000; k++)
  {
    int16_t l = 0;
    int16_t r = 0;
    float vl;
    float vr;
    float v;
    float w;
    float hr;
    int i;

    if (have && path_arrived(&pose, &wp))
    {
      have = 0;
      if (path_is_final(&wp)) { res.arrived = 1; break; }
    }
    while (!have && qi < qn)
    {
      wp = q[qi++];
      if (!path_arrived(&pose, &wp)) { have = 1; break; }
      if (path_is_final(&wp)) { res.arrived = 1; break; }
    }
    if (res.arrived || !have) break;

    path_track_step_rate(&tr, &pose, &wp, &l, &r);
    vl = (float)l * circ / 60.0f;
    vr = (float)r * circ / 60.0f;
    v = 0.5f * (vl + vr);
    w = (vr - vl) / 130.0f;
    if (k > 100 && fabsf(v) < 1.0f) res.pivots++;
    hr = pose.heading_deg / 57.2957795f;
    pose.x_mm += v * cosf(hr) * PATH_DT_S;
    pose.y_mm += v * sinf(hr) * PATH_DT_S;
    pose.heading_deg += w * 57.2957795f * PATH_DT_S;
    pose.v_mm_s = v;
    dist += fabsf(v) * PATH_DT_S;

    {
      float best = 1e9f;
      for (i = 0; i + 1 < n; i++)
      {
        float d = seg_dist(pose.x_mm, pose.y_mm, p[i].x_mm, p[i].y_mm, p[i + 1].x_mm, p[i + 1].y_mm);
        if (d < best) best = d;
      }
      /* The start transient (pivot + roll-out) ends the first time the car is
       * back within 15 mm of the path after having moved. */
      if (!settled && dist > 50.0f && best < 15.0f) settled = 1;
      if (settled)
      {
        if (best > res.max_xte) { res.max_xte = best; res.mx = pose.x_mm; res.my = pose.y_mm; }
      }
      else if (best > res.start_xte)
      {
        res.start_xte = best;
      }
    }
  }
  res.time_s = (float)k * PATH_DT_S;
  res.end_err = hypotf(pose.x_mm - p[n - 1].x_mm, pose.y_mm - p[n - 1].y_mm);
  res.v_avg = (res.time_s > 0.0f) ? dist / res.time_s : 0.0f;
  return res;
}

static void test_closed_loop(void)
{
  static astar_grid_t g;
  static psm_point_t out[PSM_MAX_POINTS];
  psm_stats_t st;
  sim_result_t s;
  int n;

  grid_free(&g, -1000, -1000, 40, 40);

  /* The 11-28 opening: three cells along +x then two along +y, in a corridor
   * whose free band is +-150 mm (700 mm walls minus the 200 mm inflation). */
  {
    astar_point_t L[3] = { { 0, 0 }, { 2100, 0 }, { 2100, 1400 } };

    grid_corridor(&g, L, 3, 150.0f);
    n = psm_build(&g, L, 3, out, PSM_MAX_POINTS, &st);
    s = sim_drive(out, n, 0.0f, 0.0f, 0.0f);
    printf("sim L 3.5 m: arrived=%d t=%.2fs vavg=%.0f xte=%.1f end=%.1f pivots=%d arcs=%u\n",
           s.arrived, s.time_s, s.v_avg, s.max_xte, s.end_err, s.pivots, st.arcs);
    check(st.arcs == 1U, "closed loop: the L corner is rounded");
    check(s.arrived == 1, "closed loop: the smoothed L reaches its FINAL point");
    check(s.end_err <= PATH_ARRIVE_MM + 1.0f, "closed loop: stops within the arrival radius");
    check(s.max_xte < 40.0f, "closed loop: cross-track error stays under 40 mm");
    check(s.pivots == 0, "closed loop: no pivot anywhere on the L (rolling turn)");
    check(s.v_avg > 170.0f, "closed loop: average speed above 170 mm/s at a 240 cruise");
  }

  /* An S through three corners, starting 90 deg off (must turn at the start). */
  {
    astar_point_t S[5] = { { 0, 0 }, { 0, 700 }, { 700, 700 }, { 700, 1400 }, { 0, 1400 } };

    grid_corridor(&g, S, 5, 150.0f);
    n = psm_build(&g, S, 5, out, PSM_MAX_POINTS, &st);
    s = sim_drive(out, n, 0.0f, 0.0f, 0.0f);   /* facing +x, path goes +y */
    printf("sim S: arrived=%d t=%.2fs vavg=%.0f xte=%.1f @%.0f,%.0f start_xte=%.1f end=%.1f arcs=%u\n",
           s.arrived, s.time_s, s.v_avg, s.max_xte, s.mx, s.my, s.start_xte, s.end_err, st.arcs);
    check(st.arcs == 3, "S: three corners rounded");
    check(s.arrived == 1, "S: reached");
    check(s.max_xte < 40.0f, "S: cross-track error under 40 mm through three corners");
    check(s.start_xte < 80.0f, "S: a 90 deg-off start rolls out within 80 mm");
    check(s.v_avg > 150.0f, "S: three rolling corners still average above 150 mm/s");
  }
}

static void test_ogm_clearance(void)
{
  ogm_config_t config = {.window = {-1000, -1000, 40, 40}};
  astar_grid_t grid;
  pose_t pose = {.valid = 1U, .heading_deg = 0.0f};
  uint16_t ranges[360] = {500U};
  uint32_t age[360] = {0U};
  uint8_t valid[360] = {1U};

  ogm_init();
  check(ogm_begin(&config) == 0, "precise clearance: configure OGM");
  ogm_update(&pose, ranges, age, valid, 0U);
  check(astar_grid_from_ogm(&grid) == 0, "precise clearance: build planning grid");
  check(psm_clear(&grid, 334.0f, 25.0f, 1.0f, 0.0f, PSM_WALL_MM) != 0U,
        "121 mm from the body centre to the wall is clear");
  check(psm_clear(&grid, 336.0f, 25.0f, 1.0f, 0.0f, PSM_WALL_MM) == 0U,
        "119 mm from the body centre to the wall is blocked");
  check(psm_clear(&grid, 336.0f, 25.0f, -1.0f, 0.0f, PSM_WALL_MM) != 0U,
        "the forward offset follows the segment heading");
  check(psm_clear(&grid, 406.0f, 25.0f, 1.0f, 0.0f, PSM_START_WALL_MM) == 0U,
        "49 mm from the body centre is below the start threshold");
  check(psm_clear(&grid, 405.0f, 25.0f, 1.0f, 0.0f, PSM_START_WALL_MM) != 0U,
        "50 mm from the body centre meets the start threshold");
}

static void test_wall_cost_and_bend_speed(void)
{
  astar_grid_t grid;
  const astar_point_t bend[] = {{150, 150}, {150, 550}, {550, 550}};
  astar_point_t simplified[3];
  psm_point_t smoothed[32];
  psm_stats_t stats;

  grid_free(&grid, 0, 0, 8, 8);
  check(psm_simplify(&grid, bend, 3, simplified, 3) == 2U,
        "a clear corner can be cut");
  grid.wall_cost[3U * grid.cols + 3U] = 3U;
  check(psm_simplify(&grid, bend, 3, simplified, 3) == 2U,
        "a short crossing of the outer band permits a useful shortcut");
  grid.wall_cost[3U * grid.cols + 3U] = 0U;
  grid.wall_cost[4U * grid.cols + 2U] = 3U;
  check(psm_build_without_shortcuts(&grid, bend, 3, smoothed, 32, &stats) > 0 &&
        stats.arcs == 1U && stats.arcs_shrunk == 0U,
        "a light outer-band crossing preserves the full-radius arc");
  for (uint16_t row = 2U; row <= 4U; row++)
  {
    for (uint16_t col = 2U; col <= 4U; col++)
    {
      grid.wall_cost[row * grid.cols + col] = 24U;
    }
  }
  check(psm_simplify(&grid, bend, 3, simplified, 3) == 3U,
        "keep the bend when the shortcut increases wall cost");
  check(psm_build_without_shortcuts(&grid, bend, 3, smoothed, 32, &stats) > 0 &&
        (stats.arcs == 0U || stats.arcs_shrunk == 1U),
        "skip or shrink a rounded arc that increases wall cost");

  const psm_point_t waypoints[] = {
    {0, 0}, {60, 0}, {120, 0}, {180, 0}, {240, 0}, {300, 0}, {360, 0},
    {360, 60}, {360, 120}, {360, 180}, {360, 240}, {360, 300}, {360, 360},
  };
  path_point_t horizon[16];
  uint16_t n = psm_horizon(waypoints, 13U, 0U, 1U, 0.7f, horizon, 16U);
  check(n == 12U, "bend speed profile spans the corner");
  check(fabsf(path_vcap_decode(horizon[5].v_cap) - 0.5f * path_get_v_max()) <= 1.0f,
        "the bend cap and replan governor do not compound");
  check(path_vcap_decode(horizon[1].v_cap) >= 0.7f * path_get_v_max() - 2.0f &&
        path_vcap_decode(horizon[8].v_cap) >= 0.7f * path_get_v_max() - 2.0f,
        "straight sections before and after the bend use normal cruise scaling");
  psm_horizon(waypoints, 13U, 0U, 1U, 1.0f, horizon, 16U);
  check(fabsf(path_vcap_decode(horizon[5].v_cap) - 0.5f * path_get_v_max()) <= 1.0f,
        "a bend caps full cruise at 50 percent");
}

int main(void)
{
  test_ogm_clearance();
  test_wall_cost_and_bend_speed();
  test_simplify();
  test_build_L();
  test_build_tight();
  test_project_cost_horizon();
  test_law();
  test_closed_loop();

  printf("\nPASS: %d checks, %d failures\n", checks, failures);
  if (failures != 0)
  {
    printf("FAILED\n");
  }
  return failures ? 1 : 0;
}
