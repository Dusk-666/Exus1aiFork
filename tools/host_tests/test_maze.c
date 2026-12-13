/* Continuous navigation, OGM lifecycle and guard tests. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "maze.h"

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

/* ------------------------------------------------------------------------- */
/* helpers                                                                    */
/* ------------------------------------------------------------------------- */
static pose_t make_pose(float x, float y, float heading_deg, float v, float w)
{
  pose_t p;

  memset(&p, 0, sizeof(p));
  p.x_mm = x;
  p.y_mm = y;
  p.heading_deg = heading_deg;
  p.v_mm_s = v;
  p.w_dps = w;
  p.valid = 1U;
  return p;
}

static uint16_t scan_dist[LIDAR_GUARD_BINS];
static uint32_t scan_age[LIDAR_GUARD_BINS];
static uint8_t scan_ret[LIDAR_GUARD_BINS];

static void fill_scan(uint16_t range_mm, uint8_t has_return, uint32_t age_ms)
{
  uint16_t i;

  for (i = 0U; i < LIDAR_GUARD_BINS; i++)
  {
    scan_dist[i] = range_mm;
    scan_ret[i] = has_return;
    scan_age[i] = age_ms;
  }
}

static void five_by_five_cfg(maze_field_t *cfg)
{
  memset(cfg, 0, sizeof(*cfg));
  cfg->cols = 5U;
  cfg->rows = 5U;
  cfg->cell_mm = 700U;
  cfg->start.col = 1U;
  cfg->start.row = 5U;
  cfg->goal.col = 5U;
  cfg->goal.row = 1U;
  cfg->initial_heading = MAZE_NORTH;
}

static void test_motion(void)
{
  const float circ = (float)(3.14159265 * 65.0);
  float v = 0.0f;
  float w = 0.0f;

  maze_motion_from_rpm(35, 35, &v, &w);
  check(fabsf(v - (35.0f * circ / 60.0f)) < 0.01f, "equal RPM -> v = rpm*circ/60");
  check(fabsf(w) < 0.01f, "equal RPM -> no yaw");

  maze_motion_from_rpm(-35, -35, &v, &w);
  check(v < -100.0f, "reverse RPM -> negative speed");

  maze_motion_from_rpm(20, 40, &v, &w);
  check(fabsf(v - (30.0f * circ / 60.0f)) < 0.01f, "mean RPM -> speed");
  check(fabsf(w - 30.0f) < 0.05f, "differential RPM -> 30 deg/s at 130 mm track");

  maze_motion_from_rpm(40, 20, &v, &w);
  check(w < -29.9f, "the other differential direction gives the other sign");
}

/* ------------------------------------------------------------------------- */
/* 6. the guard mapping                                                     */
/* ------------------------------------------------------------------------- */
static void test_guard(void)
{
  pose_t pose = make_pose(0.0f, 0.0f, 90.0f, 0.0f, 0.0f);
  int32_t r;
  uint32_t age = 0U;

  maze_init();
  check(maze_guard_armed() == 0U, "the guard is disarmed until a maze run arms it");

  fill_scan(5000U, 1U, 0U);
  r = maze_guard_evaluate(&pose, 120.0f, 0.0f, scan_dist, scan_age, scan_ret, 1000U);
  check(r == (int32_t)LIDAR_GUARD_ALLOW, "5 m of clear space -> ALLOW");

  fill_scan(200U, 1U, 0U);
  r = maze_guard_evaluate(&pose, 120.0f, 0.0f, scan_dist, scan_age, scan_ret, 1001U);
  check(r == (int32_t)LIDAR_GUARD_STOP_OBSTACLE, "wall 200 mm ahead -> STOP_OBSTACLE");

  fill_scan(0U, 0U, 0U);
  r = maze_guard_evaluate(&pose, 120.0f, 0.0f, scan_dist, scan_age, scan_ret, 1002U);
  check(r == (int32_t)LIDAR_GUARD_ALLOW, "no echoes -> ALLOW (bounded free-range assumption)");

  fill_scan(5000U, 1U, 500U);
  r = maze_guard_evaluate(&pose, 120.0f, 0.0f, scan_dist, scan_age, scan_ret, 1003U);
  check(r == (int32_t)LIDAR_GUARD_STOP_STALE, "old scan -> STOP_STALE");

  fill_scan(5000U, 1U, 0U);
  r = maze_guard_evaluate(&pose, 5000.0f, 0.0f, scan_dist, scan_age, scan_ret, 1004U);
  check(r == (int32_t)LIDAR_GUARD_ERR_ARGUMENT, "a request above the speed limit is rejected");

  /* ---- self-occlusion pre-filter (2026-11-28) ---------------------------
   * The sensor sees the robot's own bracket at 81-94 mm.  Those returns are
   * inside MAZE_BODY_RADIUS_MM, so feeding them as obstacles vetoed every
   * motion in every direction and the car could not drive at all. */
  fill_scan(90U, 1U, 0U);
  r = maze_guard_evaluate(&pose, 120.0f, 0.0f, scan_dist, scan_age, scan_ret, 1005U);
  check(r == (int32_t)LIDAR_GUARD_ALLOW,
        "own chassis at 90 mm -> ALLOW (inside the body shell, not an obstacle)");

  fill_scan(119U, 1U, 0U);
  r = maze_guard_evaluate(&pose, 120.0f, 0.0f, scan_dist, scan_age, scan_ret, 1006U);
  check(r == (int32_t)LIDAR_GUARD_ALLOW, "119 mm is still inside the self shell");

  fill_scan(200U, 1U, 0U);
  r = maze_guard_evaluate(&pose, 120.0f, 0.0f, scan_dist, scan_age, scan_ret, 1007U);
  check(r == (int32_t)LIDAR_GUARD_STOP_OBSTACLE,
        "a real 200 mm obstacle still stops the car (the filter is not a bypass)");

  /* The next block below deliberately reuses the scan left in the buffers, so
   * restore the clear one this test arrived with. */
  fill_scan(5000U, 1U, 0U);

  /* The last call published nothing usable; publish an ALLOW and read it. */
  r = maze_guard_evaluate(&pose, 120.0f, 0.0f, scan_dist, scan_age, scan_ret, 2000U);
  check(r == (int32_t)LIDAR_GUARD_ALLOW, "clear scan -> ALLOW again");
  r = maze_guard_last(2050U, &age);
  check(r == (int32_t)LIDAR_GUARD_ALLOW, "the published verdict is readable");
  check(age == 50U, "verdict age is 50 ms");

  r = maze_guard_last(9000U, &age);
  check(age == 7000U, "verdict age keeps growing (the PID task checks it)");
}

/* ------------------------------------------------------------------------- */
/* 7. configuration rejection and run lifecycle                             */
/* ------------------------------------------------------------------------- */
static void test_field_lifecycle(void)
{
  maze_field_t field;
  ogm_config_t map;
  pose_t pose = make_pose(0.0f, 0.0f, 90.0f, 0.0f, 0.0f);
  path_point_t points[Q_PATH_CAPACITY];
  uint16_t count;
  uint32_t version;

  ogm_init();
  five_by_five_cfg(&field);
  check(maze_begin(&field) == 0, "lifecycle: MAZE5 accepted");
  check(maze_ogm_window(&map, NULL) == 0 && ogm_begin(&map) == 0, "lifecycle: OGM ready");
  check(maze_plan_continuous(&pose, points, Q_PATH_CAPACITY, &count, NULL) ==
        MAZE_CONT_NO_PATH && count == 0U, "empty OGM waits without emitting a path");
  {
    /* 2026-12-08: an early return must still write every diagnostic field
     * (the field log once printed "expanded 36252" from an unwritten struct). */
    maze_cont_info_t inf;

    memset(&inf, 0xA5, sizeof(inf));
    (void)maze_plan_continuous(&pose, points, Q_PATH_CAPACITY, &count, &inf);
    check(inf.why == (uint8_t)MAZE_WHY_MAP_EMPTY, "no-route reason: map_empty before any scan");
    check(inf.expanded == 0U && inf.ogm_version == 0U, "early return: expanded 0, OGM v0");
    {
      uint16_t oc = 0U;
      uint16_t orow = 0U;

      (void)ogm_world_to_cell(0.0f, 0.0f, &oc, &orow);
      check(inf.start_pc == (int16_t)(oc / 2U) && inf.start_pr == (int16_t)(orow / 2U),
            "early return: start planning cell = OGM cell / 2");
    }
    check(inf.goal_pc >= 0 && inf.goal_blocked == 255U, "early return: goal cell, blocked n/a");
    check(strcmp(maze_why_text(inf.why), "map_empty") == 0, "reason text");
    pose.valid = 0U;
    memset(&inf, 0xA5, sizeof(inf));
    fill_scan(1000U, 1U, 0U);
    (void)maze_plan_continuous(&pose, points, Q_PATH_CAPACITY, &count, &inf);
    check(inf.why == (uint8_t)MAZE_WHY_POSE_INVALID, "no-route reason: pose_invalid");
    pose.valid = 1U;
    pose.x_mm = -400.0f;
    memset(&inf, 0xA5, sizeof(inf));
    check(maze_plan_continuous(&pose, points, Q_PATH_CAPACITY, &count, &inf) == MAZE_CONT_ERROR &&
          inf.why == (uint8_t)MAZE_WHY_OUTSIDE, "outside the field -> reason outside");
    pose.x_mm = 0.0f;
  }
  pose.x_mm = -400.0f;
  check(maze_plan_continuous(&pose, points, Q_PATH_CAPACITY, &count, NULL) ==
        MAZE_CONT_ERROR && count == 0U, "outside field refuses motion");
  pose.x_mm = 0.0f;

  fill_scan(1000U, 1U, 0U);
  ogm_update(&pose, scan_dist, scan_age, scan_ret, 0U);
  version = ogm_version();
  field.goal = field.start;
  check(maze_begin(&field) == 0 && ogm_version() == version && version != 0U,
        "return target preserves learned OGM");
  ogm_forget();  /* same primitive used by the Z command */
  check(ogm_version() == 0U, "Z clears previously integrated evidence");

  ogm_update(&pose, scan_dist, scan_age, scan_ret, 0U);
  field.initial_heading = MAZE_EAST;
  check(maze_begin(&field) == 0 && ogm_version() == 0U, "changed heading clears OGM");
  field.initial_heading = MAZE_NORTH;
  field.cols = 32U;
  field.goal.col = 32U;
  field.goal.row = field.start.row;
  check(maze_begin(&field) == 0 && maze_ogm_window(&map, NULL) == 0 && ogm_begin(&map) == 0,
        "oversize field has a clipped OGM window");
  check(maze_plan_continuous(&pose, points, Q_PATH_CAPACITY, &count, NULL) ==
        MAZE_CONT_ERROR && count == 0U, "goal outside the OGM refuses motion");
  field.goal.col++;
  check(maze_begin(&field) != 0, "goal outside the configured field fails validation");
}

static void test_ogm_window(void)
{
  maze_field_t cfg;
  ogm_config_t oc;
  ogm_config_t again;
  uint8_t clipped;

  five_by_five_cfg(&cfg);
  check(maze_begin(&cfg) == 0, "ogm window: 5x5 begins");
  clipped = 0xFFU;
  check(maze_ogm_window(&oc, &clipped) == 0, "ogm window: computed");
  check(clipped == 0U, "ogm window: a 5x5 field fits the 80x80 budget");
  check(oc.lidar_cw == 1U, "ogm window: the C1 handedness is passed through");
  check((oc.window.cols <= OGM_MAX_COLS) && (oc.window.rows <= OGM_MAX_ROWS),
        "ogm window: inside the OGM capacity");
  {
    int32_t x0 = oc.window.min_x_mm;
    int32_t y0 = oc.window.min_y_mm;
    int32_t x1 = x0 + (int32_t)oc.window.cols * OGM_RES_MM;
    int32_t y1 = y0 + (int32_t)oc.window.rows * OGM_RES_MM;

    /* Start cell centre (pose origin) and exit cell centre (5,1): with start
     * (1,5), heading N, east/north == pose x/y, so the exit is (2800,2800). */
    check((0 >= x0) && (0 < x1) && (0 >= y0) && (0 < y1),
          "ogm window: the start is inside");
    check((2800 >= x0) && (2800 < x1) && (2800 >= y0) && (2800 < y1),
          "ogm window: the 5x5 exit is inside");
    check(((x1 - x0) / OGM_RES_MM == 80) && ((y1 - y0) / OGM_RES_MM == 80),
          "ogm window: 4 m covers the 3.5 m field plus margin");
  }

  /* The A* probe needs the goal in the pose frame: (5,1) from (1,5) is four
   * cells east and four north, i.e. (2800, 2800) mm. */
  {
    float gx = 0.0f;
    float gy = 0.0f;

    check(maze_goal_point(&gx, &gy) == 0, "goal point: computed");
    check((fabsf(gx - 2800.0f) < 1.0f) && (fabsf(gy - 2800.0f) < 1.0f),
          "goal point: the (5,1) cell centre is at (2800,2800)");
  }

  /* Deterministic: the return leg relies on the same window keeping the grid. */
  check(maze_ogm_window(&again, NULL) == 0, "ogm window: recomputed");
  check((again.window.min_x_mm == oc.window.min_x_mm) &&
        (again.window.min_y_mm == oc.window.min_y_mm) &&
        (again.window.cols == oc.window.cols) &&
        (again.window.rows == oc.window.rows),
        "ogm window: same field -> identical window");

  /* A 32x32 field is 22 m: the map cannot cover it.  The start must still be
   * inside and the caller must be told the map is partial. */
  memset(&cfg, 0, sizeof(cfg));
  cfg.cols = 32U;
  cfg.rows = 32U;
  cfg.cell_mm = 700U;
  cfg.start.col = 1U;
  cfg.start.row = 32U;
  cfg.goal.col = 32U;
  cfg.goal.row = 1U;
  cfg.initial_heading = MAZE_NORTH;
  check(maze_begin(&cfg) == 0, "ogm window: 32x32 begins");
  clipped = 0U;
  check(maze_ogm_window(&oc, &clipped) == 0, "ogm window: 32x32 computed");
  check(clipped == 1U, "ogm window: a 22 m field is reported as clipped");
  check((0 >= oc.window.min_x_mm) &&
        (0 < oc.window.min_x_mm + (int32_t)oc.window.cols * OGM_RES_MM),
        "ogm window: the clipped map still covers the start");
  check(oc.window.cols == OGM_MAX_COLS, "ogm window: clipped to the full budget");
}

typedef struct { float x0, y0, x1, y1; } wall_t;

static wall_t s_walls[80];
static int    s_nwalls;

static int edge_open(int c, int r, int c2, int r2)
{
  static const int open[][4] = {
    {1,5,2,5},{2,5,3,5},{3,5,4,5},{4,5,5,5},{5,5,5,4},{5,4,5,3},{5,3,5,2},
    {5,3,4,3},{4,3,4,2},{4,2,4,1},{4,1,5,1}
  };
  unsigned i;

  for (i = 0; i < sizeof(open) / sizeof(open[0]); i++)
  {
    if ((open[i][0] == c && open[i][1] == r && open[i][2] == c2 && open[i][3] == r2) ||
        (open[i][0] == c2 && open[i][1] == r2 && open[i][2] == c && open[i][3] == r))
    {
      return 1;
    }
  }
  return 0;
}

static void add_wall(float x0, float y0, float x1, float y1)
{
  s_walls[s_nwalls].x0 = x0; s_walls[s_nwalls].y0 = y0;
  s_walls[s_nwalls].x1 = x1; s_walls[s_nwalls].y1 = y1;
  s_nwalls++;
}

static void build_world(int (*open_fn)(int, int, int, int))
{
  int c;
  int r;

  s_nwalls = 0;
  /* Outer boundary: x in [-350, 3150], y in [-350, 3150]. */
  add_wall(-350, -350, 3150, -350);
  add_wall(-350, 3150, 3150, 3150);
  add_wall(-350, -350, -350, 3150);
  add_wall(3150, -350, 3150, 3150);
  for (r = 1; r <= 5; r++)
  {
    for (c = 1; c <= 5; c++)
    {
      float cx = (float)(c - 1) * 700.0f;
      float cy = (float)(5 - r) * 700.0f;

      if (c < 5 && !open_fn(c, r, c + 1, r))
      {
        add_wall(cx + 350, cy - 350, cx + 350, cy + 350);   /* east edge */
      }
      if (r > 1 && !open_fn(c, r, c, r - 1))
      {
        add_wall(cx - 350, cy + 350, cx + 350, cy + 350);   /* north edge */
      }
    }
  }
}

static void build_maze5_world(void)
{
  build_world(edge_open);
}

static float ray_cast(float x, float y, float ang_rad)
{
  float dx = cosf(ang_rad);
  float dy = sinf(ang_rad);
  float best = 1.0e9f;
  int i;

  for (i = 0; i < s_nwalls; i++)
  {
    float ex = s_walls[i].x1 - s_walls[i].x0;
    float ey = s_walls[i].y1 - s_walls[i].y0;
    float den = dx * ey - dy * ex;
    float t;
    float u;

    if (fabsf(den) < 1e-9f) continue;
    t = ((s_walls[i].x0 - x) * ey - (s_walls[i].y0 - y) * ex) / den;
    u = ((s_walls[i].x0 - x) * dy - (s_walls[i].y0 - y) * dx) / den;
    if (t > 0.0f && u >= 0.0f && u <= 1.0f && t < best) best = t;
  }
  return best;
}

static float wall_clearance(float x, float y)
{
  float best = 1.0e9f;
  int i;

  for (i = 0; i < s_nwalls; i++)
  {
    float vx = s_walls[i].x1 - s_walls[i].x0;
    float vy = s_walls[i].y1 - s_walls[i].y0;
    float l2 = vx * vx + vy * vy;
    float t = ((x - s_walls[i].x0) * vx + (y - s_walls[i].y0) * vy) / l2;
    float d;

    t = (t < 0.0f) ? 0.0f : ((t > 1.0f) ? 1.0f : t);
    d = hypotf(x - (s_walls[i].x0 + t * vx), y - (s_walls[i].y0 + t * vy));
    if (d < best) best = d;
  }
  return best;
}

static void sim_scan(const pose_t *p)
{
  int b;

  for (b = 0; b < (int)LIDAR_GUARD_BINS; b++)
  {
    float ang = (p->heading_deg - (float)b) * 0.0174532925f;   /* CW bins */
    float d = ray_cast(p->x_mm, p->y_mm, ang);

    scan_age[b] = 0U;
    if (d < 4000.0f)
    {
      scan_dist[b] = (uint16_t)lroundf(d);
      scan_ret[b] = 1U;
    }
    else
    {
      scan_dist[b] = 0U;
      scan_ret[b] = 0U;
    }
  }
}

typedef struct
{
  int      finished;
  float    time_s;
  float    min_clear;
  float    path_mm;
  uint32_t plans;
  uint32_t switches;
  uint32_t no_path;
  int      pivot_cycles;
  uint16_t max_expanded;
  uint32_t guard_checks;
  uint32_t guard_vetoes;
} cont_run_t;

static cont_run_t run_continuous(float x0, float y0, float h0, int max_s, int verbose,
                                 int enforce)
{
  static path_point_t q[Q_PATH_CAPACITY];
  path_point_t h[Q_PATH_CAPACITY];
  maze_cont_stats_t cs0;
  maze_cont_stats_t cs1;
  cont_run_t res;
  path_tracker_t tr;
  path_point_t wp;
  pose_t pose;
  int qn = 0;
  int qi = 0;
  int have = 0;
  int k;
  int scale_pct = 100;
  int calm_k = 0;
  const float circ = 3.14159265f * 65.0f;

  memset(&res, 0, sizeof(res));
  maze_cont_set_speed_scale(1.0f);
  res.min_clear = 1.0e9f;
  pose = make_pose(x0, y0, h0, 0.0f, 0.0f);
  path_tracker_reset(&tr);
  maze_cont_reset();
  maze_cont_get_stats(&cs0);

  sim_scan(&pose);
  ogm_update(&pose, scan_dist, scan_age, scan_ret, 0U);
  ogm_update(&pose, scan_dist, scan_age, scan_ret, 0U);

  for (k = 0; k < max_s * 100; k++)
  {
    /* LiDAR, 10 Hz. */
    if (k % 10 == 0)
    {
      sim_scan(&pose);
      ogm_update(&pose, scan_dist, scan_age, scan_ret, 0U);
    }

    /* Planner, MAZE_CONT_PERIOD_MS. */
    if (k % (int)(MAZE_CONT_PERIOD_MS / 10U) == 0)
    {
      maze_cont_info_t info;
      uint16_t n = 0U;
      maze_cont_result_t rr = maze_plan_continuous(&pose, h, Q_PATH_CAPACITY, &n, &info);

      if (info.expanded > res.max_expanded) res.max_expanded = info.expanded;
      if (rr == MAZE_CONT_FINISHED)
      {
        res.finished = 1;
        break;
      }
      if (rr == MAZE_CONT_DRIVE && (info.changed || (qn - qi) < (int)MAZE_CONT_REFILL_AT))
      {
        memcpy(q, h, sizeof(h[0]) * n);
        qn = n;
        qi = 0;
        have = 0;
        if (verbose && info.changed)
        {
          printf("  t=%5.1f plan: %u pts, %lu mm left, kept %lu new %lu, goal %u\n",
                 k * 0.01, info.path_points, (unsigned long)info.remaining_mm,
                 (unsigned long)info.cost_kept, (unsigned long)info.cost_new,
                 info.ends_at_goal);
        }
      }
      else if (rr == MAZE_CONT_NO_PATH || rr == MAZE_CONT_ERROR ||
               rr == MAZE_CONT_HOLD)
      {
        qn = qi = 0;
        have = 0;
        if (verbose) printf("  t=%5.1f result %d\n", k * 0.01, (int)rr);
      }
    }

    /* PID task. */
    {
      int16_t l = 0;
      int16_t r = 0;
      float v = 0.0f;
      float w = 0.0f;
      float hr;

      if (have && path_arrived(&pose, &wp))
      {
        have = 0;
      }
      while (!have && qi < qn)
      {
        wp = q[qi++];
        if (!path_arrived(&pose, &wp)) { have = 1; break; }
      }
      if (have)
      {
        float vl;
        float vr;

        path_track_step_rate(&tr, &pose, &wp, &l, &r);
        vl = (float)l * circ / 60.0f;
        vr = (float)r * circ / 60.0f;
        v = 0.5f * (vl + vr);
        w = (vr - vl) / 130.0f;
        if (fabsf(v) < 1.0f && fabsf(w) > 0.01f) res.pivot_cycles++;
      }
      else
      {
        path_tracker_reset(&tr);
      }
      hr = pose.heading_deg * 0.0174532925f;
      pose.x_mm += v * cosf(hr) * 0.01f;
      pose.y_mm += v * sinf(hr) * 0.01f;
      pose.heading_deg += w * 57.2957795f * 0.01f;
      pose.v_mm_s = v;
      pose.w_dps = w * 57.2957795f;
      res.path_mm += fabsf(v) * 0.01f;
      /* Shadow guard: what the real lidar_guard (maze.c config) would say
       * about this motion, at the scan rate.  Reported, not enforced: the
       * point is to measure how often 240 mm/s trips the placeholder brake
       * model (reaction 200 ms, 200 mm/s^2) on a clean corridor. */
      if (k % 10 == 5)
      {
        int32_t g = maze_guard_evaluate(&pose, v, w * 57.2957795f,
                                        scan_dist, scan_age, scan_ret, 0U);
        res.guard_checks++;
        if (g != (int32_t)LIDAR_GUARD_ALLOW)
        {
          res.guard_vetoes++;
          if (getenv("GUARD_DEBUG") != NULL && res.guard_vetoes <= 12U)
          {
            printf("  veto %lu: g=%ld pose %.0f,%.0f h%.0f v%.0f w%.0f clear %.0f\n",
                   (unsigned long)res.guard_vetoes, (long)g, pose.x_mm, pose.y_mm,
                   pose.heading_deg, v, w * 57.2957795f,
                   wall_clearance(pose.x_mm + 45.0f * cosf(hr), pose.y_mm + 45.0f * sinf(hr)));
          }
          if (enforce)
          {
            /* What maze_run_continuous() does on BLOCKED: the PID task has
             * stopped the car and cleared Q_Path; drop the kept path, slow
             * down, wait 300 ms, re-plan. */
            qn = qi = 0;
            have = 0;
            pose.v_mm_s = 0.0f;
            pose.w_dps = 0.0f;
            path_tracker_reset(&tr);
            maze_cont_reset();
            scale_pct = (scale_pct * 60) / 100;
            if (scale_pct < 40) scale_pct = 40;
            maze_cont_set_speed_scale((float)scale_pct / 100.0f);
            calm_k = k;
            k += (int)(MAZE_CONT_REFUSE_WAIT_MS / 10U);
            continue;
          }
        }
      }
      if (enforce && scale_pct < 100 && (k - calm_k) > 200)
      {
        scale_pct += 10;
        if (scale_pct > 100) scale_pct = 100;
        maze_cont_set_speed_scale((float)scale_pct / 100.0f);
        calm_k = k;
      }
      {
        float bx = pose.x_mm + 45.0f * cosf(hr);
        float by = pose.y_mm + 45.0f * sinf(hr);
        float cl = wall_clearance(bx, by);
        if (cl < res.min_clear) res.min_clear = cl;
      }
    }
  }
  res.time_s = (float)k * 0.01f;
  maze_cont_get_stats(&cs1);
  res.plans = cs1.plans - cs0.plans;
  res.switches = cs1.switches - cs0.switches;
  res.no_path = cs1.no_path - cs0.no_path;
  if (verbose)
  {
    printf("  end pose %.0f,%.0f h%.0f\n", pose.x_mm, pose.y_mm, pose.heading_deg);
  }
  return res;
}

static void test_continuous(void)
{
  maze_field_t cfg;
  ogm_config_t oc;
  uint8_t clipped;
  cont_run_t r1;
  cont_run_t r2;
  path_point_t h[Q_PATH_CAPACITY];
  uint16_t n = 0U;
  maze_cont_info_t info;
  pose_t pose;

  build_maze5_world();
  five_by_five_cfg(&cfg);
  ogm_forget();
  check(maze_begin(&cfg) == 0, "continuous: 5x5 begins");

  /* No OGM -> the run must fall back to the leg mode, not refuse to move. */
  ogm_init();
  pose = make_pose(0.0f, 0.0f, 90.0f, 0.0f, 0.0f);
  check(maze_plan_continuous(&pose, h, Q_PATH_CAPACITY, &n, &info) == MAZE_CONT_NO_PATH,
        "continuous: no OGM -> FALLBACK");
  check(maze_plan_continuous(NULL, h, Q_PATH_CAPACITY, &n, &info) == MAZE_CONT_ERROR,
        "continuous: NULL pose -> ERROR");

  check(maze_ogm_window(&oc, &clipped) == 0, "continuous: window");
  check(ogm_begin(&oc) == 0, "continuous: OGM configured");

  /* Outward: Start -> Exit on an unknown map. */
  printf("continuous Start->Exit:\n");
  r1 = run_continuous(0.0f, 0.0f, 90.0f, 120, 1, 0);
  printf("continuous out: finished=%d t=%.1fs driven=%.0f mm plans=%lu switches=%lu no_path=%lu "
         "min_clear=%.0f mm pivot=%.2fs expanded<=%u\n",
         r1.finished, r1.time_s, r1.path_mm, (unsigned long)r1.plans,
         (unsigned long)r1.switches, (unsigned long)r1.no_path, r1.min_clear,
         r1.pivot_cycles * 0.01, r1.max_expanded);
  check(r1.finished == 1, "continuous: Start->Exit finishes on the MAZE5 corridor");
  check(r1.min_clear > (float)MAZE_BODY_RADIUS_MM, "continuous: the body never touches a wall");
  check(r1.time_s < 60.0f, "continuous: Start->Exit under 60 s at a 240 mm/s cruise");
  printf("continuous out: shadow guard (placeholder brake model) would veto %lu of %lu checks\n",
         (unsigned long)r1.guard_vetoes, (unsigned long)r1.guard_checks);

  /* Return: Exit -> Start on the SAME OGM (no Z between legs). */
  cfg.goal.col = 1U;
  cfg.goal.row = 5U;
  check(maze_begin(&cfg) == 0, "continuous: return leg begins");
  check(ogm_valid() == 1U, "continuous: the OGM survives into the return leg");
  {
    float gx = 0.0f;
    float gy = 0.0f;
    pose_t end;
    (void)maze_goal_point(&gx, &gy);
    /* The car stopped with its body on the exit centre, facing east-ish. */
    end = make_pose(2800.0f - 45.0f, 2800.0f, 0.0f, 0.0f, 0.0f);
    printf("continuous Exit->Start (goal %.0f,%.0f):\n", gx, gy);
    r2 = run_continuous(end.x_mm, end.y_mm, end.heading_deg, 120, 1, 0);
  }
  printf("continuous back: finished=%d t=%.1fs driven=%.0f mm plans=%lu switches=%lu "
         "min_clear=%.0f mm pivot=%.2fs\n",
         r2.finished, r2.time_s, r2.path_mm, (unsigned long)r2.plans,
         (unsigned long)r2.switches, r2.min_clear, r2.pivot_cycles * 0.01);
  check(r2.finished == 1, "continuous: Exit->Start finishes on the kept map");
  check(r2.min_clear > (float)MAZE_BODY_RADIUS_MM, "continuous: return leg never touches a wall");
  check(r2.path_mm <= r1.path_mm * 1.05f,
        "continuous: the return leg drives no more than 5% further than the outward one");
  check(r2.switches <= 5U, "continuous: the return leg plans on the kept map (few re-routes)");

  /* The same outward run with the guard ENFORCED, exactly like the firmware
   * loop (veto -> stop, drop the path, 60 % speed, 300 ms, re-plan; +10 % per
   * 2 s calm).  The guard runs on the PLACEHOLDER brake model (reaction
   * 200 ms, 200 mm/s^2) - the number this measures is "how much the
   * unmeasured guard costs", which is why WP0's braking table matters. */
  {
    cont_run_t r3;

    cfg.goal.col = 5U;
    cfg.goal.row = 1U;
    ogm_forget();
    check(maze_begin(&cfg) == 0, "continuous+guard: begins");
    ogm_init();
    check(ogm_begin(&oc) == 0, "continuous+guard: fresh OGM");
    r3 = run_continuous(0.0f, 0.0f, 90.0f, 180, 0, 1);
    /* MEASUREMENT, NOT A PASS CRITERION (2026-12-06).  With the placeholder
     * guard model the car stalls at the (5,3)->(4,3) turn at every cruise
     * speed tried (120/180/240 mm/s) and with any smoothing clearance
     * (50-120 mm): the 0.4 s delay term and the 180 mm static radius leave no
     * room for a rolling turn in a 700 mm corridor.  The field runs with the
     * guard bypassed ('u') today; before it is re-enabled the WP0 braking
     * table must replace reaction_ms / brake_mm_s2 (lidar_guard defaults) and
     * this line must be re-read.  The firmware hands such a run over to the
     * leg planner after MAZE_CONT_REFUSE_HANDOVER refusals. */
    printf("continuous out + guard ENFORCED: finished=%d t=%.1fs "
           "vetoes=%lu min_clear=%.0f mm  [brake rates are placeholders, maze.h]\n",
           r3.finished, r3.time_s, (unsigned long)r3.guard_vetoes, r3.min_clear);
    check(r3.guard_checks > 0U, "continuous+guard: the guard was evaluated");
    /* Regression for the 12-06 guarded field run (gave up after 12 refusals):
     * with the maze.h envelope the guarded car must get through the maze. */
    check(r3.finished == 1, "continuous+guard: Start->Exit finishes with the guard ENFORCED");
    check(r3.min_clear > (float)MAZE_BODY_RADIUS_MM, "continuous+guard: the body never touches a wall");
    check(r3.time_s < 60.0f, "continuous+guard: under 60 s");
  }

  ogm_init();
}

/* ------------------------------------------------------------------------- */
/* Regression: both short cuts are walled (field run 2026-12-06)             */
/* ------------------------------------------------------------------------- */
/* World (5x5, 700 mm, start (1,5), goal (3,3)):
 *   (1,5)-(1,4)  (1,4)-(2,4)  (1,4)-(1,3)  (1,3)-(1,2)  (1,2)-(2,2)
 *   (2,2)-(3,2)  (3,2)-(3,3)  (2,3)-(3,3)                 everything else wall
 * (2,3) touches the goal, so (1,4)->(2,4)->(2,3)->(3,3) and
 * (1,4)->(1,3)->(2,3)->(3,3) are 3 cells, the real route via (1,2) is 5.
 * OGM learns the two walls from the static simulated world. */
static int twowall_open(int c, int r, int c2, int r2)
{
  static const int open[][4] = {
    {1,5,1,4},{1,4,2,4},{1,4,1,3},{1,3,1,2},{1,2,2,2},{2,2,3,2},{3,2,3,3},{2,3,3,3}
  };
  unsigned i;

  for (i = 0; i < sizeof(open) / sizeof(open[0]); i++)
  {
    if ((open[i][0] == c && open[i][1] == r && open[i][2] == c2 && open[i][3] == r2) ||
        (open[i][0] == c2 && open[i][1] == r2 && open[i][2] == c && open[i][3] == r))
    {
      return 1;
    }
  }
  return 0;
}

/* Proper segment intersection (touching counts). */
static int seg_cross(float ax, float ay, float bx, float by,
                     float cx, float cy, float dx, float dy)
{
  float d1 = (dx - cx) * (ay - cy) - (dy - cy) * (ax - cx);
  float d2 = (dx - cx) * (by - cy) - (dy - cy) * (bx - cx);
  float d3 = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
  float d4 = (bx - ax) * (dy - ay) - (by - ay) * (dx - ax);

  return ((d1 * d2) <= 0.0f) && ((d3 * d4) <= 0.0f);
}

static int path_crosses(const psm_point_t *p, uint16_t n,
                        float cx, float cy, float dx, float dy)
{
  uint16_t i;

  for (i = 0U; i + 1U < n; i++)
  {
    if (seg_cross(p[i].x_mm, p[i].y_mm, p[i + 1U].x_mm, p[i + 1U].y_mm, cx, cy, dx, dy))
    {
      return 1;
    }
  }
  return 0;
}

static void ogm_fill(const float (*cells)[2], int ncells, int reps)
{
  int i;
  int k;

  for (i = 0; i < ncells; i++)
  {
    pose_t p = make_pose(cells[i][0], cells[i][1], 90.0f, 0.0f, 0.0f);

    for (k = 0; k < reps; k++)
    {
      sim_scan(&p);
      ogm_update(&p, scan_dist, scan_age, scan_ret, 0U);
    }
  }
}

static void test_cont_two_walls(void)
{
  static const float scan_at[][2] = {
    {0.0f, 0.0f}, {0.0f, 700.0f}, {700.0f, 700.0f}, {0.0f, 1400.0f}, {700.0f, 1400.0f},
    {0.0f, 2100.0f}, {700.0f, 2100.0f}, {1400.0f, 2100.0f}, {1400.0f, 1400.0f}
  };
  maze_field_t cfg;
  ogm_config_t oc;
  uint8_t clipped;
  path_point_t h[Q_PATH_CAPACITY];
  maze_cont_info_t info;
  maze_cont_result_t rr;
  const psm_point_t *pp = NULL;
  uint16_t pn;
  uint16_t n = 0U;
  pose_t pose;
  int crossed;

  five_by_five_cfg(&cfg);
  cfg.goal.col = 3U;
  cfg.goal.row = 3U;
  ogm_forget();
  check(maze_begin(&cfg) == 0, "two walls: 5x5 begins, goal (3,3)");
  ogm_init();
  build_world(twowall_open);
  check(maze_ogm_window(&oc, &clipped) == 0, "two walls: window");
  check(ogm_begin(&oc) == 0, "two walls: fresh OGM");
  ogm_fill(scan_at, (int)(sizeof(scan_at) / sizeof(scan_at[0])), 3);

  /* 3. Plan from (1,4). */
  pose = make_pose(0.0f, 700.0f, 90.0f, 0.0f, 0.0f);
  maze_cont_reset();
  rr = maze_plan_continuous(&pose, h, Q_PATH_CAPACITY, &n, &info);
  pn = maze_cont_path(&pp);
  check(rr == MAZE_CONT_DRIVE, "two walls: continuous plan drives");
  crossed = path_crosses(pp, pn, 350.0f, 1050.0f, 350.0f, 1750.0f) ||
            path_crosses(pp, pn, 350.0f, 1050.0f, 1050.0f, 1050.0f);
  check(!crossed, "two walls: the path crosses neither (1,3)E nor (2,4)N");
  printf("two OGM walls: %u path points, %lu mm, crossed=%d\n",
         pn, (unsigned long)info.remaining_mm, crossed);
  ogm_forget();

  ogm_init();
}

/* ------------------------------------------------------------------------- */
/* Debounce + tabu when the kept path is blocked                             */
/* ------------------------------------------------------------------------- */
/* Ring world: only the outer ring of cells is open.  The car sits at (1,3)
 * facing north; the goal (5,1) is 6 cells away going north, 10 going south.
 * A block across (1,2)-(1,1) turns the only fresh plan into a U-turn. */
static int s_ring_block;

static int ring_open(int c, int r, int c2, int r2)
{
  if (c == c2)   /* vertical edge: open on column 1 and 5 */
  {
    if (c == 1 && s_ring_block && ((r == 2 && r2 == 1) || (r == 1 && r2 == 2)))
    {
      return 0;
    }
    return (c == 1 || c == 5);
  }
  return (r == 1 || r == 5);   /* horizontal edge: open on row 1 and 5 */
}

static void ring_ogm(const ogm_config_t *oc, int fresh)
{
  float cells[16][2];
  int nc = 0;
  int c;
  int r;

  for (r = 1; r <= 5; r++)
  {
    for (c = 1; c <= 5; c++)
    {
      if (c == 1 || c == 5 || r == 1 || r == 5)
      {
        cells[nc][0] = (float)(c - 1) * 700.0f;
        cells[nc][1] = (float)(5 - r) * 700.0f;
        nc++;
      }
    }
  }
  if (fresh)
  {
    ogm_init();
    (void)ogm_begin(oc);
  }
  build_world(ring_open);
  ogm_fill((const float (*)[2])cells, nc, 3);
}

static float path_dir_y(void)
{
  const psm_point_t *pp = NULL;
  uint16_t pn = maze_cont_path(&pp);
  uint16_t i;

  for (i = 0U; i < pn; i++)
  {
    if (hypotf((float)pp[i].x_mm - 0.0f, (float)pp[i].y_mm - 1400.0f) >= 150.0f)
    {
      return (float)pp[i].y_mm - 1400.0f;
    }
  }
  return 0.0f;
}

static void block_from_car(const pose_t *pose)
{
  int k;

  s_ring_block = 1;
  build_world(ring_open);
  for (k = 0; k < 6; k++)
  {
    sim_scan(pose);
    ogm_update(pose, scan_dist, scan_age, scan_ret, 0U);
  }
}

static void test_cont_debounce(void)
{
  maze_field_t cfg;
  ogm_config_t oc;
  uint8_t clipped;
  path_point_t h[Q_PATH_CAPACITY];
  maze_cont_info_t info;
  maze_cont_result_t rr;
  maze_cont_stats_t s0;
  maze_cont_stats_t s1;
  uint16_t n = 0U;
  pose_t pose;
  uint32_t k;
  uint32_t switched_after = 0U;

  five_by_five_cfg(&cfg);
  ogm_forget();
  check(maze_begin(&cfg) == 0, "debounce: 5x5 begins, goal (5,1)");
  check(maze_ogm_window(&oc, &clipped) == 0, "debounce: window");
  s_ring_block = 0;
  ring_ogm(&oc, 1);
  maze_cont_get_stats(&s0);

  pose = make_pose(0.0f, 1400.0f, 90.0f, 0.0f, 0.0f);
  maze_cont_reset();
  rr = maze_plan_continuous(&pose, h, Q_PATH_CAPACITY, &n, &info);
  check(rr == MAZE_CONT_DRIVE && info.changed == 1U, "debounce: first plan adopted");
  check(path_dir_y() > 100.0f, "debounce: first plan heads north (the short way)");

  /* A one-frame block: HOLD, then the block is gone and the path is kept. */
  block_from_car(&pose);
  rr = maze_plan_continuous(&pose, h, Q_PATH_CAPACITY, &n, &info);
  check(rr == MAZE_CONT_HOLD && info.hold == 1U, "debounce: blocked + U-turn plan -> HOLD 1");
  check(path_dir_y() > 100.0f, "debounce: the kept path is not replaced while holding");
  s_ring_block = 0;
  ring_ogm(&oc, 1);
  rr = maze_plan_continuous(&pose, h, Q_PATH_CAPACITY, &n, &info);
  check(rr == MAZE_CONT_DRIVE && info.changed == 0U,
        "debounce: block gone on the next frame -> no U-turn at all");
  check(path_dir_y() > 100.0f, "debounce: still heading north");

  /* A persistent block: HOLD for FLIP_CONFIRM-1 plans, then the U-turn. */
  block_from_car(&pose);
  for (k = 1U; k < (uint32_t)MAZE_CONT_FLIP_CONFIRM; k++)
  {
    rr = maze_plan_continuous(&pose, h, Q_PATH_CAPACITY, &n, &info);
    check(rr == MAZE_CONT_HOLD && info.hold == (uint8_t)k, "debounce: persistent block held");
  }
  rr = maze_plan_continuous(&pose, h, Q_PATH_CAPACITY, &n, &info);
  check(rr == MAZE_CONT_DRIVE && info.changed == 1U,
        "debounce: U-turn adopted after MAZE_CONT_FLIP_CONFIRM plans");
  check(path_dir_y() < -100.0f, "debounce: the adopted path heads south (round the ring)");

  /* The block disappears (OGM artefact).  The way north is 2800 mm shorter,
   * but it runs through the tabu point: kept for the tabu window, and only
   * then does the ordinary hysteresis turn the car back. */
  s_ring_block = 0;
  ring_ogm(&oc, 1);
  rr = maze_plan_continuous(&pose, h, Q_PATH_CAPACITY, &n, &info);
  check(rr == MAZE_CONT_DRIVE && info.changed == 0U && info.tabu == 1U,
        "debounce: the cheaper way back through the blocked spot is tabu");
  check(path_dir_y() < -100.0f, "debounce: still heading south under the tabu");
  for (k = 2U; k <= (uint32_t)MAZE_CONT_TABU_PLANS + 3U; k++)
  {
    rr = maze_plan_continuous(&pose, h, Q_PATH_CAPACITY, &n, &info);
    if (rr == MAZE_CONT_DRIVE && info.changed == 1U)
    {
      switched_after = k;
      break;
    }
  }
  check(switched_after >= (uint32_t)MAZE_CONT_TABU_PLANS - 1U,
        "debounce: no switch back while the tabu is active");
  check(switched_after != 0U, "debounce: the tabu expires and the short way is taken again");
  maze_cont_get_stats(&s1);
  printf("debounce: holds=%lu tabu_kept=%lu switched back after %lu plans\n",
         (unsigned long)(s1.holds - s0.holds), (unsigned long)(s1.tabu_kept - s0.tabu_kept),
         (unsigned long)switched_after);

  s_ring_block = 0;
  ogm_init();
  ogm_forget();
}

/* Field-log diagnostics (2026-12-08): which beam vetoed, and the side walls.
 * Sensor bins are clockwise (MAZE_LIDAR_CW): guard angle a <-> sensor bin
 * (360 - a) % 360, so +15 deg (left of forward) is sensor bin 345. */
static void test_guard_diag(void)
{
  pose_t pose = make_pose(0.0f, 0.0f, 90.0f, 200.0f, 0.0f);
  maze_guard_diag_t d;
  maze_sides_t sd;
  int32_t r;

  maze_init();
  maze_guard_arm(1U);
  maze_guard_diag(&d);
  check(d.seq == 0U, "no diagnostic before the first veto");

  fill_scan(5000U, 1U, 0U);
  r = maze_guard_evaluate(&pose, 240.0f, 0.0f, scan_dist, scan_age, scan_ret, 100U);
  check(r == (int32_t)LIDAR_GUARD_ALLOW, "diag: clear scan allows");

  scan_dist[345] = 200U;                               /* one echo at +15 deg */
  r = maze_guard_evaluate(&pose, 240.0f, -12.0f, scan_dist, scan_age, scan_ret, 110U);
  check(r == (int32_t)LIDAR_GUARD_STOP_OBSTACLE, "diag: one close echo vetoes");
  maze_guard_diag(&d);
  check(d.seq == 1U, "first veto captured once");
  check(d.result == (int32_t)LIDAR_GUARD_STOP_OBSTACLE, "captured result 1");
  check(d.beam_deg == 15, "bisection names the +15 deg bin (left of forward)");
  check(d.beam_mm == 200U && d.beam_age_ms == 0U, "captured bin range and age");
  check(d.req_v_mm_s == 240.0f && d.req_w_dps == -12.0f, "requested v / w recorded");
  check(d.meas_v_mm_s == 200.0f, "measured v recorded");
  check(d.t_ms == 110U, "capture time recorded");

  (void)maze_guard_evaluate(&pose, 240.0f, 0.0f, scan_dist, scan_age, scan_ret, 132U);
  maze_guard_diag(&d);
  check(d.seq == 1U, "the same verdict repeating is not re-captured");

  fill_scan(5000U, 1U, 0U);
  scan_age[90] = 500U;                                 /* guard bin 270 = -90 */
  r = maze_guard_evaluate(&pose, 240.0f, 0.0f, scan_dist, scan_age, scan_ret, 154U);
  check(r == (int32_t)LIDAR_GUARD_STOP_STALE, "diag: one stale bin -> STALE");
  maze_guard_diag(&d);
  check(d.seq == 2U && d.result == (int32_t)LIDAR_GUARD_STOP_STALE, "a changed reason is captured");
  check(d.beam_deg == -90 && d.beam_age_ms == 500U, "STALE names the oldest bin (right side)");

  fill_scan(5000U, 1U, 0U);
  r = maze_guard_evaluate(&pose, 5000.0f, 0.0f, scan_dist, scan_age, scan_ret, 176U);
  check(r == (int32_t)LIDAR_GUARD_ERR_ARGUMENT, "diag: absurd request -> ERR_ARGUMENT");
  maze_guard_diag(&d);
  check(d.seq == 3U && d.beam_deg == -999, "ERR_ARGUMENT has no bin");

  /* Re-arming starts a new episode: the same reason is captured again. */
  maze_guard_arm(1U);
  (void)maze_guard_evaluate(&pose, 5000.0f, 0.0f, scan_dist, scan_age, scan_ret, 200U);
  maze_guard_diag(&d);
  check(d.seq == 4U, "a new run captures its first veto even if the reason is unchanged");
  maze_guard_arm(0U);

  /* Side walls: left 90 (sensor 270), right -90 (sensor 90), front 0. */
  fill_scan(5000U, 1U, 0U);
  scan_dist[270] = 300U;
  scan_dist[90] = 400U;
  scan_dist[0] = 600U;
  scan_dist[275] = 200U;  scan_age[275] = 500U;        /* stale, closer: ignored */
  scan_dist[265] = 120U;                               /* self-occlusion: ignored */
  maze_side_ranges(scan_dist, scan_age, scan_ret, &sd);
  check(sd.left_mm == 300U, "left wall = nearest fresh echo around +90");
  check(sd.right_mm == 400U, "right wall = nearest fresh echo around -90");
  check(sd.front_mm == 600U, "front = nearest fresh echo around 0");
  fill_scan(0U, 0U, 0U);
  maze_side_ranges(scan_dist, scan_age, scan_ret, &sd);
  check(sd.left_mm == 0U && sd.right_mm == 0U && sd.front_mm == 0U, "no echo -> 0");
}

static void test_start_escape(void)
{
  static ogm_image_t image;
  image.cfg.window = (ogm_window_t){-1000, -1000, 40, 40};
  image.version = 1U;
  image.cells[20][24] = OGM_OCC_LOGODDS;
  ogm_init();
  check(ogm_restore(&image, &image.cfg), "escape: restore occupied-cell fixture");

  pose_t pose = make_pose(40, 25, 0, 0, 0);
  fill_scan(3000, 1, 0);
  scan_dist[0] = 160;
  check(maze_escape_speed_rpm(288) == 42 && maze_escape_speed_rpm(60) == 8,
        "escape: RPM rounds down to stay within half cruise");
  check(maze_escape_clear(&pose, -50, 1, scan_dist, scan_age, scan_ret),
        "escape: straight reverse increases 115 mm clearance to 165 mm");
  check(!maze_escape_clear(&pose, 50, 1, scan_dist, scan_age, scan_ret),
        "escape: reject direction toward occupied cell");
  scan_ret[180] = 0;
  check(!maze_escape_clear(&pose, -50, 1, scan_dist, scan_age, scan_ret),
        "escape: missing return in swept space cannot approve reverse");
  scan_ret[180] = 1;
  scan_age[180] = MAZE_SCAN_MAX_AGE_MS + 1U;
  check(!maze_escape_clear(&pose, -50, 1, scan_dist, scan_age, scan_ret),
        "escape: stale return cannot approve reverse");
  scan_age[180] = 0;
  scan_dist[180] = 110;
  check(!maze_escape_clear(&pose, -50, 1, scan_dist, scan_age, scan_ret),
        "escape: a rear obstacle aborts reverse");
  scan_dist[180] = 3000;
  pose.x_mm = 51;
  check(!maze_escape_clear(&pose, -50, 1, scan_dist, scan_age, scan_ret),
        "escape: refuse an initial footprint inside the motion margin");
  ogm_forget();
}

int main(void)
{
  test_start_escape();
  test_motion();
  test_guard();
  test_guard_diag();
  test_ogm_window();
  test_field_lifecycle();
  test_continuous();
  test_cont_two_walls();
  test_cont_debounce();
  printf("\n%s: %d checks, %d failures\n",
         (failures == 0) ? "PASS" : "FAIL", checks, failures);
  return (failures == 0) ? 0 : 1;
}
