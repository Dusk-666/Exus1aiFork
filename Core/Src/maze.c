/* Continuous OGM navigation and LiDAR collision-gate adapter. */

#include "maze.h"
#include "astar.h"
#include "board_pins.h"

#include <math.h>
#include <string.h>

/* Planner hot path (observation + every 200 ms re-plan): optimised even in the
 * -O0 Debug build.  Breakpoints in this file may skip lines. */
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize ("O2")
#endif

/* Collision-gate tuning lives in maze.h (MAZE_GUARD_*); the host closed loop
 * sweeps it with -D, hence #ifndef there. */
#define MAZE_RAD_PER_DEG  0.01745329251994329577
#define MAZE_DEG_PER_RAD  57.29577951308232088

/* The RPLidar family spins CLOCKWISE seen from above, so the reported angle
 * grows clockwise while lidar_guard (and the map here) measure angles
 * counter-clockwise.  MAZE_LIDAR_CW = 1 feeds bin b to the guard as bin
 * (360 - b) and rotates observations by -b degrees; if a scan with a known
 * object on the left ends up on the right, this constant is the whole fix. */
#define MAZE_LIDAR_CW      ((int)MAZE_LIDAR_CW_FLAG)

/* ========================================================================== */
/* internal state                                                             */
/* ========================================================================== */
typedef struct
{
  maze_field_t cfg;
  uint8_t            initialized;
  maze_state_t       state;
} maze_int_t;

static maze_int_t  s_maze;
static maze_stats_t s_stats;

static const int8_t MAZE_DIR_E[4] = {0, 1, 0, -1};
static const int8_t MAZE_DIR_N[4] = {1, 0, -1, 0};
static lidar_guard_config_t s_guard_cfg;
static lidar_guard_scan_t s_guard_scan;
static uint8_t s_guard_cfg_ready;
static volatile uint8_t s_guard_armed;
static volatile uint32_t s_guard_value;
static volatile uint32_t s_guard_stamp_ms;
/* Veto diagnostics (maze_guard_diag): written by the LiDAR task inside
 * maze_guard_evaluate(), read by the PID task.  seq is written last. */
static lidar_guard_scan_t s_guard_probe;          /* bisection scratch, 3.2 KB */
static int32_t            s_guard_prev = 0;       /* last verdict (capture on change) */
static maze_guard_diag_t  s_guard_diag[2];
static volatile uint32_t  s_guard_diag_seq;


/* ========================================================================== */
/* small helpers                                                              */
/* ========================================================================== */
static float maze_abs(float v)
{
  return (v < 0.0f) ? -v : v;
}

/* The pose frame's +x (right) and +y (forward) axes, expressed in the map.
 * At power-up the car's forward axis is the configured initial heading, and
 * "right" is one clockwise compass step from it. */
static void maze_axes_f(float *fux, float *fuy, float *fvx, float *fvy)
{
  uint8_t a = (uint8_t)s_maze.cfg.initial_heading;
  uint8_t right = (uint8_t)((a + 1U) & 3U);

  *fux = (float)MAZE_DIR_E[right];
  *fuy = (float)MAZE_DIR_N[right];
  *fvx = (float)MAZE_DIR_E[a];
  *fvy = (float)MAZE_DIR_N[a];
}

static void maze_xy_to_map(float x, float y, float *east, float *north)
{
  float fux;
  float fuy;
  float fvx;
  float fvy;

  maze_axes_f(&fux, &fuy, &fvx, &fvy);
  *east = (x * fux) + (y * fvx);
  *north = (x * fuy) + (y * fvy);
}

static void maze_pose_to_map(const pose_t *pose, float *east, float *north)
{
  maze_xy_to_map(pose->x_mm, pose->y_mm, east, north);
}

/* The transform is a rotation, so the inverse is the transpose. */
static void maze_map_to_pose(float east, float north, float *x, float *y)
{
  float fux;
  float fuy;
  float fvx;
  float fvy;

  maze_axes_f(&fux, &fuy, &fvx, &fvy);
  *x = (east * fux) + (north * fuy);
  *y = (east * fvx) + (north * fvy);
}

/* pose heading -> compass index.  pose heading 90 deg is "straight ahead at
 * power-up" = initial_heading; turning counter-clockwise (positive heading)
 * walks the compass BACKWARDS, hence (initial - steps). */
/* 浣嶅Э鏈濆悜 -> 缃楃洏鏂瑰悜锛圢/E/S/W锛岀紪鍙?0..3锛夈€?
 * pose 鐨?heading=90掳 琛ㄧず"涓婄數鏃剁殑杞﹀ご鏂瑰悜"锛屼篃灏辨槸閰嶇疆閲岀殑 initial_heading銆?
 * 浠庤繖閲屽紑濮嬶紝姣忛€嗘椂閽堣浆 90掳锛坔eading 澧炲姞 90锛夌綏鐩樻柟鍚戝氨瑕?鍊掗€€涓€鏍?锛?
 * 鎵€浠ユ槸 (initial - steps)銆傜綏鐩樼紪鍙峰拰閫嗘椂閽堟柟鍚戠浉鍙嶏紝杩欐槸鏈嚱鏁板敮涓€鐨勯毦鐐广€?*/
static uint8_t maze_cell_of(float east, float north, maze_cell_t *cell)
{
  float cell_mm = (float)s_maze.cfg.cell_mm;
  int32_t col = (int32_t)s_maze.cfg.start.col + (int32_t)lroundf(east / cell_mm);
  int32_t row = (int32_t)s_maze.cfg.start.row - (int32_t)lroundf(north / cell_mm);

  if ((col < 1) || (col > (int32_t)s_maze.cfg.cols) ||
      (row < 1) || (row > (int32_t)s_maze.cfg.rows))
  {
    return 0U;
  }
  cell->col = (uint16_t)col;
  cell->row = (uint16_t)row;
  return 1U;
}

static uint8_t maze_same_field(const maze_field_t *a,
                               const maze_field_t *b)
{
  return ((a->cols == b->cols) && (a->rows == b->rows) &&
          (a->cell_mm == b->cell_mm) &&
          (a->start.col == b->start.col) && (a->start.row == b->start.row) &&
          (a->initial_heading == b->initial_heading)) ? 1U : 0U;
}

/* The pose-frame window the OGM should cover for the current field.
 *
 * The OGM is anchored to the pose frame, not to maze cells, so the window is
 * the field's outer rectangle (cell centres +- half a cell) transformed to the
 * pose frame and padded by MAZE_OGM_MARGIN_MM.  Snapped outward to whole
 * 50 mm cells.  A field too large for the 80x80 budget is clipped at the start
 * end (the map then covers the start and as much of the field as fits) and
 * *clipped is set so the log can say the map is partial instead of implying it
 * covers the whole field.
 *
 * Recomputing it is deterministic, which is what makes ogm_begin() keep the
 * map on the return leg: same field -> identical window -> the cells survive. */
int maze_ogm_window(ogm_config_t *out, uint8_t *clipped)
{
  float e0;
  float e1;
  float n0;
  float n1;
  float xs[4];
  float ys[4];
  float minx = 0.0f;
  float maxx = 0.0f;
  float miny = 0.0f;
  float maxy = 0.0f;
  float cell;
  float half;
  uint16_t i;

  if ((out == NULL) || (s_maze.initialized == 0U))
  {
    return -1;
  }
  if (clipped != NULL)
  {
    *clipped = 0U;
  }

  cell = (float)s_maze.cfg.cell_mm;
  half = 0.5f * cell;

  /* Outer walls of the field, in the field frame. */
  e0 = ((1.0f - (float)s_maze.cfg.start.col) * cell) - half;
  e1 = (((float)s_maze.cfg.cols - (float)s_maze.cfg.start.col) * cell) + half;
  n0 = (((float)s_maze.cfg.start.row - (float)s_maze.cfg.rows) * cell) - half;
  n1 = (((float)s_maze.cfg.start.row - 1.0f) * cell) + half;

  maze_map_to_pose(e0, n0, &xs[0], &ys[0]);
  maze_map_to_pose(e0, n1, &xs[1], &ys[1]);
  maze_map_to_pose(e1, n0, &xs[2], &ys[2]);
  maze_map_to_pose(e1, n1, &xs[3], &ys[3]);

  for (i = 0U; i < 4U; i++)
  {
    if (i == 0U)
    {
      minx = maxx = xs[0];
      miny = maxy = ys[0];
    }
    if (xs[i] < minx) { minx = xs[i]; }
    if (xs[i] > maxx) { maxx = xs[i]; }
    if (ys[i] < miny) { miny = ys[i]; }
    if (ys[i] > maxy) { maxy = ys[i]; }
  }

  minx -= (float)MAZE_OGM_MARGIN_MM;
  maxx += (float)MAZE_OGM_MARGIN_MM;
  miny -= (float)MAZE_OGM_MARGIN_MM;
  maxy += (float)MAZE_OGM_MARGIN_MM;

  /* Snap outward to whole cells. */
  {
    int32_t gx0 = (int32_t)floorf(minx / (float)OGM_RES_MM) * (int32_t)OGM_RES_MM;
    int32_t gy0 = (int32_t)floorf(miny / (float)OGM_RES_MM) * (int32_t)OGM_RES_MM;
    int32_t gx1 = (int32_t)ceilf(maxx / (float)OGM_RES_MM) * (int32_t)OGM_RES_MM;
    int32_t gy1 = (int32_t)ceilf(maxy / (float)OGM_RES_MM) * (int32_t)OGM_RES_MM;
    int32_t span_x = gx1 - gx0;
    int32_t span_y = gy1 - gy0;

    if ((span_x / (int32_t)OGM_RES_MM) > (int32_t)OGM_MAX_COLS)
    {
      span_x = (int32_t)OGM_MAX_COLS * (int32_t)OGM_RES_MM;
      if (clipped != NULL) { *clipped = 1U; }
    }
    if ((span_y / (int32_t)OGM_RES_MM) > (int32_t)OGM_MAX_ROWS)
    {
      span_y = (int32_t)OGM_MAX_ROWS * (int32_t)OGM_RES_MM;
      if (clipped != NULL) { *clipped = 1U; }
    }

    out->window.min_x_mm = gx0;
    out->window.min_y_mm = gy0;
    out->window.cols = (uint16_t)(span_x / (int32_t)OGM_RES_MM);
    out->window.rows = (uint16_t)(span_y / (int32_t)OGM_RES_MM);
    if (out->window.cols == 0U) { out->window.cols = 1U; }
    if (out->window.rows == 0U) { out->window.rows = 1U; }
  }
  out->lidar_cw = (uint8_t)MAZE_LIDAR_CW;
  return 0;
}

int maze_goal_point(float *x_mm, float *y_mm)
{
  float east;
  float north;

  if ((x_mm == NULL) || (y_mm == NULL) || (s_maze.initialized == 0U))
  {
    return -1;
  }
  /* Cell centres are offsets of whole cells from the start cell centre. */
  east = ((float)s_maze.cfg.goal.col - (float)s_maze.cfg.start.col) *
         (float)s_maze.cfg.cell_mm;
  north = ((float)s_maze.cfg.start.row - (float)s_maze.cfg.goal.row) *
          (float)s_maze.cfg.cell_mm;
  maze_map_to_pose(east, north, x_mm, y_mm);
  return 0;
}

static void maze_cont_forget(void);   /* continuous-mode section below */

void maze_init(void)
{
  memset(&s_maze, 0, sizeof(s_maze));
  memset(&s_stats, 0, sizeof(s_stats));
  s_stats.guard_result = (int32_t)LIDAR_GUARD_ALLOW;
  memset(s_guard_diag, 0, sizeof(s_guard_diag));
  s_guard_diag_seq = 0U;
  s_guard_prev = (int32_t)LIDAR_GUARD_ALLOW;
}

maze_field_result_t maze_field_validate(const maze_field_t *cfg)
{
  if (cfg == NULL)
  {
    return MAZE_FIELD_NULL;
  }
  if ((cfg->cols == 0U) || (cfg->cols > MAZE_FIELD_MAX_CELLS) ||
      (cfg->rows == 0U) || (cfg->rows > MAZE_FIELD_MAX_CELLS))
  {
    return MAZE_FIELD_SIZE;
  }
  if ((cfg->cell_mm < MAZE_FIELD_MIN_MM) || (cfg->cell_mm > MAZE_FIELD_MAX_MM))
  {
    return MAZE_FIELD_CELL_SIZE;
  }
  if ((cfg->start.col == 0U) || (cfg->start.col > cfg->cols) ||
      (cfg->start.row == 0U) || (cfg->start.row > cfg->rows) ||
      (cfg->goal.col == 0U) || (cfg->goal.col > cfg->cols) ||
      (cfg->goal.row == 0U) || (cfg->goal.row > cfg->rows))
  {
    return MAZE_FIELD_CELL;
  }
  if (cfg->initial_heading > MAZE_WEST)
  {
    return MAZE_FIELD_HEADING;
  }
  return MAZE_FIELD_OK;
}

int maze_begin(const maze_field_t *cfg)
{
  if (maze_field_validate(cfg) != MAZE_FIELD_OK)
  {
    maze_stop(MAZE_STATE_ERROR);
    return -1;
  }
  if ((s_maze.initialized == 0U) || (maze_same_field(&s_maze.cfg, cfg) == 0U))
  {
    ogm_forget();
  }
  s_maze.cfg = *cfg;
  s_maze.initialized = 1U;
  s_maze.state = MAZE_STATE_RUNNING;
  maze_cont_forget();
  return 0;
}

void maze_stop(maze_state_t reason)
{
  s_maze.state = reason;
}

/* ========================================================================== */
/* public: one planning step                                                  */
/* ========================================================================== */
/* Arrival is about the BODY centre, because that is what the
 * cell centre means.  The pose reference is the AXLE, 45 mm behind it, so the
 * test has to move the pose forward along the heading first - comparing the
 * axle directly would report "not at the centre" for ever, since the controller
 * deliberately stops 45 mm short. */
static uint8_t maze_at_goal_center(const pose_t *pose)
{
  float heading_rad = pose->heading_deg * (float)MAZE_RAD_PER_DEG;
  float body_x = pose->x_mm + (MAZE_CENTER_FORWARD_MM * cosf(heading_rad));
  float body_y = pose->y_mm + (MAZE_CENTER_FORWARD_MM * sinf(heading_rad));
  float body_east;
  float body_north;
  float goal_east = ((float)s_maze.cfg.goal.col - (float)s_maze.cfg.start.col)
                    * (float)s_maze.cfg.cell_mm;
  float goal_north = ((float)s_maze.cfg.start.row - (float)s_maze.cfg.goal.row)
                     * (float)s_maze.cfg.cell_mm;

  maze_xy_to_map(body_x, body_y, &body_east, &body_north);

  return ((maze_abs(body_east - goal_east) <= MAZE_CENTER_TOL_MM) &&
          (maze_abs(body_north - goal_north) <= MAZE_CENTER_TOL_MM)) ? 1U : 0U;
}

static uint8_t maze_stopped(const pose_t *pose)
{
  return ((maze_abs(pose->v_mm_s) <= MAZE_STOPPED_MM_S) &&
          (maze_abs(pose->w_dps) <= MAZE_STOPPED_DPS)) ? 1U : 0U;
}

/* continuous mode (maze.h section 7)                                         */
/* ========================================================================== */
/* All of it is PathGen-only state.  Static: ~4 KB together
 * with path_smooth's work array, none of it on the 1.5 KB PathGen stack. */
static astar_grid_t      s_cgrid;
static astar_point_t     s_capts[MAZE_CONT_ASTAR_POINTS];
static psm_point_t       s_cpath[PSM_MAX_POINTS];   /* the path the car is on */
static psm_point_t       s_ctmp[PSM_MAX_POINTS];    /* a fresh candidate      */
static uint16_t          s_cn;
static uint16_t          s_cidx;
static uint8_t           s_cvalid;
static uint8_t           s_cgoal_end;
static float             s_cscale = 1.0f;
static maze_cont_stats_t s_cstats;

/* Debounce / tabu state (maze.h, "DEBOUNCE WHEN THE KEPT PATH IS BLOCKED"). */
static uint8_t           s_cflip;        /* consecutive reversal plans       */
static uint8_t           s_ctabu_left;   /* plans the tabu point stays active*/
static float             s_ctabu_x;
static float             s_ctabu_y;

static void maze_cont_forget(void)
{
  s_cflip = 0U;
  s_ctabu_left = 0U;
}

/* Unit direction of a path from point `from`: towards the first point at least
 * MAZE_CONT_DIR_PROBE_MM away from (x, y) (or the last point).  0 if the path
 * never leaves the car. */
static uint8_t maze_path_dir(const psm_point_t *p, uint16_t n, uint16_t from,
                             float x, float y, float *ux, float *uy)
{
  uint16_t i;
  float dx = 0.0f;
  float dy = 0.0f;
  float len;

  for (i = from; i < n; i++)
  {
    dx = (float)p[i].x_mm - x;
    dy = (float)p[i].y_mm - y;
    if (((dx * dx) + (dy * dy)) >= (MAZE_CONT_DIR_PROBE_MM * MAZE_CONT_DIR_PROBE_MM))
    {
      break;
    }
  }
  len = sqrtf((dx * dx) + (dy * dy));
  if (len < 1.0f)
  {
    return 0U;
  }
  *ux = dx / len;
  *uy = dy / len;
  return 1U;
}

static uint8_t maze_grid_blocked_xy(const astar_grid_t *g, float x, float y)
{
  float fc = (x - (float)g->min_x_mm) / (float)ASTAR_PLAN_MM;
  float fr = (y - (float)g->min_y_mm) / (float)ASTAR_PLAN_MM;

  if ((fc < 0.0f) || (fr < 0.0f))
  {
    return 1U;
  }
  return astar_grid_blocked(g, (uint16_t)fc, (uint16_t)fr);
}

/* Where the kept path is blocked: its first point outside PSM_EXEMPT_MM of the
 * car that lies in a blocked cell.  Falls back to the path point
 * MAZE_CONT_TABU_RADIUS_MM ahead (the sampling of psm_cost is finer than the
 * 60 mm path points, so the blocked sample may sit between two of them). */
static void maze_block_point(const astar_grid_t *g, const psm_point_t *p, uint16_t n,
                             uint16_t from, float x, float y, float *bx, float *by)
{
  uint16_t i;
  uint16_t ahead = from;

  for (i = from; i < n; i++)
  {
    float dx = (float)p[i].x_mm - x;
    float dy = (float)p[i].y_mm - y;
    float d2 = (dx * dx) + (dy * dy);

    if ((ahead == from) && (d2 >= (MAZE_CONT_TABU_RADIUS_MM * MAZE_CONT_TABU_RADIUS_MM)))
    {
      ahead = i;
    }
    if ((d2 > (PSM_EXEMPT_MM * PSM_EXEMPT_MM)) && (maze_grid_blocked_xy(g, (float)p[i].x_mm, (float)p[i].y_mm) != 0U))
    {
      *bx = (float)p[i].x_mm;
      *by = (float)p[i].y_mm;
      return;
    }
  }
  if (ahead >= n)
  {
    ahead = (n > 0U) ? (uint16_t)(n - 1U) : 0U;
  }
  *bx = (float)p[ahead].x_mm;
  *by = (float)p[ahead].y_mm;
}

/* Does the path pass within MAZE_CONT_TABU_RADIUS_MM of the tabu point? */
static uint8_t maze_path_hits_tabu(const psm_point_t *p, uint16_t n)
{
  uint16_t i;

  for (i = 0U; i < n; i++)
  {
    float dx = (float)p[i].x_mm - s_ctabu_x;
    float dy = (float)p[i].y_mm - s_ctabu_y;

    if (((dx * dx) + (dy * dy)) <= (MAZE_CONT_TABU_RADIUS_MM * MAZE_CONT_TABU_RADIUS_MM))
    {
      return 1U;
    }
  }
  return 0U;
}

void maze_cont_set_speed_scale(float scale)
{
  s_cscale = (scale < 0.1f) ? 0.1f : ((scale > 1.0f) ? 1.0f : scale);
}

void maze_cont_reset(void)
{
  s_cvalid = 0U;
  s_cn = 0U;
  s_cidx = 0U;
  s_cgoal_end = 0U;
  s_cflip = 0U;      /* the tabu point survives: a veto is not a new run */
}

uint16_t maze_cont_path(const psm_point_t **pts)
{
  if (pts != NULL)
  {
    *pts = s_cpath;
  }
  return (s_cvalid != 0U) ? s_cn : 0U;
}

void maze_cont_get_stats(maze_cont_stats_t *out)
{
  if (out != NULL)
  {
    *out = s_cstats;
  }
}

void maze_cont_note_refused(void)
{
  s_cstats.refused++;
}

/* Move the end of a smoothed path so the BODY centre (45 mm ahead of the
 * axle) ends on the goal centre.  The approach direction is taken from the
 * path itself over its last ~150 mm - that is the heading the car will have
 * when it gets there.  Points that would now lie past the new end are
 * dropped.  Returns the new point count (>= 1). */
static uint16_t maze_cont_pull_back(psm_point_t *p, uint16_t n)
{
  float gx;
  float gy;
  float dx = 0.0f;
  float dy = 0.0f;
  float len;
  float tx;
  float ty;
  int32_t k;

  if (n < 2U)
  {
    return n;
  }
  gx = (float)p[n - 1U].x_mm;
  gy = (float)p[n - 1U].y_mm;
  for (k = (int32_t)n - 2; k >= 0; k--)
  {
    dx = gx - (float)p[k].x_mm;
    dy = gy - (float)p[k].y_mm;
    if (((dx * dx) + (dy * dy)) >= (150.0f * 150.0f))
    {
      break;
    }
  }
  len = sqrtf((dx * dx) + (dy * dy));
  if (len <= MAZE_CENTER_FORWARD_MM)
  {
    return n;   /* the whole path is shorter than the offset: leave it */
  }
  dx /= len;
  dy /= len;
  tx = gx - (MAZE_CENTER_FORWARD_MM * dx);
  ty = gy - (MAZE_CENTER_FORWARD_MM * dy);

  /* Drop every point at or beyond the new target along the approach. */
  while (n > 1U)
  {
    float ax = (float)p[n - 2U].x_mm - tx;
    float ay = (float)p[n - 2U].y_mm - ty;

    if (((ax * dx) + (ay * dy)) < -5.0f)
    {
      break;
    }
    n--;
  }
  p[n - 1U].x_mm = (int16_t)lroundf(tx);
  p[n - 1U].y_mm = (int16_t)lroundf(ty);
  return n;
}

const char *maze_why_text(uint8_t why)
{
  switch (why)
  {
    case MAZE_WHY_OK:             return "ok";
    case MAZE_WHY_MAP_EMPTY:      return "map_empty";
    case MAZE_WHY_POSE_INVALID:   return "pose_invalid";
    case MAZE_WHY_START_BLOCKED:  return "start_blocked";
    case MAZE_WHY_SEARCH_NO_PATH: return "search_no_path";
    case MAZE_WHY_PATH_REJECTED:  return "path_rejected";
    case MAZE_WHY_OUTSIDE:        return "outside";
    case MAZE_WHY_GRID_ERROR:     return "grid_error";
    default:                      return "?";
  }
}

/* Planning-grid (100 mm) cell of a pose-frame point: the OGM cell / 2, since
 * the grid starts at the OGM window origin (astar_grid_from_ogm).  -1 = outside. */
static void maze_plan_cell(float x_mm, float y_mm, int16_t *pc, int16_t *pr)
{
  uint16_t c = 0U;
  uint16_t r = 0U;

  if ((ogm_valid() != 0U) && (ogm_world_to_cell(x_mm, y_mm, &c, &r) != 0U))
  {
    *pc = (int16_t)(c / 2U);
    *pr = (int16_t)(r / 2U);
  }
  else
  {
    *pc = -1;
    *pr = -1;
  }
}

/* Every exit of maze_plan_continuous goes through here, so *info is always
 * fully written - no caller can print a value left over from a previous call. */
static maze_cont_result_t maze_cont_out(maze_cont_info_t *info, maze_cont_info_t *inf,
                                        maze_why_t why, maze_cont_result_t res)
{
  inf->why = (uint8_t)why;
  inf->ogm_version = ogm_version();
  if (info != NULL)
  {
    *info = *inf;
  }
  return res;
}

maze_cont_result_t maze_plan_continuous(const pose_t *pose, path_point_t *pts,
                                        uint16_t cap, uint16_t *n,
                                        maze_cont_info_t *info)
{
  maze_cont_info_t inf;
  maze_cell_t cell;
  float            east;
  float            north;
  float            gx = 0.0f;
  float            gy = 0.0f;
  float            px;
  float            py;
  uint32_t         cost_kept = PSM_COST_BLOCKED;
  uint32_t         cost_new = PSM_COST_BLOCKED;
  uint16_t         an = 0U;
  astar_stats_t    ast;
  astar_result_t   ar;
  int              nn = 0;
  uint8_t          new_goal_end = 0U;
  uint8_t          adopt = 0U;

  memset(&inf, 0, sizeof(inf));
  inf.astar = (int32_t)ASTAR_ERR_GRID;
  inf.start_blocked = 255U;
  inf.goal_blocked = 255U;
  inf.start_pc = -1;
  inf.start_pr = -1;
  inf.goal_pc = -1;
  inf.goal_pr = -1;
  if (n != NULL)
  {
    *n = 0U;
  }
  if ((pose == NULL) || (pts == NULL) || (n == NULL) || (cap == 0U) ||
      (s_maze.initialized == 0U))
  {
    return maze_cont_out(info, &inf, MAZE_WHY_GRID_ERROR, MAZE_CONT_ERROR);
  }
  if ((ogm_valid() == 0U))
  {
    return maze_cont_out(info, &inf, MAZE_WHY_MAP_EMPTY, MAZE_CONT_NO_PATH);
  }
  (void)maze_goal_point(&gx, &gy);
  maze_plan_cell(pose->x_mm, pose->y_mm, &inf.start_pc, &inf.start_pr);
  maze_plan_cell(gx, gy, &inf.goal_pc, &inf.goal_pr);

  if (pose->valid == 0U)
  {
    return maze_cont_out(info, &inf, MAZE_WHY_POSE_INVALID, MAZE_CONT_NO_PATH);
  }
  maze_pose_to_map(pose, &east, &north);
  if (maze_cell_of(east, north, &cell) == 0U)
  {
    return maze_cont_out(info, &inf, MAZE_WHY_OUTSIDE, MAZE_CONT_ERROR);
  }
  if (inf.goal_pc < 0)
  {
    return maze_cont_out(info, &inf, MAZE_WHY_OUTSIDE, MAZE_CONT_ERROR);
  }

  /* Arrival is measured at the body centre. */
  if ((cell.col == s_maze.cfg.goal.col) && (cell.row == s_maze.cfg.goal.row) &&
      (maze_at_goal_center(pose) != 0U))
  {
    return maze_cont_out(info, &inf, MAZE_WHY_OK,
                         (maze_stopped(pose) != 0U) ? MAZE_CONT_FINISHED : MAZE_CONT_WAIT);
  }

  if (ogm_version() == 0U)
  {
    return maze_cont_out(info, &inf, MAZE_WHY_MAP_EMPTY, MAZE_CONT_NO_PATH);
  }
  if (astar_grid_from_ogm(&s_cgrid) != 0)
  {
    return maze_cont_out(info, &inf, MAZE_WHY_GRID_ERROR, MAZE_CONT_ERROR);
  }
  if (inf.goal_pc >= 0)
  {
    inf.goal_blocked = astar_grid_blocked(&s_cgrid, (uint16_t)inf.goal_pc, (uint16_t)inf.goal_pr);
  }
  px = pose->x_mm;
  py = pose->y_mm;
  (void)astar_grid_relax_start(&s_cgrid, (int32_t)lroundf(px), (int32_t)lroundf(py));
  if (psm_clear(&s_cgrid, px, py, cosf(pose->heading_deg * (float)MAZE_RAD_PER_DEG),
                sinf(pose->heading_deg * (float)MAZE_RAD_PER_DEG), PSM_START_WALL_MM) == 0U)
  {
    s_cvalid = 0U;
    inf.astar = ASTAR_ERR_BLOCKED;
    inf.start_blocked = 1U;
    return maze_cont_out(info, &inf, MAZE_WHY_START_BLOCKED, MAZE_CONT_NO_PATH);
  }
  inf.start_blocked = 0U;   /* free, possibly after the local release */

  /* Deadlock breaker: stopped at the end of the kept path but NOT at the goal
   * centre (pose noise, a nudge).  Its FINAL point is already "reached", so
   * re-sending it would never move the car; plan a fresh approach instead. */
  if ((s_cvalid != 0U) && (s_cn > 0U) && (maze_stopped(pose) != 0U))
  {
    float ex = (float)s_cpath[s_cn - 1U].x_mm - px;
    float ey = (float)s_cpath[s_cn - 1U].y_mm - py;

    if (((ex * ex) + (ey * ey)) <= (PATH_ARRIVE_MM * PATH_ARRIVE_MM))
    {
      s_cvalid = 0U;
    }
  }

  /* 1. Where is the car on the path it is following, and is that path still
   *    good on today's grid? */
  if (s_cvalid != 0U)
  {
    float d = 0.0f;

    s_cidx = psm_project(s_cpath, s_cn, s_cidx, MAZE_CONT_PROJ_WINDOW, px, py, &d);
    inf.offpath_mm = d;
    if (d > MAZE_CONT_OFFPATH_MM)
    {
      s_cvalid = 0U;
    }
    else
    {
      cost_kept = psm_cost(&s_cgrid, s_cpath, s_cn, s_cidx, px, py);
    }
  }

  /* 2. A fresh plan from where the car is to the goal cell centre. */
  s_cstats.plans++;
  ar = astar_plan(&s_cgrid, (int32_t)lroundf(px), (int32_t)lroundf(py),
                  (int32_t)lroundf(gx), (int32_t)lroundf(gy),
                  s_capts, MAZE_CONT_ASTAR_POINTS, &an, &ast);
  inf.astar = (int32_t)ar;
  inf.expanded = ast.expanded;
  /* A* exempts a blocked start / goal cell; report whether it had to. */
  inf.goal_blocked = ast.goal_unblocked;

  if ((ar == ASTAR_OK) && (an >= 1U))
  {
    psm_stats_t st;

    /* The body-centre pull-back is applied AFTER smoothing (see
     * maze_cont_pull_back).  Applying it to A*'s last raw segment, as the leg
     * mode does, was wrong here: the goal centre (2800,2800) sits on a corner
     * of the 100 mm planning lattice, so that segment is a 50-70 mm stub in an
     * arbitrary direction.  Host sim, 120 mm/s: the car approached heading
     * east, the pull-back went south, the body stopped 47 mm east of the goal
     * centre, and the run deadlocked on an already-reached FINAL point. */
    for (unsigned attempt = 0U; attempt < 2U; attempt++)
    {
      nn = (attempt == 0U)
           ? psm_build(&s_cgrid, s_capts, an, s_ctmp, PSM_MAX_POINTS, &st)
           : psm_build_without_shortcuts(&s_cgrid, s_capts, an, s_ctmp, PSM_MAX_POINTS, &st);
      if (nn < 1 || (attempt == 0U && st.los_points < an && st.corners_sharp != 0U))
      {
        continue;
      }
      nn = (int)maze_cont_pull_back(s_ctmp, (uint16_t)nn);
      cost_new = psm_cost(&s_cgrid, s_ctmp, (uint16_t)nn, 0U, px, py);
      if (cost_new != PSM_COST_BLOCKED)
      {
        inf.arcs = st.arcs;
        new_goal_end = ((ast.truncated == 0U) && (st.truncated == 0U)) ? 1U : 0U;
        break;
      }
      nn = 0;
    }
  }
  inf.cost_kept = cost_kept;
  inf.cost_new = (nn >= 1) ? cost_new : PSM_COST_BLOCKED;

  /* 3. Hysteresis, with the debounce for a blocked kept path and the tabu
   *    penalty for the place an earlier path was blocked (maze.h). */
  if (s_ctabu_left > 0U)
  {
    s_ctabu_left--;
  }
  if (nn >= 1)
  {
    if (s_cvalid == 0U)
    {
      adopt = 1U;
      s_cflip = 0U;
    }
    else if (cost_kept == PSM_COST_BLOCKED)
    {
      float ku = 0.0f;
      float kv = 0.0f;
      float nu = 0.0f;
      float nv = 0.0f;
      uint8_t reverse = 0U;

      if ((maze_path_dir(s_cpath, s_cn, s_cidx, px, py, &ku, &kv) != 0U) &&
          (maze_path_dir(s_ctmp, (uint16_t)nn, 0U, px, py, &nu, &nv) != 0U) &&
          (((ku * nu) + (kv * nv)) < MAZE_CONT_REVERSE_COS))
      {
        reverse = 1U;
      }
      if (reverse == 0U)
      {
        adopt = 1U;      /* same general direction: nothing to debounce */
        s_cflip = 0U;
      }
      else if ((uint8_t)(s_cflip + 1U) >= (uint8_t)MAZE_CONT_FLIP_CONFIRM)
      {
        /* Confirmed U-turn.  Remember where the old path was blocked. */
        adopt = 1U;
        s_cflip = 0U;
        maze_block_point(&s_cgrid, s_cpath, s_cn, s_cidx, px, py, &s_ctabu_x, &s_ctabu_y);
        s_ctabu_left = (uint8_t)MAZE_CONT_TABU_PLANS;
      }
      else
      {
        /* Not yet: stop, keep the blocked path, look again next period.  A
         * one-frame artefact clears itself here instead of costing two
         * 180-degree pivots. */
        s_cflip++;
        s_cstats.holds++;
        inf.hold = s_cflip;
        inf.cost_kept = cost_kept;
        inf.cost_new = cost_new;
        return maze_cont_out(info, &inf, MAZE_WHY_OK, MAZE_CONT_HOLD);
      }
    }
    else
    {
      uint32_t cost_cmp = cost_new;

      s_cflip = 0U;
      if ((s_ctabu_left > 0U) && (maze_path_hits_tabu(s_ctmp, (uint16_t)nn) != 0U))
      {
        cost_cmp = cost_new + (uint32_t)MAZE_CONT_TABU_PENALTY_MM;
        inf.tabu = 1U;
      }
      if (((cost_cmp * 100U) < (cost_kept * (100U - MAZE_CONT_SWITCH_PCT))) &&
          (cost_cmp < cost_kept) && ((cost_kept - cost_cmp) > MAZE_CONT_SWITCH_MM))
      {
        adopt = 1U;
      }
      else
      {
        s_cstats.kept++;
        if ((inf.tabu != 0U) &&
            ((cost_new * 100U) < (cost_kept * (100U - MAZE_CONT_SWITCH_PCT))) &&
            (cost_new < cost_kept) && ((cost_kept - cost_new) > MAZE_CONT_SWITCH_MM))
        {
          s_cstats.tabu_kept++;   /* would have turned back without the tabu */
        }
      }
    }
  }
  else
  {
    s_cflip = 0U;
  }

  if (adopt != 0U)
  {
    memcpy(s_cpath, s_ctmp, (size_t)nn * sizeof(s_cpath[0]));
    s_cn = (uint16_t)nn;
    s_cidx = 0U;
    s_cvalid = 1U;
    s_cgoal_end = new_goal_end;
    inf.changed = 1U;
    s_cstats.switches++;
  }
  else if ((s_cvalid == 0U) || (cost_kept == PSM_COST_BLOCKED))
  {
    /* Nothing usable: no fresh plan, and the kept one is gone or blocked. */
    s_cvalid = 0U;
    s_cstats.no_path++;
    if (ar == ASTAR_NO_PATH)
    {
      return maze_cont_out(info, &inf, MAZE_WHY_SEARCH_NO_PATH, MAZE_CONT_NO_PATH);
    }
    if (ar == ASTAR_OK)
    {
      /* A* answered but the smoothed path came out empty / unusable. */
      return maze_cont_out(info, &inf, MAZE_WHY_PATH_REJECTED, MAZE_CONT_NO_PATH);
    }
    return maze_cont_out(info, &inf,
                         (ar == ASTAR_ERR_OUTSIDE) ? MAZE_WHY_OUTSIDE : MAZE_WHY_GRID_ERROR,
                         MAZE_CONT_ERROR);
  }

  /* 4. The horizon. */
  *n = psm_horizon(s_cpath, s_cn, s_cidx, s_cgoal_end, s_cscale, pts, cap);
  inf.ends_at_goal = s_cgoal_end;
  inf.path_points = s_cn;
  inf.progress = s_cidx;
  inf.remaining_mm = psm_length(s_cpath, s_cn, s_cidx);

  return maze_cont_out(info, &inf, MAZE_WHY_OK, (*n > 0U) ? MAZE_CONT_DRIVE : MAZE_CONT_WAIT);
}

void maze_motion_from_rpm(int16_t rpm_l, int16_t rpm_r,
                         float *v_mm_s, float *w_dps)
{
  static const float circ_mm = BOARD_PI_F * BOARD_WHEEL_DIAMETER_MM;

  if ((v_mm_s == NULL) || (w_dps == NULL))
  {
    return;
  }

  /* mm/s = rpm * circumference / 60.  The guard wants the speed of the AXLE
   * (what pose measures and what the differential drive produces), not the
   * individual wheels. */
  *v_mm_s = (((float)rpm_l + (float)rpm_r) * 0.5f) * circ_mm / 60.0f;
  *w_dps = (((float)rpm_r - (float)rpm_l) * circ_mm / 60.0f)
           / BOARD_TRACK_WIDTH_MM * (float)MAZE_DEG_PER_RAD;
}

int16_t maze_escape_speed_rpm(float cruise_mm_s)
{
  return (int16_t)floorf(0.5f * cruise_mm_s * 60.0f /
                         (BOARD_PI_F * BOARD_WHEEL_DIAMETER_MM));
}

/* Distance to the far intersection of a ray with an axle-frame circle. */
static float escape_ray_circle(float ux, float uy, float center, float radius)
{
  float cross = uy * center;
  float d2 = radius * radius - cross * cross;
  return d2 >= 0.0f ? fmaxf(0.0f, ux * center + sqrtf(d2)) : 0.0f;
}

uint8_t maze_escape_clear(const pose_t *pose, float travel_mm, uint8_t require_exit,
                          const uint16_t *dist, const uint32_t *age, const uint8_t *returns)
{
  if (!pose->valid || !ogm_valid() || !isfinite(pose->x_mm) ||
      !isfinite(pose->y_mm) || !isfinite(pose->heading_deg) || !isfinite(travel_mm))
  {
    return 0U;
  }

  /* Include margin for pose drift, 1-degree bin width and discretisation. */
  const float radius = MAZE_BODY_RADIUS_MM + 10.0f;
  const float offset = MAZE_CENTER_FORWARD_MM;
  const ogm_window_t *win = ogm_get_window();
  float heading = pose->heading_deg * (float)MAZE_RAD_PER_DEG;
  float ux = cosf(heading), uy = sinf(heading);
  float ax = pose->x_mm + offset * ux - win->min_x_mm;
  float ay = pose->y_mm + offset * uy - win->min_y_mm;
  float bx = ax + travel_mm * ux, by = ay + travel_mm * uy;
  float margin = PSM_WALL_MM;
  int c0 = (int)floorf((fminf(ax, bx) - margin) / OGM_RES_MM);
  int c1 = (int)floorf((fmaxf(ax, bx) + margin) / OGM_RES_MM);
  int r0 = (int)floorf((fminf(ay, by) - margin) / OGM_RES_MM);
  int r1 = (int)floorf((fmaxf(ay, by) + margin) / OGM_RES_MM);
  uint8_t moving_away = 0U;

  if (c0 < 0 || r0 < 0 || c1 >= win->cols || r1 >= win->rows)
  {
    return 0U;
  }

  for (int r = r0; r <= r1; ++r)
  {
    const int8_t *cells = ogm_row((uint16_t)r);
    for (int c = c0; c <= c1; ++c)
    {
      if (cells[c] < OGM_OCC_LOGODDS) { continue; }
      float min_x = (float)(c * OGM_RES_MM), min_y = (float)(r * OGM_RES_MM);
      float max_x = min_x + OGM_RES_MM, max_y = min_y + OGM_RES_MM;
      float dx = ax - fminf(fmaxf(ax, min_x), max_x);
      float dy = ay - fminf(fmaxf(ay, min_y), max_y);
      float start_d2 = dx * dx + dy * dy;
      if (start_d2 < radius * radius) { return 0U; }
      if (start_d2 < margin * margin)
      {
        /* Distance to a rectangle is convex along a line. A positive
         * derivative at the start means it increases along this action. */
        if ((dx * ux + dy * uy) * travel_mm <= 0.0f) { return 0U; }
        moving_away = 1U;
      }
      else
      {
        /* With 5 mm samples, add half a step to cover the gaps. */
        unsigned steps = 1U + (unsigned)(fabsf(travel_mm) / 5.0f);
        for (unsigned i = 0; i <= steps; ++i)
        {
          float x = ax + (bx - ax) * (float)i / (float)steps;
          float y = ay + (by - ay) * (float)i / (float)steps;
          dx = x - fminf(fmaxf(x, min_x), max_x);
          dy = y - fminf(fmaxf(y, min_y), max_y);
          if (dx * dx + dy * dy < (radius + 2.5f) * (radius + 2.5f)) { return 0U; }
        }
      }

      dx = bx - fminf(fmaxf(bx, min_x), max_x);
      dy = by - fminf(fmaxf(by, min_y), max_y);
      if (require_exit && dx * dx + dy * dy < margin * margin) { return 0U; }
    }
  }
  if (require_exit && !moving_away) { return 0U; }

  /* Swept circle in the LiDAR frame: two end circles joined by a rectangle.
   * Any bearing newly entered by the footprint must have a fresh return
   * beyond the entire sweep. A missing return provides no clearance. */
  float lo = fminf(offset, offset + travel_mm);
  float hi = fmaxf(offset, offset + travel_mm);
  for (unsigned bin = 0; bin < LIDAR_GUARD_BINS; ++bin)
  {
    float a = (float)bin * (float)MAZE_RAD_PER_DEG;
    float cx = cosf(a), cy = sinf(a);
    float initial = escape_ray_circle(cx, cy, offset, radius);
    float end = fmaxf(initial, escape_ray_circle(cx, cy, offset + travel_mm, radius));
    if (fabsf(cy) > 0.0001f)
    {
      float side = radius / fabsf(cy);
      if (side * cx >= lo && side * cx <= hi) { end = fmaxf(end, side); }
    }
    uint8_t fresh = returns[bin] && dist[bin] >= 50U && age[bin] <= MAZE_SCAN_MAX_AGE_MS;
    /* The rolling scan predates the current axle frame. Reserve travel
     * during that age, including a DMA block of timestamp granularity. */
    float age_margin = fresh ? fabsf(pose->v_mm_s) * (float)(age[bin] + 25U) / 1000.0f : 0.0f;
    if ((fresh && (float)dist[bin] <= end + age_margin) || (!fresh && end > initial + 0.1f))
    {
      return 0U;
    }
  }
  return 1U;
}

void maze_guard_arm(uint8_t on)
{
  s_guard_armed = (on != 0U) ? 1U : 0U;
  s_guard_prev = (int32_t)LIDAR_GUARD_ALLOW;   /* a new run captures its first veto */
}

uint8_t maze_guard_armed(void)
{
  return (s_guard_armed != 0U) ? 1U : 0U;
}

/* ---- field-log diagnostics (2026-12-08) ------------------------------------ */
static uint16_t maze_side_min(const uint16_t *dist_mm, const uint32_t *age_ms,
                              const uint8_t *has_return, int32_t centre_deg,
                              int32_t half_deg)
{
  int32_t a;
  uint16_t best = 0U;

  for (a = centre_deg - half_deg; a <= centre_deg + half_deg; a++)
  {
    /* guard bin (CCW, 0 = forward) -> sensor bin: the same mirror as below */
    uint32_t gun = (uint32_t)(((a % 360) + 360) % 360);
    uint32_t i = (MAZE_LIDAR_CW != 0) ? ((LIDAR_GUARD_BINS - gun) % LIDAR_GUARD_BINS) : gun;

    if ((has_return[i] != 0U) && (dist_mm[i] != 0U) &&
        ((float)dist_mm[i] >= MAZE_SELF_RANGE_MM) &&
        (age_ms[i] <= (uint32_t)MAZE_GUARD_SCAN_AGE_MS) &&
        ((best == 0U) || (dist_mm[i] < best)))
    {
      best = dist_mm[i];
    }
  }
  return best;
}

void maze_side_ranges(const uint16_t *dist_mm, const uint32_t *age_ms,
                      const uint8_t *has_return, maze_sides_t *out)
{
  if (out == NULL)
  {
    return;
  }
  out->left_mm = 0U;
  out->right_mm = 0U;
  out->front_mm = 0U;
  if ((dist_mm == NULL) || (age_ms == NULL) || (has_return == NULL))
  {
    return;
  }
  out->left_mm = maze_side_min(dist_mm, age_ms, has_return, 90, MAZE_SIDE_HALF_DEG);
  out->right_mm = maze_side_min(dist_mm, age_ms, has_return, -90, MAZE_SIDE_HALF_DEG);
  out->front_mm = maze_side_min(dist_mm, age_ms, has_return, 0, MAZE_FRONT_HALF_DEG);
}

/* Which bin made lidar_guard_evaluate() return `want`?  The component tests
 * every bin on its own (a HIT inside the envelope is OBSTACLE whatever the
 * other bins hold), so the property "this subset still gives `want`" splits
 * cleanly: keep one half of the bins, neutralise the rest (CLEAR at the
 * assumed free range, fresh), re-evaluate, recurse into the half that still
 * reproduces it.  ~9 calls, only on a capture.  Returns the guard bin or -1. */
static int32_t maze_guard_find_bin(int32_t want, const lidar_guard_motion_t *m)
{
  uint32_t lo = 0U;
  uint32_t hi = LIDAR_GUARD_BINS;
  uint32_t i;

  if (want == (int32_t)LIDAR_GUARD_STOP_STALE)
  {
    int32_t  oldest = -1;
    uint32_t age = 0U;

    for (i = 0U; i < LIDAR_GUARD_BINS; i++)
    {
      if ((s_guard_scan.age_ms[i] > s_guard_cfg.max_age_ms) &&
          (s_guard_scan.age_ms[i] >= age))
      {
        age = s_guard_scan.age_ms[i];
        oldest = (int32_t)i;
      }
    }
    return oldest;
  }
  if ((want != (int32_t)LIDAR_GUARD_STOP_OBSTACLE) &&
      (want != (int32_t)LIDAR_GUARD_STOP_COVERAGE))
  {
    return -1;   /* ERR_ARGUMENT: the motion, not a bin */
  }
  while ((hi - lo) > 1U)
  {
    uint32_t mid = lo + ((hi - lo) / 2U);

    for (i = 0U; i < LIDAR_GUARD_BINS; i++)
    {
      if ((i >= lo) && (i < mid))
      {
        s_guard_probe.state[i] = s_guard_scan.state[i];
        s_guard_probe.range_mm[i] = s_guard_scan.range_mm[i];
        s_guard_probe.age_ms[i] = s_guard_scan.age_ms[i];
      }
      else
      {
        s_guard_probe.state[i] = (uint8_t)LIDAR_GUARD_CLEAR;
        s_guard_probe.range_mm[i] = MAZE_NORETURN_FREE_MM;
        s_guard_probe.age_ms[i] = 0U;
      }
    }
    if ((int32_t)lidar_guard_evaluate(&s_guard_cfg, &s_guard_probe, m) == want)
    {
      hi = mid;
    }
    else
    {
      lo = mid;
    }
  }
  return (int32_t)lo;
}

static void maze_guard_capture(int32_t result, const lidar_guard_motion_t *m,
                               const uint16_t *dist_mm, const uint32_t *age_ms,
                               const uint8_t *has_return, uint32_t now_ms)
{
  maze_guard_diag_t d;
  int32_t bin = maze_guard_find_bin(result, m);

  (void)memset(&d, 0, sizeof(d));
  d.t_ms = now_ms;
  d.result = result;
  d.beam_deg = -999;
  if (bin >= 0)
  {
    d.beam_deg = (int16_t)((bin > 180) ? (bin - 360) : bin);
    d.beam_mm = (uint16_t)((s_guard_scan.range_mm[bin] > 65535.0f) ? 65535.0f
                                                                     : s_guard_scan.range_mm[bin]);
    d.beam_age_ms = s_guard_scan.age_ms[bin];
  }
  d.req_v_mm_s = m->requested_linear_mm_s;
  d.req_w_dps = m->requested_angular_deg_s;
  d.meas_v_mm_s = m->measured_linear_mm_s;
  d.meas_w_dps = m->measured_angular_deg_s;
  maze_side_ranges(dist_mm, age_ms, has_return, &d.sides);
  d.seq = s_guard_diag_seq + 1U;
  /* Double buffer: the reader (PID task, higher priority) can preempt this
   * task but never the reverse, so writing the buffer it is NOT reading and
   * then flipping seq gives it a consistent copy without a lock. */
  s_guard_diag[d.seq & 1U] = d;
  s_guard_diag_seq = d.seq;      /* published last */
}

void maze_guard_diag(maze_guard_diag_t *out)
{
  uint32_t seq;

  if (out == NULL)
  {
    return;
  }
  seq = s_guard_diag_seq;
  *out = s_guard_diag[seq & 1U];
  out->seq = seq;
}

int32_t maze_guard_evaluate(const pose_t *pose, float req_v_mm_s,
                           float req_w_dps, const uint16_t *dist_mm,
                           const uint32_t *age_ms, const uint8_t *has_return,
                           uint32_t now_ms)
{
  lidar_guard_motion_t motion;
  uint32_t i;
  uint32_t no_return = 0U;
  int32_t result;

  if ((pose == NULL) || (dist_mm == NULL) || (age_ms == NULL) ||
      (has_return == NULL))
  {
    return (int32_t)LIDAR_GUARD_ERR_ARGUMENT;
  }

  if (s_guard_cfg_ready == 0U)
  {
    lidar_guard_default_config(&s_guard_cfg);
    /* Replace every CONFIRMED value, keep the module's engineering PLACEHOLDERS
     * (clearance, range error, reaction, brake rates) - see maze.h. */
    s_guard_cfg.body_radius_mm = MAZE_BODY_RADIUS_MM;
    s_guard_cfg.center_forward_mm = MAZE_CENTER_FORWARD_MM;
    s_guard_cfg.max_age_ms = MAZE_SCAN_MAX_AGE_MS;
    /* Margins, delay and braking: maze.h MAZE_GUARD_* (sweep and reasoning
     * there).  This has NO effect while the field runs on the 'u' bypass. */
    s_guard_cfg.clearance_mm = MAZE_GUARD_CLEARANCE_MM;
    s_guard_cfg.range_error_mm = MAZE_GUARD_RANGE_ERR_MM;
    s_guard_cfg.reaction_ms = MAZE_GUARD_REACTION_MS;
    s_guard_cfg.brake_mm_s2 = MAZE_GUARD_BRAKE_MM_S2;
    s_guard_cfg.brake_deg_s2 = MAZE_GUARD_BRAKE_DEG_S2;
    s_guard_cfg.max_age_ms = MAZE_GUARD_SCAN_AGE_MS;
    /* The module's own speed bounds (1000 mm/s, 360 deg/s) are left alone: they
     * are sanity limits, not tuning, and narrowing them to the controller's
     * clamps would turn a noisy pose reading into a spurious ERR_ARGUMENT veto
     * that ends the run for the wrong reason. */
    s_guard_cfg_ready = 1U;
  }

  /* 鎶?360 鏍奸浄杈惧浘缈昏瘧鎴?guard 鐨勮緭鍏ワ紝涓ゅ"棰勫鐞?蹇呴』鍜岃娴嬩繚鎸佸悓涓€濂楄鍒欙細
   *   (a) 椤烘椂閽?>閫嗘椂閽堥暅鍍忥細RPLidar 鐨勮搴︽槸椤烘椂閽堝澶х殑锛?
   *       guard 鐨?0 鍙?bin 鏄鍓嶆柟銆侀€嗘椂閽堝澶э紝鎵€浠?bin 瑕佹槧灏勬垚 (360-i)%360锛?
   *   (b) 鑷溅鍥炴尝杩囨护锛氳窛绂?< 150 mm 鐨勫洖娉㈡潵鑷溅浣撴湰韬紝鎸?鏃犲洖娉?澶勭悊锛?
   *       鍚﹀垯 guard 浼氬湪姣忎釜鏂瑰悜閮界湅鍒伴殰纰嶇墿銆佸姝ラ毦琛屻€?*/
  for (i = 0U; i < LIDAR_GUARD_BINS; i++)
  {
    /* i is the SENSOR's bin (its angle grows clockwise on the RPLidar);
     * `gun` is the guard's bin (counter-clockwise).  Mirroring here is the
     * one-line fix if a left-hand obstacle is reported as a right-hand one. */
    uint32_t gun = (MAZE_LIDAR_CW != 0) ? ((LIDAR_GUARD_BINS - i) % LIDAR_GUARD_BINS) : i;

    if ((has_return[i] != 0U) && (dist_mm[i] != 0U) &&
        ((float)dist_mm[i] >= MAZE_SELF_RANGE_MM))
    {
      s_guard_scan.state[gun] = (uint8_t)LIDAR_GUARD_HIT;
      s_guard_scan.range_mm[gun] = (float)dist_mm[i];
    }
    else
    {
      /* No echo, OR an echo from inside the shell the robot already occupies.
       *
       * WHY THE SECOND CASE IS GROUPED WITH "NO ECHO" (2026-11-28)
       * ---------------------------------------------------------
       * The sensor sits inside the chassis and sees its own bracket, screws and
       * ribbon cable at 81-94 mm.  Those returns are closer than
       * MAZE_BODY_RADIUS_MM (100), i.e. they come from inside the volume the
       * robot already fills, so they carry nothing a collision gate can act on:
       * by the time something external is that close, contact has happened.
       * Feeding them as HIT made the guard veto EVERY motion in EVERY
       * direction, and the car could not drive at all.
       *
       * They are therefore handled exactly like a no-return bin - CLEAR with
       * the assumed free range of maze.h section 3a - so the component keeps
       * its normal behaviour for everything the robot can actually hit.  This
       * is scan pre-processing (brief section 5a) in the ADAPTER; do not "fix"
       * it by widening body_radius and do not edit lidar_guard. */
      s_guard_scan.state[gun] = (uint8_t)LIDAR_GUARD_CLEAR;
      s_guard_scan.range_mm[gun] = MAZE_NORETURN_FREE_MM;
      no_return++;
    }
    s_guard_scan.age_ms[gun] = age_ms[i];
  }

  motion.measured_linear_mm_s = pose->v_mm_s;
  motion.measured_angular_deg_s = pose->w_dps;
  motion.requested_linear_mm_s = req_v_mm_s;
  motion.requested_angular_deg_s = req_w_dps;

  result = (int32_t)lidar_guard_evaluate(&s_guard_cfg, &s_guard_scan, &motion);

  /* First veto of an episode, or the reason changed: record why, BEFORE the
   * verdict is published, so the PID task that acts on it finds the matching
   * snapshot.  Repeats of the same verdict every ~22 ms are not re-captured. */
  if ((result != (int32_t)LIDAR_GUARD_ALLOW) && (result != s_guard_prev))
  {
    maze_guard_capture(result, &motion, dist_mm, age_ms, has_return, now_ms);
  }
  s_guard_prev = result;

  s_stats.guard_checks++;
  if (result != (int32_t)LIDAR_GUARD_ALLOW)
  {
    s_stats.guard_stops++;
  }
  s_stats.no_return_bins = no_return;
  s_stats.guard_result = result;

  /* Publish value first, timestamp second: a reader that sees a new timestamp
   * sees the matching value. */
  s_guard_value = (uint32_t)result;
  s_guard_stamp_ms = now_ms;   /* 0 means "never" - do not publish a zero tick */

  return result;
}

int32_t maze_guard_last(uint32_t now_ms, uint32_t *age_ms)
{
  uint32_t stamp_a = s_guard_stamp_ms;
  int32_t  value = (int32_t)s_guard_value;
  uint32_t stamp_b = s_guard_stamp_ms;

  if (stamp_a != stamp_b)
  {
    /* The writer got a word in between; take the pair that matches. */
    stamp_a = stamp_b;
    value = (int32_t)s_guard_value;
  }

  if (age_ms != NULL)
  {
    *age_ms = (stamp_a == 0U) ? 0xFFFFFFFFU : (now_ms - stamp_a);
  }
  return value;
}

void maze_note_blocked(void)
{
  s_stats.blocked++;
}

void maze_note_guard_us(uint32_t us)
{
  if (us > s_stats.guard_us_max)
  {
    s_stats.guard_us_max = us;
  }
}

void maze_get_stats(maze_stats_t *out)
{
  if (out == NULL)
  {
    return;
  }
  memcpy(out, &s_stats, sizeof(*out));
  out->state = (uint8_t)s_maze.state;
  out->goal_col = (uint8_t)s_maze.cfg.goal.col;
  out->goal_row = (uint8_t)s_maze.cfg.goal.row;
}

