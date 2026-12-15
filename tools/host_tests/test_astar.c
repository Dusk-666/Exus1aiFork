/* Host-side unit test for astar.c - A* on the 10 cm planning grid.
 *
 * WHAT IS CHECKED
 *   - the grid API (bounds, bitmaps, out-of-range);
 *   - straight and L-shaped paths: point count, exact ends, axis-aligned
 *     segments, path length;
 *   - a wall with a gap: the path detours, every sampled point is in a free
 *     cell, and the detour is longer than the straight line;
 *   - no path, outside the grid, null arguments, truncation to max_points;
 *   - the unknown-cell cost: a longer known-free route beats a shorter unknown
 *     one, and unknown_cells reports what was traversed;
 *   - 30 random 40x40 grids against an independent Dijkstra written in this
 *     file: same reachability and the same optimal cost;
 *   - astar_grid_from_ogm(): 2x2 pooling, 150 mm inflation, free interior;
 *     an empty OGM still plans (optimistic exploration);
 *   - the text helper.
 *
 * WHAT IS NOT CHECKED: the time on the F446 (needs the board; the plan gives it
 * a 20 ms budget for a 40x40 grid) and how a real noisy OGM inflates.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "astar.h"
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

#define SIDE 40
#define CELL ASTAR_PLAN_MM

static astar_grid_t grid;
static astar_point_t pts[64];
static uint16_t npts;
static astar_stats_t st;

static void grid_free(uint16_t cols, uint16_t rows)
{
  check(astar_grid_init(&grid, 0, 0, cols, rows) == 0, "grid init");
}

/* -------------------------------------------------------------------------- */
/* helpers                                                                    */
/* -------------------------------------------------------------------------- */
static void grid_block_rect(uint16_t c0, uint16_t r0, uint16_t c1, uint16_t r1)
{
  uint16_t c;
  uint16_t r;

  for (r = r0; r <= r1; r++)
  {
    for (c = c0; c <= c1; c++)
    {
      (void)astar_grid_set(&grid, c, r, 1U, 0U);
    }
  }
}

static int cell_of(int32_t mm, int32_t min_mm)
{
  return (int)((mm - min_mm) / CELL);
}

/* Walk every 10 mm of the emitted polyline and require the cell to be free.
 * The start cell is exempt: the planner is allowed to leave a cell that the
 * inflation ring covers (astar_stats_t.start_unblocked). */
static int polyline_is_free(int exempt_start)
{
  uint16_t i;

  for (i = 0U; (i + 1U) < npts; i++)
  {
    int32_t x0 = pts[i].x_mm;
    int32_t y0 = pts[i].y_mm;
    int32_t x1 = pts[i + 1U].x_mm;
    int32_t y1 = pts[i + 1U].y_mm;
    int32_t dx = x1 - x0;
    int32_t dy = y1 - y0;
    int32_t steps = ((dx < 0) ? -dx : dx);
    int32_t s;

    if (((dy < 0) ? -dy : dy) > steps)
    {
      steps = (dy < 0) ? -dy : dy;
    }
    steps /= 10;
    if (steps < 1)
    {
      steps = 1;
    }
    for (s = 0; s <= steps; s++)
    {
      int32_t x = x0 + (dx * s) / steps;
      int32_t y = y0 + (dy * s) / steps;
      uint16_t c = (uint16_t)cell_of(x, grid.min_x_mm);
      uint16_t r = (uint16_t)cell_of(y, grid.min_y_mm);

      if ((exempt_start != 0) && (i == 0U) && (s == 0))
      {
        continue;
      }
      if (astar_grid_blocked(&grid, c, r) != 0U)
      {
        return 0;
      }
    }
  }
  return 1;
}

/* Cost of the polyline under the same model A* uses: every CELL ENTERED costs
 * 1 (free) or 3 (unknown); the start cell itself is free. */
static int polyline_cost(void)
{
  uint16_t i;
  int cost = 0;
  int last_c = cell_of(pts[0].x_mm, grid.min_x_mm);
  int last_r = cell_of(pts[0].y_mm, grid.min_y_mm);

  for (i = 0U; (i + 1U) < npts; i++)
  {
    int32_t x0 = pts[i].x_mm;
    int32_t y0 = pts[i].y_mm;
    int32_t x1 = pts[i + 1U].x_mm;
    int32_t y1 = pts[i + 1U].y_mm;
    int32_t dx = x1 - x0;
    int32_t dy = y1 - y0;
    int32_t steps = ((dx < 0) ? -dx : dx);
    int32_t s;

    if (((dy < 0) ? -dy : dy) > steps)
    {
      steps = (dy < 0) ? -dy : dy;
    }
    steps /= 10;
    if (steps < 1)
    {
      steps = 1;
    }
    for (s = 0; s <= steps; s++)
    {
      int32_t x = x0 + (dx * s) / steps;
      int32_t y = y0 + (dy * s) / steps;
      int c = cell_of(x, grid.min_x_mm);
      int r = cell_of(y, grid.min_y_mm);

      if ((c != last_c) || (r != last_r))
      {
        cost += (astar_grid_unknown(&grid, (uint16_t)c, (uint16_t)r) != 0U) ?
                (int)ASTAR_COST_UNKNOWN : (int)ASTAR_COST_FREE;
        last_c = c;
        last_r = r;
      }
    }
  }
  return cost;
}

/* -------------------------------------------------------------------------- */
/* grid API                                                                   */
/* -------------------------------------------------------------------------- */
static void test_grid_api(void)
{
  astar_grid_t g;

  check(astar_grid_init(NULL, 0, 0, 5, 5) == ASTAR_ERR_ARGUMENT, "NULL grid rejected");
  check(astar_grid_init(&g, 0, 0, 0, 5) == ASTAR_ERR_GRID, "0 columns rejected");
  check(astar_grid_init(&g, 0, 0, 5, 41) == ASTAR_ERR_GRID, "41 rows rejected");
  check(astar_grid_init(&g, 100, 200, 5, 5) == 0, "5x5 grid accepted");
  check((g.min_x_mm == 100) && (g.min_y_mm == 200), "grid origin stored");
  check(astar_grid_blocked(&g, 0, 0) == 0U, "a fresh grid is free");
  check(astar_grid_unknown(&g, 0, 0) == 0U, "a fresh grid is known");
  check(astar_grid_set(&g, 2, 3, 1U, 1U) == 0, "set inside accepted");
  check(astar_grid_blocked(&g, 2, 3) == 1U, "set blocked is readable");
  check(astar_grid_unknown(&g, 2, 3) == 1U, "set unknown is readable");
  check(astar_grid_set(&g, 2, 3, 0U, 0U) == 0, "clear inside accepted");
  check((astar_grid_blocked(&g, 2, 3) == 0U) && (astar_grid_unknown(&g, 2, 3) == 0U),
        "clearing both flags works");
  check(astar_grid_set(&g, 5, 0, 1U, 0U) == -1, "set outside rejected");
  check(astar_grid_blocked(&g, 5, 0) == 1U, "outside reads as blocked (fail safe)");
  check(strcmp(astar_result_text(ASTAR_NO_PATH), "NO_PATH") == 0, "result text");
}

/* -------------------------------------------------------------------------- */
/* geometry                                                                   */
/* -------------------------------------------------------------------------- */
static void test_straight(void)
{
  grid_free(SIDE, SIDE);
  check(astar_plan(&grid, 500, 500, 2500, 500, pts, 64, &npts, &st) == ASTAR_OK,
        "straight plan returns OK");
  check(npts == 2U, "a straight path is two points");
  check((pts[0].x_mm == 500) && (pts[0].y_mm == 500), "first point is the exact start");
  check((pts[1].x_mm == 2500) && (pts[1].y_mm == 500), "last point is the exact goal");
  check(st.path_cells == 21U, "20 steps -> 21 cells");
  check((st.path_len_mm >= 1999U) && (st.path_len_mm <= 2001U),
        "length is the 2000 mm polyline");
  check(st.expanded <= 30U, "straight line expands about 21 nodes");
  check(st.unknown_cells == 0U, "a free grid has no unknown cells");
  check(st.truncated == 0U, "nothing truncated");
}

static void test_l_shape(void)
{
  grid_free(SIDE, SIDE);
  check(astar_plan(&grid, 500, 500, 1500, 1500, pts, 64, &npts, &st) == ASTAR_OK,
        "L-shaped plan returns OK");
  check(npts == 3U, "one corner -> three points");
  check((pts[0].x_mm == 500) && (pts[0].y_mm == 500), "L start is exact");
  check((pts[2].x_mm == 1500) && (pts[2].y_mm == 1500), "L goal is exact");
  /* The middle point is a planning cell centre, and the exact start/goal sit up
   * to half a cell off the lattice, so the corner is within 50 mm of being
   * axis-aligned with both ends rather than exactly on the line. */
  check(((pts[1].x_mm - pts[0].x_mm <= 50) && (pts[1].x_mm - pts[0].x_mm >= -50)) ||
        ((pts[1].y_mm - pts[0].y_mm <= 50) && (pts[1].y_mm - pts[0].y_mm >= -50)),
        "the corner is within half a cell of axis-aligned");
  check(polyline_is_free(0) == 1, "every sampled point of the L is free");
  check((st.path_len_mm >= 1995U) && (st.path_len_mm <= 2010U),
        "the L is about 2000 mm long");
}

static void test_wall_gap(void)
{
  grid_free(SIDE, SIDE);
  /* Wall at column 15 (x 1500..1600), rows 0..25, gap rows 26..39. */
  grid_block_rect(15, 0, 15, 25);

  check(astar_plan(&grid, 500, 500, 2500, 500, pts, 64, &npts, &st) == ASTAR_OK,
        "a wall with a gap is solved");
  check(st.path_len_mm > 2000U, "the detour is longer than the straight line");
  check(npts >= 4U, "the detour needs at least four points");
  check(polyline_is_free(0) == 1, "the detour never enters a blocked cell");
  {
    uint16_t i;
    int went_through_gap = 0;

    for (i = 0U; i < npts; i++)
    {
      if (pts[i].y_mm >= 2600)
      {
        went_through_gap = 1;
      }
    }
    check(went_through_gap == 1, "the detour goes through the gap at y >= 2600");
  }

  /* Close the gap: no route. */
  grid_block_rect(15, 26, 15, 39);
  check(astar_plan(&grid, 500, 500, 2500, 500, pts, 64, &npts, &st) == ASTAR_NO_PATH,
        "a closed wall has no route");
  check(npts == 0U, "NO_PATH writes no points");
}

static void test_arguments(void)
{
  grid_free(SIDE, SIDE);
  check(astar_plan(&grid, -100, 500, 2500, 500, pts, 64, &npts, &st) == ASTAR_ERR_OUTSIDE,
        "start outside the grid is refused");
  check(astar_plan(&grid, 500, 500, 4500, 500, pts, 64, &npts, &st) == ASTAR_ERR_OUTSIDE,
        "goal outside the grid is refused");
  check(astar_plan(NULL, 500, 500, 2500, 500, pts, 64, &npts, &st) == ASTAR_ERR_ARGUMENT,
        "NULL grid is refused");
  check(astar_plan(&grid, 500, 500, 2500, 500, NULL, 64, &npts, &st) == ASTAR_ERR_ARGUMENT,
        "NULL out is refused");
  check(astar_plan(&grid, 500, 500, 2500, 500, pts, 0U, &npts, &st) == ASTAR_ERR_ARGUMENT,
        "max_points 0 is refused");
  check(astar_grid_init(&grid, 0, 0, 40, 40) == 0, "re-init after a refusal");
}

static void test_truncation(void)
{
  grid_free(SIDE, SIDE);
  /* A wall across the straight line with the only gap at the top: the path
   * needs start -> up -> across -> down -> goal, i.e. four turn points. */
  grid_block_rect(15, 0, 15, 25);
  check(astar_plan(&grid, 500, 500, 2500, 500, pts, 3U, &npts, &st) == ASTAR_OK,
        "a truncated path is still OK");
  check(npts == 3U, "exactly max_points are written");
  check(st.truncated == 1U, "truncation is reported");
}

/* -------------------------------------------------------------------------- */
/* unknown-cell cost                                                          */
/* -------------------------------------------------------------------------- */
static void test_unknown_cost(void)
{
  uint16_t c;

  grid_free(30, 10);
  /* Direct corridor along row 5 (y 500..600) is unknown for columns 5..24. */
  for (c = 5U; c <= 24U; c++)
  {
    (void)astar_grid_set(&grid, c, 5U, 0U, 1U);
  }

  check(astar_plan(&grid, 300, 550, 2700, 550, pts, 64, &npts, &st) == ASTAR_OK,
        "plan with unknown cells");
  check(st.unknown_cells == 0U, "a known-free detour beats a shorter unknown route");
  check(st.path_len_mm > 2400U, "the known route is longer");

  /* Clear the unknown flag: the straight line is now the cheap one. */
  grid_free(30, 10);
  check(astar_plan(&grid, 300, 550, 2700, 550, pts, 64, &npts, &st) == ASTAR_OK,
        "straight plan on a free grid");
  check(npts == 2U, "the straight line is two points");

  grid_free(30, 10);
  for (c = 5U; c <= 24U; c++)
  {
    (void)astar_grid_set(&grid, c, 5U, 0U, 1U);
  }
  /* Make the direct corridor the ONLY route: a wall above and below. */
  grid_block_rect(0, 0, 29, 4);
  grid_block_rect(0, 6, 29, 9);
  check(astar_plan(&grid, 300, 550, 2700, 550, pts, 64, &npts, &st) == ASTAR_OK,
        "the unknown corridor is still traversable");
  check(st.unknown_cells > 0U, "unknown cells are reported when they are used");
}

/* -------------------------------------------------------------------------- */
/* random grids vs an independent Dijkstra                                    */
/* -------------------------------------------------------------------------- */
#define MAXN (ASTAR_MAX_SIDE * ASTAR_MAX_SIDE)

static uint32_t rng_state = 0x12345678U;

static uint32_t rng_next(void)
{
  rng_state = (rng_state * 1664525U) + 1013904223U;
  return rng_state;
}

/* Dijkstra with the same 1/3 costs.  Returns INT_MAX when unreachable. */
static int reference_cost(const astar_grid_t *g, uint16_t sc, uint16_t sr,
                          uint16_t gc, uint16_t gr)
{
  static int dist[MAXN];
  static uint8_t done[MAXN];
  int cells = (int)(g->cols * g->rows);
  int i;
  int start = (int)(sr * g->cols + sc);
  int goal = (int)(gr * g->cols + gc);

  for (i = 0; i < cells; i++)
  {
    dist[i] = 0x3FFFFFFF;
    done[i] = 0U;
  }
  dist[start] = 0;

  for (;;)
  {
    int best = -1;
    int best_d = 0x3FFFFFFF;

    for (i = 0; i < cells; i++)
    {
      if ((done[i] == 0U) && (dist[i] < best_d))
      {
        best_d = dist[i];
        best = i;
      }
    }
    if (best < 0)
    {
      break;
    }
    if (best == goal)
    {
      return dist[best];
    }
    done[best] = 1U;
    {
      int c = best % (int)g->cols;
      int r = best / (int)g->cols;
      static const int dx[4] = { 1, 0, -1, 0 };
      static const int dy[4] = { 0, 1, 0, -1 };
      int d;

      for (d = 0; d < 4; d++)
      {
        int nc = c + dx[d];
        int nr = r + dy[d];
        int nb;
        int step;

        if ((nc < 0) || (nr < 0) || (nc >= (int)g->cols) || (nr >= (int)g->rows))
        {
          continue;
        }
        nb = nr * (int)g->cols + nc;
        if ((done[nb] != 0U) || (astar_grid_blocked(g, (uint16_t)nc, (uint16_t)nr) != 0U))
        {
          continue;
        }
        step = (astar_grid_unknown(g, (uint16_t)nc, (uint16_t)nr) != 0U) ?
               (int)ASTAR_COST_UNKNOWN : (int)ASTAR_COST_FREE;
        if (dist[best] + step < dist[nb])
        {
          dist[nb] = dist[best] + step;
        }
      }
    }
  }
  return 0x3FFFFFFF;
}

static void test_wall_cost_bands(void)
{
  static ogm_image_t image;
  image.cfg.window = (ogm_window_t){0, 0, 32, 32};
  image.version = 1U;
  for (uint16_t row = 0U; row < 32U; row++)
  {
    for (uint16_t col = 0U; col < 32U; col++)
    {
      image.cells[row][col] = col == 10U || col == 18U ? 40 : -40;
    }
  }
  ogm_init();
  check(ogm_restore(&image, &image.cfg) != 0U, "wall bands: restore corridor");
  check(astar_grid_from_ogm(&grid) == 0, "wall bands: build grid");
  check(astar_grid_blocked(&grid, 5U, 7U) != 0U, "wall bands: hard inner region");
  check(astar_grid_wall_cost(&grid, 2U, 7U) == 0U &&
        astar_grid_wall_cost(&grid, 3U, 7U) == 12U,
        "wall bands: 250 mm is outside and 150 mm costs 12");
  check(astar_grid_wall_cost(&grid, 6U, 7U) == 24U &&
        astar_grid_wall_cost(&grid, 7U, 7U) == 12U &&
        astar_grid_wall_cost(&grid, 11U, 7U) == 0U &&
        astar_grid_wall_cost(&grid, 0U, 7U) == 0U,
        "wall bands: near-wall, centre and outside costs");
  astar_stats_t stats;
  uint16_t points = 0U;
  astar_point_t path[32];
  check(astar_plan(&grid, 650, 250, 650, 1250, path, 32U, &points, &stats) == ASTAR_OK &&
        points >= 3U && path[1].x_mm == 750,
        "wall bands: plan moves toward the centre of a narrow corridor");
  ogm_init();
}

static void test_random_against_dijkstra(void)
{
  int trial;
  int reachable = 0;
  int agree = 0;

  for (trial = 0; trial < 30; trial++)
  {
    uint16_t c;
    uint16_t r;
    uint16_t sc;
    uint16_t sr;
    uint16_t gc;
    uint16_t gr;
    int ref;

    grid_free(SIDE, SIDE);
    for (r = 0U; r < SIDE; r++)
    {
      for (c = 0U; c < SIDE; c++)
      {
        uint32_t v = rng_next();
        int blocked = ((v % 100U) < 22U) ? 1 : 0;
        int unknown = ((v % 100U) >= 60U) ? 1 : 0;

        (void)astar_grid_set(&grid, c, r, (uint8_t)blocked, (uint8_t)unknown);
      }
    }
    do
    {
      sc = (uint16_t)(rng_next() % SIDE);
      sr = (uint16_t)(rng_next() % SIDE);
    } while (astar_grid_blocked(&grid, sc, sr) != 0U);
    do
    {
      gc = (uint16_t)(rng_next() % SIDE);
      gr = (uint16_t)(rng_next() % SIDE);
    } while (astar_grid_blocked(&grid, gc, gr) != 0U);

    ref = reference_cost(&grid, sc, sr, gc, gr);
    {
      astar_result_t res = astar_plan(&grid,
                                      (int32_t)sc * CELL + 50, (int32_t)sr * CELL + 50,
                                      (int32_t)gc * CELL + 50, (int32_t)gr * CELL + 50,
                                      pts, 64, &npts, &st);

      if (ref >= 0x3FFFFFFF)
      {
        if (res == ASTAR_NO_PATH)
        {
          agree++;
        }
        else
        {
          printf("  trial %d: expected NO_PATH, got %s\n", trial, astar_result_text(res));
        }
      }
      else
      {
        reachable++;
        if (res != ASTAR_OK)
        {
          printf("  trial %d: Dijkstra found %d, A* said %s\n",
                 trial, ref, astar_result_text(res));
        }
        else if (polyline_is_free(0) == 0)
        {
          printf("  trial %d: path enters a blocked cell\n", trial);
        }
        else if (polyline_cost() != ref)
        {
          printf("  trial %d: A* cost %d, Dijkstra %d\n", trial, polyline_cost(), ref);
        }
        else
        {
          agree++;
        }
      }
    }
  }
  printf("random grids: %d/30 reachable, %d/30 agree with Dijkstra\n", reachable, agree);
  check(agree == 30, "30 random grids agree with an independent Dijkstra");
}

/* -------------------------------------------------------------------------- */
/* OGM -> planning grid                                                       */
/* -------------------------------------------------------------------------- */
static void build_box_ogm(void)
{
  ogm_config_t cfg;
  pose_t p;
  uint16_t dist[360];
  uint32_t age[360];
  uint8_t has[360];
  uint16_t b;

  ogm_init();
  cfg.window.min_x_mm = -2000;
  cfg.window.min_y_mm = -2000;
  cfg.window.cols = OGM_MAX_COLS;
  cfg.window.rows = OGM_MAX_ROWS;
  cfg.lidar_cw = 1U;
  (void)ogm_begin(&cfg);
  (void)memset(&p, 0, sizeof(p));
  p.heading_deg = 90.0f;
  p.valid = 1U;
  for (b = 0U; b < 360U; b++)
  {
    float deg = 90.0f - (float)b;
    float rad = deg * 3.14159265f / 180.0f;
    float dx = cosf(rad);
    float dy = sinf(rad);
    float tx = (fabsf(dx) < 1e-6f) ? 1e9f : (1750.0f / fabsf(dx));
    float ty = (fabsf(dy) < 1e-6f) ? 1e9f : (1750.0f / fabsf(dy));
    float mm = (tx < ty) ? tx : ty;

    dist[b] = (uint16_t)(mm + 0.5f);
    age[b] = 0U;
    has[b] = 1U;
  }
  ogm_update(&p, dist, age, has, 0U);
  ogm_update(&p, dist, age, has, 0U);
}

static void test_from_ogm(void)
{
  check(astar_grid_from_ogm(&grid) == ASTAR_ERR_GRID, "no OGM -> ERR_GRID");

  build_box_ogm();
  check(astar_grid_from_ogm(&grid) == 0, "box OGM -> planning grid");
  check((grid.cols == 40U) && (grid.rows == 40U), "80x80 OGM pools to 40x40");
  check((grid.min_x_mm == -2000) && (grid.min_y_mm == -2000), "planning grid keeps the origin");

  /* Centre (0,0) is cell (20,20) and must be free. */
  check(astar_grid_blocked(&grid, 20U, 20U) == 0U, "the centre is not blocked");
  check(astar_grid_unknown(&grid, 20U, 20U) == 0U, "the centre is known free");

  /* The wall at +-1750 is OGM column/row 75, i.e. planning cell 37; the window
   * has 250 mm of margin outside it, so the outermost planning cell (0/39) is
   * 500 mm from the wall and correctly free.  Inflation must block the cells
   * that are 150 mm from the wall. */
  check(astar_grid_blocked(&grid, 37U, 20U) == 1U, "east wall blocks the cell at x~1700");
  check(astar_grid_blocked(&grid, 20U, 37U) == 1U, "north wall blocks the cell at y~1700");
  check(astar_grid_blocked(&grid, 20U, 2U) == 1U, "south wall blocks the cell at y~-1750");
  check(astar_grid_blocked(&grid, 2U, 20U) == 1U, "west wall blocks the cell at x~-1750");
  check(astar_grid_blocked(&grid, 0U, 20U) == 0U, "the 250 mm margin outside the wall is free");

  /* Plan across the room; the path must stay in free cells. */
  check(astar_plan(&grid, 0, 0, 1200, 1200, pts, 64, &npts, &st) == ASTAR_OK,
        "plan across the OGM room");
  check(polyline_is_free(0) == 1, "the OGM path never enters an inflated wall");
  check(st.unknown_cells == 0U, "the box room has no unknown cells on the route");

  /* An empty OGM still plans: unknown is traversable (optimistic exploration). */
  {
    ogm_config_t cfg;
    pose_t p;
    uint16_t dist[360];
    uint32_t age[360];
    uint8_t has[360];

    ogm_init();
    cfg.window.min_x_mm = 0;
    cfg.window.min_y_mm = 0;
    cfg.window.cols = 40U;
    cfg.window.rows = 40U;
    cfg.lidar_cw = 1U;
    (void)ogm_begin(&cfg);
    (void)memset(&p, 0, sizeof(p));
    p.valid = 1U;
    (void)memset(dist, 0, sizeof(dist));
    (void)memset(age, 0xFF, sizeof(age));
    (void)memset(has, 0, sizeof(has));
    (void)ogm_update(&p, dist, age, has, 0U);

    check(astar_grid_from_ogm(&grid) == 0, "empty OGM -> planning grid");
    check((grid.cols == 20U) && (grid.rows == 20U), "40x40 OGM pools to 20x20");
    check(astar_grid_unknown(&grid, 10U, 10U) == 1U, "an empty OGM is all unknown");
    check(astar_plan(&grid, 500, 500, 1500, 1500, pts, 64, &npts, &st) == ASTAR_OK,
          "an empty OGM still yields an optimistic plan");
    check(st.unknown_cells > 0U, "the optimistic path reports unknown cells");
    check(polyline_is_free(0) == 1, "an empty OGM has nothing to collide with");
  }
}

static void test_relax_start(void)
{
  ogm_config_t cfg = {0};
  pose_t p = {0};
  uint16_t dist[360] = {800U};
  uint32_t age[360] = {0};
  uint8_t has[360] = {1U};

  cfg.window.cols = OGM_MAX_COLS;
  cfg.window.rows = OGM_MAX_ROWS;
  p.valid = 1U;
  p.x_mm = 500.0f;
  p.y_mm = 500.0f;

  ogm_init();
  check(ogm_begin(&cfg) == 0, "near-wall test configures OGM");
  ogm_update(&p, dist, age, has, 0U);
  ogm_update(&p, dist, age, has, 0U);
  p.y_mm = 550.0f;
  ogm_update(&p, dist, age, has, 0U);
  ogm_update(&p, dist, age, has, 0U);

  check(astar_grid_from_ogm(&grid) == 0, "near-wall test builds the planning grid");
  /* Inflation is split into a hard inner ring (ASTAR_INFLATE_INNER_CELLS) and a
   * cost band out to ASTAR_INFLATE_OGM_CELLS.  The start here is exactly on the
   * cost band, so it must be traversable but expensive - blocking it was what
   * made a 700 mm corridor look like a no-route. */
  check(astar_grid_blocked(&grid, 11U, 5U) == 0U, "outer inflation costs, it does not block");
  check(astar_grid_wall_cost(&grid, 11U, 5U) != 0U, "the start sits in the inflation cost band");
  check(astar_grid_relax_start(&grid, 1150, 550) != 0U, "a costed start passes the recovery check");
  check(astar_grid_blocked(&grid, 11U, 5U) == 0U, "a costed start needs no relaxation");
  check(astar_grid_blocked(&grid, 12U, 5U) != 0U, "clearance next to the wall is retained");
  check(astar_grid_blocked(&grid, 13U, 5U) != 0U, "occupied wall remains blocked");
  check(astar_grid_relax_start(&grid, 1300, 550) == 0U, "an occupied start cannot pass recovery");
}

/* The ORIGINAL astar_grid_from_ogm (8x8 scan per planning cell through
 * ogm_cell_state), kept here as the reference for the separable version. */
static void ref_grid_from_ogm(astar_grid_t *g)
{
  const ogm_window_t *w = ogm_get_window();
  uint16_t pc = (uint16_t)((w->cols + 1U) / 2U);
  uint16_t pr = (uint16_t)((w->rows + 1U) / 2U);
  uint16_t c;
  uint16_t r;

  if (pc > ASTAR_MAX_SIDE) pc = ASTAR_MAX_SIDE;
  if (pr > ASTAR_MAX_SIDE) pr = ASTAR_MAX_SIDE;
  (void)astar_grid_init(g, w->min_x_mm, w->min_y_mm, pc, pr);
  for (r = 0U; r < pr; r++)
  {
    for (c = 0U; c < pc; c++)
    {
      int32_t oc0 = (int32_t)c * 2;
      int32_t or0 = (int32_t)r * 2;
      int32_t ox;
      int32_t oy;
      uint8_t blocked = 0U;
      uint8_t all_free = 1U;

      for (oy = -(int32_t)ASTAR_INFLATE_OGM_CELLS; oy <= (1 + (int32_t)ASTAR_INFLATE_OGM_CELLS); oy++)
        for (ox = -(int32_t)ASTAR_INFLATE_OGM_CELLS; ox <= (1 + (int32_t)ASTAR_INFLATE_OGM_CELLS); ox++)
        {
          int32_t tc = oc0 + ox;
          int32_t tr = or0 + oy;
          if ((tc < 0) || (tr < 0) || (tc >= (int32_t)w->cols) || (tr >= (int32_t)w->rows)) continue;
          if (ogm_cell_state((uint16_t)tc, (uint16_t)tr) == OGM_OCCUPIED) blocked = 1U;
        }
      if (blocked == 0U)
      {
        for (oy = 0; oy <= 1; oy++)
          for (ox = 0; ox <= 1; ox++)
          {
            int32_t tc = oc0 + ox;
            int32_t tr = or0 + oy;
            if ((tc >= (int32_t)w->cols) || (tr >= (int32_t)w->rows)) { all_free = 0U; continue; }
            if (ogm_cell_state((uint16_t)tc, (uint16_t)tr) != OGM_FREE) all_free = 0U;
          }
      }
      (void)astar_grid_set(g, c, r, blocked, (blocked == 0U && all_free == 0U) ? 1U : 0U);
    }
  }
}

/* Random scans into windows of several (also odd) sizes; the fast builder
 * must agree with the reference on every cell. */
static void test_from_ogm_equivalence(void)
{
  static astar_grid_t ref;
  static const uint16_t sizes[][2] = { {80,80}, {79,63}, {37,80}, {1,1}, {2,3}, {80,1}, {51,52} };
  unsigned s;
  int over_blocked = 0;
  int unknown_diff = 0;
  int cells = 0;
  int blocked_seen = 0;
  uint32_t seed = 12345U;

  for (s = 0U; s < sizeof(sizes) / sizeof(sizes[0]); s++)
  {
    int trial;

    for (trial = 0; trial < 6; trial++)
    {
      ogm_config_t cfg;
      int k;
      uint16_t c;
      uint16_t r;

      ogm_init();
      cfg.window.min_x_mm = -1000;
      cfg.window.min_y_mm = -800;
      cfg.window.cols = sizes[s][0];
      cfg.window.rows = sizes[s][1];
      cfg.lidar_cw = 1U;
      (void)ogm_begin(&cfg);
      for (k = 0; k < 4 + trial; k++)
      {
        pose_t p;
        uint16_t dist[360];
        uint32_t age[360];
        uint8_t has[360];
        uint16_t b;

        (void)memset(&p, 0, sizeof(p));
        p.valid = 1U;
        seed = seed * 1103515245U + 12345U;
        p.x_mm = -1000.0f + (float)((seed >> 8) % 4000U);
        seed = seed * 1103515245U + 12345U;
        p.y_mm = -800.0f + (float)((seed >> 8) % 4000U);
        p.heading_deg = (float)((seed >> 4) % 360U);
        for (b = 0U; b < 360U; b++)
        {
          seed = seed * 1103515245U + 12345U;
          dist[b] = (uint16_t)(200U + ((seed >> 8) % 2500U));
          age[b] = 0U;
          has[b] = (((seed >> 20) % 7U) != 0U) ? 1U : 0U;
        }
        (void)ogm_update(&p, dist, age, has, 0U);
      }
      check(astar_grid_from_ogm(&grid) == 0, "equivalence: fast builder runs");
      ref_grid_from_ogm(&ref);
      if ((grid.cols != ref.cols) || (grid.rows != ref.rows))
      {
        over_blocked++;
        continue;
      }
      for (r = 0U; r < ref.rows; r++)
        for (c = 0U; c < ref.cols; c++)
        {
          uint8_t nb = astar_grid_blocked(&grid, c, r);
          uint8_t rb = astar_grid_blocked(&ref, c, r);

          cells++;
          if (rb != 0U) blocked_seen++;
          /* The cost field is deliberately LESS blocking than the original
           * 150 mm hard-inflation scan (that is the whole point of f6be701), so
           * the invariant is one-way: never block a cell the reference frees. */
          if ((nb != 0U) && (rb == 0U)) over_blocked++;
          /* Outside the reference's blocked set the free/unknown split must
           * still agree exactly. */
          if ((nb == 0U) && (rb == 0U) &&
              (astar_grid_unknown(&grid, c, r) != astar_grid_unknown(&ref, c, r))) unknown_diff++;
        }
    }
  }
  printf("from_ogm equivalence: %d cells compared, %d blocked, "
         "%d over-blocked, %d unknown diffs\n",
         cells, blocked_seen, over_blocked, unknown_diff);
  check(blocked_seen > 0, "equivalence: the random maps do block cells");
  check(over_blocked == 0,
        "equivalence: cost-field inflation never blocks a cell the 8x8 scan frees");
  check(unknown_diff == 0,
        "equivalence: free/unknown split matches the 8x8 scan outside inflation");
}

/* -------------------------------------------------------------------------- */
int main(void)
{
  test_grid_api();
  test_straight();
  test_l_shape();
  test_wall_gap();
  test_arguments();
  test_truncation();
  test_unknown_cost();
  test_wall_cost_bands();
  test_random_against_dijkstra();
  test_from_ogm();
  test_relax_start();
  test_from_ogm_equivalence();

  printf("\nPASS: %d checks, %d failures\n", checks, failures);
  return (failures == 0) ? 0 : 1;
}
