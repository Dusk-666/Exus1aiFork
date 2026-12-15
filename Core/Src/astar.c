/* -----------------------------------------------------------------------------
 * astar.c - A* on a 10 cm boolean grid.  See astar.h for the contract.
 *
 * The search is textbook A* with three embedded compromises, each written down
 * where it matters:
 *   - the open set is a binary heap of CELL INDICES and f is recomputed from
 *     g + heuristic when comparing.  Storing f would need another 3.2 KB; a
 *     40x40 grid is small enough that the extra arithmetic is free compared to
 *     the RAM it saves.
 *   - an improved node is repositioned in the heap (linear scan) instead of
 *     being pushed twice.  Duplicate entries would be faster to write but need
 *     a heap larger than the grid, and the RAM budget (D10) is the constraint.
 *   - the grid is not modified: a blocked start or goal is entered anyway and
 *     reported in the stats.  A start cell inside the inflation ring is normal
 *     (the car may be 150 mm from a wall); refusing to move would be worse than
 *     planning out of it.
 * -------------------------------------------------------------------------- */

#include "astar.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "ogm.h"

/* The Debug build is -O0 for the whole project; the planner files are the
 * hot path of every 200 ms re-plan, so they are optimised on their own
 * (astar.c, ogm.c, path_smooth.c, maze.c).  Breakpoints here may skip lines. */
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize ("O2")
#endif
/* ========================================================================== */
/* Work arrays (D10: 8.0 KB total, counted in README section 9)               */
/* ========================================================================== */
static uint16_t s_g[ASTAR_MAX_CELLS];      /* 3 200 B: cost from the start     */
static uint8_t  s_from[ASTAR_MAX_CELLS];   /* 1 600 B: dir | CLOSED | IN_HEAP  */
static uint16_t s_heap[ASTAR_MAX_CELLS];   /* 3 200 B: open set, cell indices  */
static uint16_t s_heap_len;
static uint16_t s_cols;
static uint16_t s_rows;
static uint16_t s_goal_col;
static uint16_t s_goal_row;

#define FROM_DIR_MASK   0x03U
#define FROM_CLOSED     0x80U
#define FROM_IN_HEAP    0x40U

static const int32_t s_dx[4] = { 1, 0, -1, 0 };   /* +x, +y, -x, -y */
static const int32_t s_dy[4] = { 0, 1, 0, -1 };

/* ========================================================================== */
/* Grid                                                                       */
/* ========================================================================== */
int astar_grid_init(astar_grid_t *g, int32_t min_x_mm, int32_t min_y_mm,
                    uint16_t cols, uint16_t rows)
{
  if (g == NULL)
  {
    return ASTAR_ERR_ARGUMENT;
  }
  if ((cols == 0U) || (rows == 0U) ||
      (cols > ASTAR_MAX_SIDE) || (rows > ASTAR_MAX_SIDE))
  {
    return ASTAR_ERR_GRID;
  }
  (void)memset(g, 0, sizeof(*g));
  g->min_x_mm = min_x_mm;
  g->min_y_mm = min_y_mm;
  g->cols = cols;
  g->rows = rows;
  return 0;
}

static uint8_t astar_in_grid(const astar_grid_t *g, int32_t col, int32_t row)
{
  return ((col >= 0) && (row >= 0) &&
          (col < (int32_t)g->cols) && (row < (int32_t)g->rows)) ? 1U : 0U;
}

/* Row-major bitmaps with the grid's own width.  init() always runs before a
 * cell is addressed, so the stride is known here. */
static uint16_t astar_index(const astar_grid_t *g, uint16_t col, uint16_t row)
{
  return (uint16_t)((uint16_t)(row * g->cols) + col);
}

int astar_grid_set(astar_grid_t *g, uint16_t col, uint16_t row,
                   uint8_t blocked, uint8_t unknown)
{
  uint16_t idx;
  uint8_t  mask;

  if ((g == NULL) || (astar_in_grid(g, (int32_t)col, (int32_t)row) == 0U))
  {
    return -1;
  }
  idx = astar_index(g, col, row);
  mask = (uint8_t)(1U << (idx & 7U));
  g->wall_cost[idx] = 0U;
  if (blocked != 0U)
  {
    g->blocked[idx >> 3] |= mask;
  }
  else
  {
    g->blocked[idx >> 3] &= (uint8_t)~mask;
  }
  if (unknown != 0U)
  {
    g->unknown[idx >> 3] |= mask;
  }
  else
  {
    g->unknown[idx >> 3] &= (uint8_t)~mask;
  }
  return 0;
}

uint8_t astar_grid_blocked(const astar_grid_t *g, uint16_t col, uint16_t row)
{
  uint16_t idx;

  if ((g == NULL) || (astar_in_grid(g, (int32_t)col, (int32_t)row) == 0U))
  {
    return 1U;
  }
  idx = astar_index(g, col, row);
  return ((g->blocked[idx >> 3] & (uint8_t)(1U << (idx & 7U))) != 0U) ? 1U : 0U;
}

uint8_t astar_grid_unknown(const astar_grid_t *g, uint16_t col, uint16_t row)
{
  uint16_t idx;

  if ((g == NULL) || (astar_in_grid(g, (int32_t)col, (int32_t)row) == 0U))
  {
    return 0U;
  }
  idx = astar_index(g, col, row);
  return ((g->unknown[idx >> 3] & (uint8_t)(1U << (idx & 7U))) != 0U) ? 1U : 0U;
}

uint8_t astar_grid_wall_cost(const astar_grid_t *g, uint16_t col, uint16_t row)
{
  uint16_t idx;

  if ((g == NULL) || (astar_in_grid(g, (int32_t)col, (int32_t)row) == 0U))
  {
    return 0U;
  }
  idx = astar_index(g, col, row);
  return g->wall_cost[idx];
}

uint8_t astar_grid_step_cost(const astar_grid_t *g, uint16_t col, uint16_t row)
{
  uint8_t base = astar_grid_unknown(g, col, row) ? ASTAR_COST_UNKNOWN : ASTAR_COST_FREE;
  return (uint8_t)(base + astar_grid_wall_cost(g, col, row));
}

/* One horizontal dilation plane reused for all radii. PathGen owns it. */
#define ASTAR_OGM_WORDS ((OGM_MAX_COLS + 31U) / 32U)
static uint32_t s_dil_h[OGM_MAX_ROWS][ASTAR_OGM_WORDS];

static uint8_t astar_bit(const uint32_t *row, int32_t col)
{
  return (row[(uint32_t)col >> 5] >> ((uint32_t)col & 31U)) & 1U;
}

static void astar_dilate_rows(const ogm_window_t *w, int32_t radius)
{
  for (uint16_t r = 0U; r < w->rows; r++)
  {
    const int8_t *row = ogm_row(r);
    int32_t count = 0;
    memset(s_dil_h[r], 0, sizeof(s_dil_h[r]));
    for (int32_t c = 0; c < radius && c < w->cols; c++)
    {
      count += row[c] >= OGM_OCC_LOGODDS;
    }
    for (int32_t c = 0; c < w->cols; c++)
    {
      if (c + radius < w->cols)
      {
        count += row[c + radius] >= OGM_OCC_LOGODDS;
      }
      if (c > radius)
      {
        count -= row[c - radius - 1] >= OGM_OCC_LOGODDS;
      }
      if (count > 0)
      {
        s_dil_h[r][(uint32_t)c >> 5] |= 1UL << ((uint32_t)c & 31U);
      }
    }
  }
}

int astar_grid_from_ogm(astar_grid_t *g)
{
  static const uint8_t penalty[] = {12U, 24U};
  _Static_assert(sizeof(penalty) == ASTAR_INFLATE_OGM_CELLS - ASTAR_INFLATE_INNER_CELLS,
                 "Provide one wall penalty for each passable band");
  const ogm_window_t *w = ogm_get_window();
  if (g == NULL || ogm_valid() == 0U || w->cols == 0U || w->rows == 0U ||
      w->cols > OGM_MAX_COLS || w->rows > OGM_MAX_ROWS)
  {
    return ASTAR_ERR_GRID;
  }
  uint16_t cols = (uint16_t)((w->cols + 1U) / 2U);
  uint16_t rows = (uint16_t)((w->rows + 1U) / 2U);
  cols = cols > ASTAR_MAX_SIDE ? ASTAR_MAX_SIDE : cols;
  rows = rows > ASTAR_MAX_SIDE ? ASTAR_MAX_SIDE : rows;
  (void)astar_grid_init(g, w->min_x_mm, w->min_y_mm, cols, rows);
  g->from_ogm = 1U;

  for (uint16_t r = 0U; r < rows; r++)
  {
    uint16_t y = r * 2U;
    const int8_t *top = ogm_row(y);
    const int8_t *bottom = y + 1U < w->rows ? ogm_row(y + 1U) : NULL;
    for (uint16_t c = 0U; c < cols; c++)
    {
      uint16_t x = c * 2U;
      uint8_t unknown = bottom == NULL || x + 1U >= w->cols ||
                        top[x] > OGM_FREE_LOGODDS || top[x + 1U] > OGM_FREE_LOGODDS ||
                        bottom[x] > OGM_FREE_LOGODDS || bottom[x + 1U] > OGM_FREE_LOGODDS;
      (void)astar_grid_set(g, c, r, 0U, unknown);
    }
  }

  for (int32_t radius = ASTAR_INFLATE_OGM_CELLS; radius >= (int32_t)ASTAR_INFLATE_INNER_CELLS; radius--)
  {
    astar_dilate_rows(w, radius);
    for (uint16_t r = 0U; r < rows; r++)
    {
      uint32_t vertical[ASTAR_OGM_WORDS] = {0U};
      int32_t y = r * 2;
      for (int32_t oy = y - radius; oy <= y + 1 + radius; oy++)
      {
        if (oy >= 0 && oy < w->rows)
        {
          for (uint32_t k = 0U; k < ASTAR_OGM_WORDS; k++)
          {
            vertical[k] |= s_dil_h[oy][k];
          }
        }
      }
      for (uint16_t c = 0U; c < cols; c++)
      {
        int32_t x = c * 2;
        if (astar_bit(vertical, x) || (x + 1 < w->cols && astar_bit(vertical, x + 1)))
        {
          if (radius == ASTAR_INFLATE_INNER_CELLS)
          {
            (void)astar_grid_set(g, c, r, 1U, 0U);
          }
          else
          {
            g->wall_cost[astar_index(g, c, r)] = penalty[ASTAR_INFLATE_OGM_CELLS - radius];
          }
        }
      }
    }
  }
  return 0;
}

/* ========================================================================== */
/* Heap                                                                       */
/* ========================================================================== */
static uint16_t astar_f(uint16_t idx)
{
  uint16_t col = (uint16_t)(idx % s_cols);
  uint16_t row = (uint16_t)(idx / s_cols);
  uint16_t hc = (s_goal_col > col) ? (uint16_t)(s_goal_col - col) : (uint16_t)(col - s_goal_col);
  uint16_t hr = (s_goal_row > row) ? (uint16_t)(s_goal_row - row) : (uint16_t)(row - s_goal_row);

  return (uint16_t)(s_g[idx] + hc + hr);
}

/* Smaller f wins; on a tie the node with the larger g (closer to the goal) is
 * popped first, which is the usual A* tie-break to keep the frontier narrow. */
static uint8_t astar_less(uint16_t a, uint16_t b)
{
  uint16_t fa = astar_f(a);
  uint16_t fb = astar_f(b);

  if (fa != fb)
  {
    return (fa < fb) ? 1U : 0U;
  }
  if (s_g[a] != s_g[b])
  {
    return (s_g[a] > s_g[b]) ? 1U : 0U;
  }
  return (a < b) ? 1U : 0U;
}

static void astar_heap_swap(uint16_t i, uint16_t j)
{
  uint16_t t = s_heap[i];

  s_heap[i] = s_heap[j];
  s_heap[j] = t;
}

static void astar_sift_up(uint16_t pos)
{
  while (pos > 0U)
  {
    uint16_t parent = (uint16_t)((pos - 1U) / 2U);

    if (astar_less(s_heap[pos], s_heap[parent]) == 0U)
    {
      break;
    }
    astar_heap_swap(pos, parent);
    pos = parent;
  }
}

static void astar_sift_down(uint16_t pos)
{
  for (;;)
  {
    uint16_t left = (uint16_t)(2U * pos + 1U);
    uint16_t right = (uint16_t)(left + 1U);
    uint16_t best = pos;

    if ((left < s_heap_len) && (astar_less(s_heap[left], s_heap[best]) != 0U))
    {
      best = left;
    }
    if ((right < s_heap_len) && (astar_less(s_heap[right], s_heap[best]) != 0U))
    {
      best = right;
    }
    if (best == pos)
    {
      break;
    }
    astar_heap_swap(pos, best);
    pos = best;
  }
}

static void astar_heap_push_or_update(uint16_t idx)
{
  uint16_t pos;

  if ((s_from[idx] & FROM_IN_HEAP) != 0U)
  {
    for (pos = 0U; pos < s_heap_len; pos++)
    {
      if (s_heap[pos] == idx)
      {
        astar_sift_up(pos);
        return;
      }
    }
  }
  if (s_heap_len >= ASTAR_MAX_CELLS)
  {
    return;   /* cannot happen on a <=1600-cell grid with one entry per cell */
  }
  s_heap[s_heap_len] = idx;
  s_from[idx] |= FROM_IN_HEAP;
  astar_sift_up(s_heap_len);
  s_heap_len++;
}

static uint16_t astar_heap_pop(void)
{
  uint16_t top = s_heap[0];

  s_heap_len--;
  s_heap[0] = s_heap[s_heap_len];
  if (s_heap_len > 0U)
  {
    astar_sift_down(0U);
  }
  s_from[top] &= (uint8_t)~FROM_IN_HEAP;
  return top;
}

/* ========================================================================== */
/* Search                                                                     */
/* ========================================================================== */
static uint8_t astar_world_to_cell(const astar_grid_t *g, int32_t x_mm, int32_t y_mm,
                                   uint16_t *col, uint16_t *row)
{
  int32_t c = (x_mm - g->min_x_mm) / (int32_t)ASTAR_PLAN_MM;
  int32_t r = (y_mm - g->min_y_mm) / (int32_t)ASTAR_PLAN_MM;

  if ((x_mm < g->min_x_mm) || (y_mm < g->min_y_mm))
  {
    return 0U;   /* C division truncates toward zero: handle the negative side */
  }
  if (astar_in_grid(g, c, r) == 0U)
  {
    return 0U;
  }
  *col = (uint16_t)c;
  *row = (uint16_t)r;
  return 1U;
}

uint8_t astar_grid_relax_start(astar_grid_t *g, int32_t x_mm, int32_t y_mm)
{
  uint16_t sc;
  uint16_t sr;
  int32_t dc;
  int32_t dr;
  const ogm_window_t *w = ogm_get_window();
  const int32_t clearance = 2;  /* OGM cells: 100 mm */

  if ((g == NULL) || (ogm_valid() == 0U) ||
      (astar_world_to_cell(g, x_mm, y_mm, &sc, &sr) == 0U))
  {
    return 0U;
  }
  if (astar_grid_blocked(g, sc, sr) == 0U)
  {
    return 1U;
  }

  /* Only a short exit from the start's inflation ring. Require a known
   * free footprint and retain 100 mm of obstacle inflation in that area. */
  for (dr = -2; dr <= 2; dr++)
  {
    for (dc = -2; dc <= 2; dc++)
    {
      int32_t col = (int32_t)sc + dc;
      int32_t row = (int32_t)sr + dr;
      int32_t c = 2 * col;
      int32_t r = 2 * row;
      int32_t x;
      int32_t y;
      uint8_t clear = 1U;

      if ((abs(dc) + abs(dr) > 2) ||
          (c < clearance) || (r < clearance) ||
          (c + 1 + clearance >= (int32_t)w->cols) ||
          (r + 1 + clearance >= (int32_t)w->rows) ||
          (astar_grid_blocked(g, (uint16_t)col, (uint16_t)row) == 0U) ||
          (ogm_row((uint16_t)r)[c] > OGM_FREE_LOGODDS) ||
          (ogm_row((uint16_t)r)[c + 1] > OGM_FREE_LOGODDS) ||
          (ogm_row((uint16_t)(r + 1))[c] > OGM_FREE_LOGODDS) ||
          (ogm_row((uint16_t)(r + 1))[c + 1] > OGM_FREE_LOGODDS))
      {
        continue;
      }

      for (y = r - clearance; (y <= r + 1 + clearance) && clear; y++)
      {
        for (x = c - clearance; x <= c + 1 + clearance; x++)
        {
          if (ogm_cell_state((uint16_t)x, (uint16_t)y) == OGM_OCCUPIED)
          {
            clear = 0U;
            break;
          }
        }
      }
      if (clear != 0U)
      {
        (void)astar_grid_set(g, (uint16_t)col, (uint16_t)row, 0U, 0U);
      }
    }
  }
  return (astar_grid_blocked(g, sc, sr) == 0U) ? 1U : 0U;
}

astar_result_t astar_plan(const astar_grid_t *g,
                          int32_t start_x_mm, int32_t start_y_mm,
                          int32_t goal_x_mm, int32_t goal_y_mm,
                          astar_point_t *out, uint16_t max_points,
                          uint16_t *out_count, astar_stats_t *stats)
{
  uint16_t sc;
  uint16_t sr;
  uint16_t gc;
  uint16_t gr;
  uint16_t start_idx;
  uint16_t goal_idx;
  uint16_t i;
  uint16_t n;
  astar_stats_t st;
  uint8_t found = 0U;

  (void)memset(&st, 0, sizeof(st));
  if (stats != NULL)
  {
    *stats = st;
  }
  if (out_count != NULL)
  {
    *out_count = 0U;
  }
  if ((g == NULL) || (out == NULL) || (out_count == NULL) || (max_points == 0U))
  {
    return ASTAR_ERR_ARGUMENT;
  }
  if ((g->cols == 0U) || (g->rows == 0U) ||
      (g->cols > ASTAR_MAX_SIDE) || (g->rows > ASTAR_MAX_SIDE))
  {
    return ASTAR_ERR_GRID;
  }
  if ((astar_world_to_cell(g, start_x_mm, start_y_mm, &sc, &sr) == 0U) ||
      (astar_world_to_cell(g, goal_x_mm, goal_y_mm, &gc, &gr) == 0U))
  {
    return ASTAR_ERR_OUTSIDE;
  }

  s_cols = g->cols;
  s_rows = g->rows;
  s_goal_col = gc;
  s_goal_row = gr;
  s_heap_len = 0U;

  for (i = 0U; i < (uint16_t)(g->cols * g->rows); i++)
  {
    s_g[i] = 0xFFFFU;
    s_from[i] = 0x0FU;   /* no parent, not closed, not in heap.  NOT 0xFF:
                          * bit 7 is the CLOSED flag, and an unvisited cell is
                          * the opposite of closed. */
  }

  start_idx = astar_index(g, sc, sr);
  goal_idx = astar_index(g, gc, gr);

  st.start_unblocked = astar_grid_blocked(g, sc, sr);
  st.goal_unblocked = astar_grid_blocked(g, gc, gr);

  s_g[start_idx] = 0U;
  s_from[start_idx] = 0x0FU;
  astar_heap_push_or_update(start_idx);

  while (s_heap_len > 0U)
  {
    uint16_t cur = astar_heap_pop();
    uint16_t cc = (uint16_t)(cur % s_cols);
    uint16_t cr = (uint16_t)(cur / s_cols);
    uint8_t d;

    if ((s_from[cur] & FROM_CLOSED) != 0U)
    {
      continue;
    }
    s_from[cur] |= FROM_CLOSED;
    st.expanded++;

    if (cur == goal_idx)
    {
      found = 1U;
      break;
    }

    for (d = 0U; d < 4U; d++)
    {
      int32_t nc = (int32_t)cc + s_dx[d];
      int32_t nr = (int32_t)cr + s_dy[d];
      uint16_t nb;
      uint16_t ng;

      if (astar_in_grid(g, nc, nr) == 0U)
      {
        continue;
      }
      nb = astar_index(g, (uint16_t)nc, (uint16_t)nr);
      if ((s_from[nb] & FROM_CLOSED) != 0U)
      {
        continue;
      }
      /* The start and the goal are entered even when the inflation ring covers
       * them: the car is allowed to leave a tight spot, and the goal is the
       * goal. */
      if ((nb != goal_idx) && (nb != start_idx) && (astar_grid_blocked(g, (uint16_t)nc, (uint16_t)nr) != 0U))
      {
        continue;
      }
      ng = (uint16_t)(s_g[cur] + astar_grid_step_cost(g, (uint16_t)nc, (uint16_t)nr));
      if (ng >= s_g[nb])
      {
        continue;
      }
      s_g[nb] = ng;
      /* Keep the IN_HEAP bit: the node may already be waiting there and
       * push_or_update() must reposition it, not insert a duplicate. */
      s_from[nb] = (uint8_t)(d | (uint8_t)(s_from[nb] & FROM_IN_HEAP));
      astar_heap_push_or_update(nb);
    }
  }

  if (found == 0U)
  {
    if (stats != NULL)
    {
      *stats = st;
    }
    return ASTAR_NO_PATH;
  }

  /* Walk back from the goal to the start, reusing the heap array as the path.
   * The parent direction stored in s_from[] is the move that ENTERED the cell,
   * so the parent index is the current index minus that step.  The start has no
   * parent (0x0F), but the loop stops on the start index before reading it. */
  n = 0U;
  {
    uint16_t cur = goal_idx;

    while ((cur != start_idx) && (n < ASTAR_MAX_CELLS))
    {
      uint8_t d = (uint8_t)(s_from[cur] & FROM_DIR_MASK);

      s_heap[n] = cur;
      n++;
      cur = (uint16_t)((int32_t)cur - (s_dx[d] + (int32_t)s_cols * s_dy[d]));
    }
    s_heap[n] = start_idx;
    n++;
  }

  st.path_cells = n;

  /* Length and unknown count along the path, start -> goal (heap is reversed). */
  for (i = 0U; i < n; i++)
  {
    uint16_t idx = s_heap[n - 1U - i];

    if (astar_grid_unknown(g, (uint16_t)(idx % s_cols), (uint16_t)(idx / s_cols)) != 0U)
    {
      st.unknown_cells++;
    }
  }

  /* Emit turn points: exact start, every cell centre where the direction
   * changes, exact goal.  Fewer points is what the controller and Q_Path want
   * (16 slots). */
  {
    uint16_t count = 0U;
    int32_t last_x = start_x_mm;
    int32_t last_y = start_y_mm;

    out[count].x_mm = start_x_mm;
    out[count].y_mm = start_y_mm;
    count++;

    for (i = 1U; (i + 1U) < n; i++)
    {
      uint16_t prev = s_heap[n - 1U - (i - 1U)];
      uint16_t cell = s_heap[n - 1U - i];
      uint16_t next = s_heap[n - 1U - (i + 1U)];
      uint8_t d_in = (uint8_t)(s_from[cell] & FROM_DIR_MASK);
      uint8_t d_out = (uint8_t)(s_from[next] & FROM_DIR_MASK);

      (void)prev;
      if (d_in == d_out)
      {
        continue;
      }
      {
        int32_t cx = g->min_x_mm + ((int32_t)(cell % s_cols) * ASTAR_PLAN_MM) + (ASTAR_PLAN_MM / 2);
        int32_t cy = g->min_y_mm + ((int32_t)(cell / s_cols) * ASTAR_PLAN_MM) + (ASTAR_PLAN_MM / 2);

        if ((cx == last_x) && (cy == last_y))
        {
          continue;
        }
        if (count >= max_points)
        {
          st.truncated = 1U;
          break;
        }
        out[count].x_mm = cx;
        out[count].y_mm = cy;
        last_x = cx;
        last_y = cy;
        count++;
      }
    }

    if ((st.truncated == 0U) && (count < max_points))
    {
      if (!((goal_x_mm == last_x) && (goal_y_mm == last_y)))
      {
        out[count].x_mm = goal_x_mm;
        out[count].y_mm = goal_y_mm;
        count++;
      }
    }
    else if ((st.truncated == 0U) && (count >= max_points))
    {
      st.truncated = 1U;
    }

    st.path_points = count;
    *out_count = count;

    /* Length of the polyline the controller will actually drive.  Euclidean,
     * not cell count: the exact start/goal usually sits half a cell off the
     * planning lattice, so the first and last segments are slightly oblique. */
    st.path_len_mm = 0U;
    for (i = 0U; (i + 1U) < count; i++)
    {
      float dx = (float)(out[i + 1U].x_mm - out[i].x_mm);
      float dy = (float)(out[i + 1U].y_mm - out[i].y_mm);

      st.path_len_mm += (uint32_t)sqrtf((dx * dx) + (dy * dy));
    }
  }

  if (stats != NULL)
  {
    *stats = st;
  }
  return ASTAR_OK;
}

astar_result_t astar_plan_ogm(int32_t start_x_mm, int32_t start_y_mm,
                              int32_t goal_x_mm, int32_t goal_y_mm,
                              astar_point_t *out, uint16_t max_points,
                              uint16_t *out_count, astar_stats_t *stats)
{
  static astar_grid_t grid;   /* Keep the planning grid off the PathGen stack. */

  if (astar_grid_from_ogm(&grid) != 0)
  {
    return ASTAR_ERR_GRID;
  }
  return astar_plan(&grid, start_x_mm, start_y_mm, goal_x_mm, goal_y_mm,
                    out, max_points, out_count, stats);
}

const char *astar_result_text(astar_result_t r)
{
  switch (r)
  {
    case ASTAR_OK:            return "OK";
    case ASTAR_NO_PATH:       return "NO_PATH";
    case ASTAR_ERR_ARGUMENT:  return "ERR_ARGUMENT";
    case ASTAR_ERR_GRID:      return "ERR_GRID";
    case ASTAR_ERR_OUTSIDE:   return "ERR_OUTSIDE";
    case ASTAR_ERR_BLOCKED:   return "ERR_BLOCKED";
    default:                  return "?";
  }
}
