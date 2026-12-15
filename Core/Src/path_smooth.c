/* -----------------------------------------------------------------------------
 * path_smooth.c - see path_smooth.h.
 *
 * 【中文】三步：视线简化 -> 拐角圆弧 -> 等距重采样。全部是平面几何，
 * 只读规划栅格（astar_grid_t），不碰 OGM / RTOS / HAL，主机可测。
 * -------------------------------------------------------------------------- */

#include "path_smooth.h"
#include "ogm.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/* Planner hot path (every 200 ms re-plan): optimised even in the -O0 Debug
 * build.  Breakpoints in this file may skip lines. */
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize ("O2")
#endif

#define PSM_PI  3.14159265f

/* ========================================================================== */
/* grid queries                                                               */
/* ========================================================================== */
typedef struct
{
  const astar_grid_t  *g;
  const astar_point_t *sub;     /* the polyline a shortcut replaces          */
  uint16_t             sub_n;
  int32_t              sc;      /* start / goal cells: exempt, like A*      */
  int32_t              sr;
  int32_t              gc;
  int32_t              gr;
} psm_ctx_t;

/* World -> planning cell; 0 outside the grid. */
static uint8_t psm_cell_of(const astar_grid_t *g, float x, float y,
                           int32_t *col, int32_t *row)
{
  float fc = floorf((x - (float)g->min_x_mm) / (float)ASTAR_PLAN_MM);
  float fr = floorf((y - (float)g->min_y_mm) / (float)ASTAR_PLAN_MM);

  if ((fc < 0.0f) || (fr < 0.0f) ||
      (fc >= (float)g->cols) || (fr >= (float)g->rows))
  {
    return 0U;
  }
  *col = (int32_t)fc;
  *row = (int32_t)fr;
  return 1U;
}

static float psm_dist_seg(float px, float py, float ax, float ay, float bx, float by)
{
  float vx = bx - ax;
  float vy = by - ay;
  float l2 = (vx * vx) + (vy * vy);
  float t = 0.0f;
  float dx;
  float dy;

  if (l2 > 1.0e-6f)
  {
    t = (((px - ax) * vx) + ((py - ay) * vy)) / l2;
    t = (t < 0.0f) ? 0.0f : ((t > 1.0f) ? 1.0f : t);
  }
  dx = px - (ax + (t * vx));
  dy = py - (ay + (t * vy));
  return sqrtf((dx * dx) + (dy * dy));
}

static float psm_dist_poly(const astar_point_t *sub, uint16_t n, float x, float y)
{
  float best = 1.0e9f;
  uint16_t i;

  if (n == 1U)
  {
    return psm_dist_seg(x, y, (float)sub[0].x_mm, (float)sub[0].y_mm,
                        (float)sub[0].x_mm, (float)sub[0].y_mm);
  }
  for (i = 0U; (i + 1U) < n; i++)
  {
    float d = psm_dist_seg(x, y, (float)sub[i].x_mm, (float)sub[i].y_mm,
                           (float)sub[i + 1U].x_mm, (float)sub[i + 1U].y_mm);

    if (d < best)
    {
      best = d;
    }
  }
  return best;
}

/* A round body, tested at its centre against occupied OGM cell rectangles. */
uint8_t psm_clear(const astar_grid_t *g, float x, float y, float ux, float uy,
                  float clearance_mm)
{
  if (g->from_ogm == 0U)
  {
    int32_t col;
    int32_t row;
    return psm_cell_of(g, x, y, &col, &row) &&
           astar_grid_blocked(g, (uint16_t)col, (uint16_t)row) == 0U;
  }

  const ogm_window_t *win = ogm_get_window();
  const float clearance = clearance_mm;
  x += PSM_BODY_FORWARD_MM * ux - (float)win->min_x_mm;
  y += PSM_BODY_FORWARD_MM * uy - (float)win->min_y_mm;
  int32_t c0 = (int32_t)floorf((x - clearance) / OGM_RES_MM);
  int32_t r0 = (int32_t)floorf((y - clearance) / OGM_RES_MM);
  int32_t c1 = (int32_t)floorf((x + clearance) / OGM_RES_MM);
  int32_t r1 = (int32_t)floorf((y + clearance) / OGM_RES_MM);

  if (c0 < 0 || r0 < 0 || c1 >= win->cols || r1 >= win->rows)
  {
    return 0U;
  }
  for (int32_t r = r0; r <= r1; r++)
  {
    const int8_t *cells = ogm_row((uint16_t)r);
    if (cells == NULL)
    {
      return 0U;
    }
    float dy = fmaxf(fabsf(y - ((float)r + 0.5f) * OGM_RES_MM) -
                     OGM_RES_MM * 0.5f, 0.0f);
    for (int32_t c = c0; c <= c1; c++)
    {
      if (cells[c] >= OGM_OCC_LOGODDS)
      {
        float dx = fmaxf(fabsf(x - ((float)c + 0.5f) * OGM_RES_MM) -
                         OGM_RES_MM * 0.5f, 0.0f);
        if (dx * dx + dy * dy < clearance * clearance)
        {
          return 0U;
        }
      }
    }
  }
  return 1U;
}

static uint8_t psm_sample_ok(const psm_ctx_t *c, float x, float y, float ux, float uy)
{
  int32_t col;
  int32_t row;

  if (psm_cell_of(c->g, x, y, &col, &row) == 0U)
  {
    return 0U;
  }
  if (psm_clear(c->g, x, y, ux, uy, PSM_WALL_MM) == 0U)
  {
    return 0U;
  }
  if (((col == c->sc) && (row == c->sr)) || ((col == c->gc) && (row == c->gr)))
  {
    return 1U;
  }
  if (astar_grid_blocked(c->g, (uint16_t)col, (uint16_t)row) != 0U)
  {
    return 0U;
  }
  if (astar_grid_unknown(c->g, (uint16_t)col, (uint16_t)row) != 0U)
  {
    return (psm_dist_poly(c->sub, c->sub_n, x, y) <= PSM_UNKNOWN_SLACK_MM) ? 1U : 0U;
  }
  return 1U;
}

static float psm_wall_at(const astar_grid_t *g, float x, float y)
{
  int32_t col;
  int32_t row;
  return psm_cell_of(g, x, y, &col, &row)
         ? astar_grid_wall_cost(g, (uint16_t)col, (uint16_t)row) : 0.0f;
}

/* Compare length plus a reduced share of the planner's wall penalty.
 * Arcs get more room to round a bend than straight cuts across it. */
#define PSM_SHORTCUT_WEIGHT 0.25f
#define PSM_ARC_WEIGHT      0.125f

static float psm_segment_score(const astar_grid_t *g, float x, float y, float ex, float ey,
                               float weight)
{
  float dx = ex - x;
  float dy = ey - y;
  float length = sqrtf(dx * dx + dy * dy);
  uint32_t steps = (uint32_t)ceilf(length / PSM_SAMPLE_MM);
  float cost = 0.0f;
  for (uint32_t i = 0U; i < steps; i++)
  {
    float t = ((float)i + 0.5f) / (float)steps;
    cost += psm_wall_at(g, x + dx * t, y + dy * t);
  }
  return steps != 0U ? length * (1.0f + weight * cost / (float)steps) : 0.0f;
}

static uint8_t psm_segment_ok(const psm_ctx_t *c, float x0, float y0, float x1, float y1)
{
  float dx = x1 - x0;
  float dy = y1 - y0;
  float len = sqrtf((dx * dx) + (dy * dy));
  uint32_t k = (uint32_t)ceilf(len / PSM_SAMPLE_MM);
  uint32_t i;

  if (k == 0U)
  {
    k = 1U;
  }
  for (i = 0U; i <= k; i++)
  {
    float t = (float)i / (float)k;

    if (psm_sample_ok(c, x0 + dx * t, y0 + dy * t,
                      (len > 0.0f) ? dx / len : 0.0f,
                      (len > 0.0f) ? dy / len : 0.0f) == 0U)
    {
      return 0U;
    }
  }
  return 1U;
}

static void psm_ctx_init(psm_ctx_t *c, const astar_grid_t *g,
                         const astar_point_t *start, const astar_point_t *goal)
{
  memset(c, 0, sizeof(*c));
  c->g = g;
  c->sc = -1;
  c->sr = -1;
  c->gc = -1;
  c->gr = -1;
  (void)psm_cell_of(g, (float)start->x_mm, (float)start->y_mm, &c->sc, &c->sr);
  (void)psm_cell_of(g, (float)goal->x_mm, (float)goal->y_mm, &c->gc, &c->gr);
}

/* ========================================================================== */
/* 1. line-of-sight simplification                                            */
/* ========================================================================== */
uint16_t psm_simplify(const astar_grid_t *g, const astar_point_t *in, uint16_t n,
                      astar_point_t *out, uint16_t cap)
{
  psm_ctx_t c;
  uint16_t i = 0U;
  uint16_t m = 0U;

  if ((g == NULL) || (in == NULL) || (out == NULL) || (n == 0U) || (cap < 2U))
  {
    return 0U;
  }
  psm_ctx_init(&c, g, &in[0], &in[n - 1U]);

  out[m++] = in[0];
  while ((i + 1U) < n)
  {
    uint16_t j = (uint16_t)(i + PSM_LOS_MAX_SPAN);

    if (j > (uint16_t)(n - 1U))
    {
      j = (uint16_t)(n - 1U);
    }
    /* Compare each shortcut with the length and wall cost of its own subpath. */
    float original_cost = 0.0f;
    for (uint16_t k = i; k < j; k++)
    {
      original_cost += psm_segment_score(g, in[k].x_mm, in[k].y_mm,
                                       in[k + 1U].x_mm, in[k + 1U].y_mm, PSM_SHORTCUT_WEIGHT);
    }
    for (; j > (uint16_t)(i + 1U); j--)
    {
      c.sub = &in[i];
      c.sub_n = (uint16_t)(j - i + 1U);
      float cost = psm_segment_score(g, in[i].x_mm, in[i].y_mm,
                                     in[j].x_mm, in[j].y_mm, PSM_SHORTCUT_WEIGHT);
      if (cost <= original_cost &&
          psm_segment_ok(&c, in[i].x_mm, in[i].y_mm, in[j].x_mm, in[j].y_mm))
      {
        break;
      }
      original_cost -= psm_segment_score(g, in[j - 1U].x_mm, in[j - 1U].y_mm,
                                         in[j].x_mm, in[j].y_mm, PSM_SHORTCUT_WEIGHT);
    }
    if (m >= cap)
    {
      /* Out of room: keep the goal as the last point, it matters most. */
      out[cap - 1U] = in[n - 1U];
      return cap;
    }
    out[m++] = in[j];
    i = j;
  }
  return m;
}

/* ========================================================================== */
/* 3. streaming resampler (used by 2.)                                        */
/* ========================================================================== */
typedef struct
{
  psm_point_t *out;
  uint16_t     cap;
  uint16_t     n;
  float        px;      /* current position along the geometry             */
  float        py;
  float        since;   /* distance travelled since the last emitted point */
  float        len;
  uint8_t      full;
} psm_rs_t;

static void psm_rs_emit(psm_rs_t *r, float x, float y)
{
  if (r->n >= r->cap)
  {
    r->full = 1U;
    return;
  }
  r->out[r->n].x_mm = (int16_t)lroundf(x);
  r->out[r->n].y_mm = (int16_t)lroundf(y);
  r->n++;
}

static void psm_rs_start(psm_rs_t *r, psm_point_t *out, uint16_t cap, float x, float y)
{
  memset(r, 0, sizeof(*r));
  r->out = out;
  r->cap = cap;
  r->px = x;
  r->py = y;
  psm_rs_emit(r, x, y);
}

static void psm_rs_line(psm_rs_t *r, float x1, float y1)
{
  float dx = x1 - r->px;
  float dy = y1 - r->py;
  float len = sqrtf((dx * dx) + (dy * dy));
  float pos = 0.0f;

  if (len < 1.0e-3f)
  {
    return;
  }
  while ((r->full == 0U) && ((r->since + (len - pos)) >= (float)PSM_STEP_MM))
  {
    pos += (float)PSM_STEP_MM - r->since;
    psm_rs_emit(r, r->px + ((dx * pos) / len), r->py + ((dy * pos) / len));
    r->since = 0.0f;
  }
  r->since += len - pos;
  r->len += len;
  r->px = x1;
  r->py = y1;
}

static void psm_rs_finish(psm_rs_t *r, float x, float y)
{
  if (r->full != 0U)
  {
    return;
  }
  /* A remainder shorter than a quarter step would put two points 15 mm apart;
   * move the last one onto the goal instead. */
  if ((r->n > 1U) && (r->since < (0.25f * (float)PSM_STEP_MM)))
  {
    r->out[r->n - 1U].x_mm = (int16_t)lroundf(x);
    r->out[r->n - 1U].y_mm = (int16_t)lroundf(y);
    return;
  }
  psm_rs_emit(r, x, y);
}

/* ========================================================================== */
/* 2. corner arcs                                                             */
/* ========================================================================== */
typedef struct
{
  float tx1;   /* tangent point on the incoming segment */
  float ty1;
  float cx;    /* centre */
  float cy;
  float r;
  float phi0;  /* angle of T1 seen from the centre */
  float sweep; /* signed */
  uint16_t k;  /* samples */
} psm_arc_t;

static void psm_arc_point(const psm_arc_t *a, uint16_t i, float *x, float *y)
{
  float phi = a->phi0 + ((a->sweep * (float)i) / (float)a->k);

  *x = a->cx + (a->r * cosf(phi));
  *y = a->cy + (a->r * sinf(phi));
}

/* Build the arc at V for unit directions u (in) and w (out), tangent length t. */
static void psm_arc_make(psm_arc_t *a, float vx, float vy, float ux, float uy,
                         float wx, float wy, float theta, float r)
{
  float t = r * tanf(theta * 0.5f);
  float s = (((ux * wy) - (uy * wx)) >= 0.0f) ? 1.0f : -1.0f;   /* +1 = left */
  uint16_t k;

  a->tx1 = vx - (ux * t);
  a->ty1 = vy - (uy * t);
  a->r = r;
  a->cx = a->tx1 + (s * r * (-uy));
  a->cy = a->ty1 + (s * r * ux);
  a->phi0 = atan2f(a->ty1 - a->cy, a->tx1 - a->cx);
  a->sweep = s * theta;
  k = (uint16_t)ceilf((r * theta) / PSM_ARC_SAMPLE_MM);
  a->k = (k < 3U) ? 3U : k;
}

static uint8_t psm_arc_ok(const psm_ctx_t *c, const psm_arc_t *a, float vx, float vy)
{
  uint16_t i;
  float cost = 0.0f;
  float x = a->tx1;
  float y = a->ty1;

  for (i = 0U; i <= a->k; i++)
  {
    if (i != 0U)
    {
      float mid = a->phi0 + a->sweep * ((float)i - 0.5f) / a->k;
      cost += psm_wall_at(c->g, a->cx + a->r * cosf(mid), a->cy + a->r * sinf(mid));
    }
    psm_arc_point(a, i, &x, &y);
    float angle = a->phi0 + a->sweep * (float)i / (float)a->k;
    float sign = (a->sweep > 0.0f) ? 1.0f : -1.0f;
    if (psm_sample_ok(c, x, y, -sign * sinf(angle), sign * cosf(angle)) == 0U)
    {
      return 0U;
    }
  }
  float original = psm_segment_score(c->g, a->tx1, a->ty1, vx, vy, PSM_ARC_WEIGHT) +
                   psm_segment_score(c->g, vx, vy, x, y, PSM_ARC_WEIGHT);
  float length = a->r * fabsf(a->sweep);
  return length * (1.0f + PSM_ARC_WEIGHT * cost / a->k) <= original;
}

static int psm_build_path(const astar_grid_t *g, const astar_point_t *poly, uint16_t n,
                          psm_point_t *out, uint16_t cap, psm_stats_t *stats,
                          uint8_t shortcut)
{
  static astar_point_t q[ASTAR_MAX_CELLS / 8U];   /* 200 vertices, static */
  psm_stats_t st;
  psm_ctx_t   c;
  psm_rs_t    rs;
  uint16_t    m;
  uint16_t    k;

  memset(&st, 0, sizeof(st));
  if (stats != NULL)
  {
    *stats = st;
  }
  if ((g == NULL) || (poly == NULL) || (out == NULL) || (n == 0U) || (cap == 0U))
  {
    return -1;
  }
  st.in_points = n;

  if (n == 1U)
  {
    out[0].x_mm = (int16_t)poly[0].x_mm;
    out[0].y_mm = (int16_t)poly[0].y_mm;
    st.los_points = 1U;
    st.out_points = 1U;
    if (stats != NULL)
    {
      *stats = st;
    }
    return 1;
  }

  if (shortcut != 0U)
  {
    m = psm_simplify(g, poly, n, q, (uint16_t)(sizeof(q) / sizeof(q[0])));
  }
  else
  {
    m = n < (sizeof(q) / sizeof(q[0])) ? n : (uint16_t)(sizeof(q) / sizeof(q[0]));
    memcpy(q, poly, (size_t)m * sizeof(q[0]));
  }
  if (m < 2U)
  {
    return -1;
  }
  st.los_points = m;
  psm_ctx_init(&c, g, &q[0], &q[m - 1U]);

  psm_rs_start(&rs, out, cap, (float)q[0].x_mm, (float)q[0].y_mm);

  for (k = 1U; ((k + 1U) < m) && (rs.full == 0U); k++)
  {
    float px = (float)q[k - 1U].x_mm;
    float py = (float)q[k - 1U].y_mm;
    float vx = (float)q[k].x_mm;
    float vy = (float)q[k].y_mm;
    float nx = (float)q[k + 1U].x_mm;
    float ny = (float)q[k + 1U].y_mm;
    float lin = sqrtf(((vx - px) * (vx - px)) + ((vy - py) * (vy - py)));
    float lout = sqrtf(((nx - vx) * (nx - vx)) + ((ny - vy) * (ny - vy)));
    float ux;
    float uy;
    float wx;
    float wy;
    float dot;
    float theta;
    float t_max;
    float r;
    uint8_t done = 0U;

    if ((lin < 1.0f) || (lout < 1.0f))
    {
      psm_rs_line(&rs, vx, vy);
      continue;
    }
    ux = (vx - px) / lin;
    uy = (vy - py) / lin;
    wx = (nx - vx) / lout;
    wy = (ny - vy) / lout;
    dot = (ux * wx) + (uy * wy);
    dot = (dot > 1.0f) ? 1.0f : ((dot < -1.0f) ? -1.0f : dot);
    theta = acosf(dot);

    if (theta < (3.0f * PSM_PI / 180.0f))
    {
      psm_rs_line(&rs, vx, vy);   /* straight on: nothing to round */
      continue;
    }
    if (theta > (PSM_UTURN_DEG * PSM_PI / 180.0f))
    {
      st.corners_sharp++;
      psm_rs_line(&rs, vx, vy);   /* U-turn: the controller pivots */
      continue;
    }

    /* Two neighbouring corners share a segment: each may use half of it, the
     * first and last segments (no corner at the far end) almost all of it. */
    t_max = ((k == 1U) ? 0.9f : 0.5f) * lin;
    {
      float t_out = (((uint16_t)(k + 2U) == m) ? 0.9f : 0.5f) * lout;

      if (t_out < t_max)
      {
        t_max = t_out;
      }
    }
    r = t_max / tanf(theta * 0.5f);

    {
      const astar_point_t tri[3] = { q[k - 1U], q[k], q[k + 1U] };

      float max_r = r;
      c.sub = tri;
      c.sub_n = 3U;
      while (r >= PSM_CORNER_R_MIN_MM)
      {
        psm_arc_t a;

        psm_arc_make(&a, vx, vy, ux, uy, wx, wy, theta, r);
        if (psm_arc_ok(&c, &a, vx, vy) != 0U)
        {
          uint16_t i;

          psm_rs_line(&rs, a.tx1, a.ty1);
          for (i = 1U; i <= a.k; i++)
          {
            float x;
            float y;

            psm_arc_point(&a, i, &x, &y);
            psm_rs_line(&rs, x, y);
          }
          st.arcs++;
          if (r < (max_r - 0.5f))
          {
            st.arcs_shrunk++;
          }
          done = 1U;
          break;
        }
        r *= 0.75f;
      }
      c.sub = NULL;
      c.sub_n = 0U;
    }
    if (done == 0U)
    {
      st.corners_sharp++;
      psm_rs_line(&rs, vx, vy);
    }
  }

  if (rs.full == 0U)
  {
    psm_rs_line(&rs, (float)q[m - 1U].x_mm, (float)q[m - 1U].y_mm);
    psm_rs_finish(&rs, (float)q[m - 1U].x_mm, (float)q[m - 1U].y_mm);
  }
  st.truncated = rs.full;
  st.out_points = rs.n;
  st.len_mm = (uint32_t)lroundf(rs.len);
  if (stats != NULL)
  {
    *stats = st;
  }
  return (int)rs.n;
}

int psm_build(const astar_grid_t *g, const astar_point_t *poly, uint16_t n,
              psm_point_t *out, uint16_t cap, psm_stats_t *stats)
{
  return psm_build_path(g, poly, n, out, cap, stats, 1U);
}

int psm_build_without_shortcuts(const astar_grid_t *g, const astar_point_t *poly,
                                uint16_t n, psm_point_t *out, uint16_t cap,
                                psm_stats_t *stats)
{
  return psm_build_path(g, poly, n, out, cap, stats, 0U);
}


/* ========================================================================== */
/* receding-horizon helpers                                                   */
/* ========================================================================== */
uint16_t psm_project(const psm_point_t *p, uint16_t n, uint16_t from,
                     uint16_t window, float x, float y, float *dist_mm)
{
  uint32_t last = (uint32_t)from + (uint32_t)window;
  uint16_t best = from;
  float    best_d2 = 1.0e18f;
  uint32_t i;

  if ((p == NULL) || (n == 0U) || (from >= n))
  {
    if (dist_mm != NULL)
    {
      *dist_mm = 1.0e9f;
    }
    return from;
  }
  if (last > (uint32_t)(n - 1U))
  {
    last = (uint32_t)(n - 1U);
  }
  for (i = from; i <= last; i++)
  {
    float dx = (float)p[i].x_mm - x;
    float dy = (float)p[i].y_mm - y;
    float d2 = (dx * dx) + (dy * dy);

    if (d2 < best_d2)
    {
      best_d2 = d2;
      best = (uint16_t)i;
    }
  }
  if (dist_mm != NULL)
  {
    *dist_mm = sqrtf(best_d2);
  }
  return best;
}

uint32_t psm_length(const psm_point_t *p, uint16_t n, uint16_t from)
{
  float acc = 0.0f;
  uint16_t i;

  if ((p == NULL) || (n == 0U))
  {
    return 0U;
  }
  for (i = from; (uint32_t)i + 1U < (uint32_t)n; i++)
  {
    float dx = (float)(p[i + 1U].x_mm - p[i].x_mm);
    float dy = (float)(p[i + 1U].y_mm - p[i].y_mm);

    acc += sqrtf((dx * dx) + (dy * dy));
  }
  return (uint32_t)lroundf(acc);
}

uint32_t psm_cost(const astar_grid_t *g, const psm_point_t *p, uint16_t n,
                  uint16_t from, float ex, float ey)
{
  float acc = 0.0f;
  float endx;
  float endy;
  uint16_t i;

  if ((g == NULL) || (p == NULL) || (n == 0U) || (from >= n))
  {
    return PSM_COST_BLOCKED;
  }
  endx = (float)p[n - 1U].x_mm;
  endy = (float)p[n - 1U].y_mm;

  for (i = from; (uint32_t)i + 1U < (uint32_t)n; i++)
  {
    float x0 = (float)p[i].x_mm;
    float y0 = (float)p[i].y_mm;
    float dx = (float)p[i + 1U].x_mm - x0;
    float dy = (float)p[i + 1U].y_mm - y0;
    float len = sqrtf((dx * dx) + (dy * dy));
    uint8_t s;

    /* Two samples per segment (60 mm spacing -> 30 mm), each owning half. */
    for (s = 1U; s <= 2U; s++)
    {
      float x = x0 + (dx * 0.5f * (float)s);
      float y = y0 + (dy * 0.5f * (float)s);
      float de = sqrtf(((x - ex) * (x - ex)) + ((y - ey) * (y - ey)));
      float dg = sqrtf(((x - endx) * (x - endx)) + ((y - endy) * (y - endy)));
      int32_t col;
      int32_t row;
      float w = (float)ASTAR_COST_FREE;

      if (g->from_ogm != 0U && len > 0.0f &&
          psm_clear(g, x, y, dx / len, dy / len, PSM_WALL_MM) == 0U)
      {
        return PSM_COST_BLOCKED;
      }
      if ((de > PSM_EXEMPT_MM) && (dg > PSM_EXEMPT_MM))
      {
        if (psm_cell_of(g, x, y, &col, &row) == 0U)
        {
          return PSM_COST_BLOCKED;
        }
        if (g->from_ogm == 0U && astar_grid_blocked(g, (uint16_t)col, (uint16_t)row) != 0U)
        {
          return PSM_COST_BLOCKED;
        }
        w = astar_grid_step_cost(g, (uint16_t)col, (uint16_t)row);
      }
      acc += 0.5f * len * w;
    }
  }
  return (uint32_t)lroundf(acc);
}

/* Ten degrees between adjacent segments distinguishes a bend from rounding. */
static uint8_t psm_turn_at(const psm_point_t *p, uint16_t n, uint16_t idx)
{
  if (idx == 0U || idx + 1U >= n)
  {
    return 0U;
  }
  float ax = p[idx].x_mm - p[idx - 1U].x_mm;
  float ay = p[idx].y_mm - p[idx - 1U].y_mm;
  float bx = p[idx + 1U].x_mm - p[idx].x_mm;
  float by = p[idx + 1U].y_mm - p[idx].y_mm;
  float dot = ax * bx + ay * by;
  const float cos10_squared = 0.9698463f;
  return dot < 0.0f || dot * dot < cos10_squared * (ax * ax + ay * ay) * (bx * bx + by * by);
}

uint16_t psm_horizon(const psm_point_t *p, uint16_t n, uint16_t from,
                     uint8_t ends_at_goal, float v_scale,
                     path_point_t *out, uint16_t cap)
{
  uint16_t start;
  uint16_t count;
  uint16_t j;
  float    to_end = 0.0f;
  float    v_top;
  float    extra;
  float    next_cap = 0.0f;
  uint8_t  goal_end;

  if ((p == NULL) || (out == NULL) || (n == 0U) || (cap == 0U))
  {
    return 0U;
  }
  start = (uint16_t)(from + 1U);
  if (start >= n)
  {
    start = (uint16_t)(n - 1U);
  }
  count = (uint16_t)(n - start);
  if (count > cap)
  {
    count = cap;
  }
  if (!(v_scale > 0.0f))
  {
    v_scale = 0.0f;
  }
  if (v_scale > 1.0f)
  {
    v_scale = 1.0f;
  }
  v_top = path_get_v_max() * v_scale;

  /* Braking room.  The car is about one lookahead BEHIND the point it steers
   * at.  Into a FINAL goal it can roll until it is PATH_ARRIVE_MM from the goal,
   * so the room is (carrot -> goal) + lookahead - arrive; the goal point itself
   * gets no cap (the law brakes on the true distance).  At the end of a
   * horizon that is not the goal, the car stops when the last point comes
   * within the lookahead, so the room is just (carrot -> last point). */
  goal_end = ((ends_at_goal != 0U) && ((uint16_t)(start + count) == n)) ? 1U : 0U;
  extra = (goal_end != 0U) ? (PATH_LOOKAHEAD_MM - PATH_ARRIVE_MM) : 0.0f;

  /* Walk backwards so the braking distance to the last emitted point is known
   * at every point. */
  for (j = count; j > 0U; j--)
  {
    uint16_t idx = (uint16_t)(start + j - 1U);
    float v;

    float step = 0.0f;
    if (j < count)
    {
      float dx = (float)(p[idx + 1U].x_mm - p[idx].x_mm);
      float dy = (float)(p[idx + 1U].y_mm - p[idx].y_mm);
      step = sqrtf(dx * dx + dy * dy);
      to_end += step;
    }
    v = fminf(v_top, sqrtf(2.0f * PATH_DECEL_MM_S2 * (to_end + extra)));
    if (psm_turn_at(p, n, idx) ||
        (idx + 1U < n && psm_turn_at(p, n, (uint16_t)(idx + 1U))))
    {
      v = fminf(v, 0.5f * path_get_v_max());
    }
    if (j < count)
    {
      v = fminf(v, sqrtf(next_cap * next_cap + 2.0f * PATH_DECEL_MM_S2 * step));
    }
    next_cap = v;

    out[j - 1U].x_mm = p[idx].x_mm;
    out[j - 1U].y_mm = p[idx].y_mm;
    out[j - 1U].flags = (uint8_t)PATH_FLAG_PURSUIT;
    out[j - 1U].v_cap = path_vcap_encode(v);
    out[j - 1U].index = idx;
  }
  if (goal_end != 0U)
  {
    out[count - 1U].flags = (uint8_t)PATH_FLAG_FINAL;
    out[count - 1U].v_cap = (v_scale < 1.0f) ? path_vcap_encode(v_top) : 0U;
  }
  return count;
}
