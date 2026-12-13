/* =============================================================================
 * test_imu_gap.c - IMU short-gap compensation, IMU_GAP_FILL = 1.
 *
 * Runs the production imu.c, pose.c, sensor_filter.c, imu_gap.c and ogm.c;
 * only time, encoder counts and the I2C register transport are mocked
 * (imu_gap_mock.h, same approach as test_imu_fault.c).
 *
 * Expected values are recomputed in the test with the same float expressions
 * the firmware uses (dt = cycles / SystemCoreClock, the median-3 gyro filter,
 * the boot bias), so "the normal path is unchanged" and "the trapezoid replaced
 * the step" are checked against the exact formulas (to float rounding; the
 * bit-exact OFF/ON identity is imu_gap_trace.c's job).
 *
 * The OFF build is covered separately: the shared suite (run_tests.cmd) and
 * imu_gap_trace.c, which must print identical traces with the switch off and
 * on for continuous sampling and identical IMU health under faults.
 * ========================================================================== */
#if !IMU_GAP_FILL
#error "test_imu_gap.c needs -DIMU_GAP_FILL=1"
#endif

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "imu.h"
#include "pose.h"
#include "imu_gap.h"
#include "ogm.h"
#include "sensor_filter.h"
#include "angle_wrap.h"
#include "imu_gap_mock.h"

#define SENS        32.8f          /* IMU_GYRO_SENS in imu.c */
#define CYC_PER_MS  (SystemCoreClock / 1000U)

static unsigned checks;
static unsigned failures;
static const char *section = "";

static void check(int condition, const char *message)
{
  checks++;
  if (!condition)
  {
    failures++;
    printf("FAIL [%s] %s (tick=%lu)\n", section, message, (unsigned long)mock_tick);
  }
}

static void begin(const char *name)
{
  section = name;
  printf("--- %s\n", name);
}

static float adiff(float a, float b) { return remainderf(a - b, 360.0f); }
static int near(float a, float b, float tol) { return fabsf(adiff(a, b)) <= tol; }

/* ---- reference replica of the gyro filter (wheels always moving) -------- */
static int16_t ref_hist[3];
static unsigned ref_n;
static float ref_bias;
static float ref_last[3];      /* last three reference rates, oldest first */
static unsigned ref_last_n;

static int16_t med3i(int16_t a, int16_t b, int16_t c)
{
  if (a > b) { int16_t t = a; a = b; b = t; }
  if (b > c) { int16_t t = b; b = c; c = t; }
  if (a > b) { int16_t t = a; a = b; b = t; }
  return b;
}

static float ref_rate(int16_t raw)
{
  int16_t m;
  float meas;
  float rate;

  ref_hist[0] = ref_hist[1];
  ref_hist[1] = ref_hist[2];
  ref_hist[2] = raw;
  if (ref_n < 3U) { ref_n++; }
  m = (ref_n < 3U) ? raw : med3i(ref_hist[0], ref_hist[1], ref_hist[2]);
  meas = (float)m / SENS;
  rate = meas - ref_bias;
  ref_last[0] = ref_last[1];
  ref_last[1] = ref_last[2];
  ref_last[2] = rate;
  if (ref_last_n < 3U) { ref_last_n++; }
  return rate;
}

static float dt_of(uint32_t cycles) { return (float)cycles / (float)SystemCoreClock; }
static int16_t raw_of(float dps, int16_t bias_raw) { return (int16_t)(lroundf(dps * SENS) + bias_raw); }

/* ---- sampling helpers ------------------------------------------------------ */
typedef enum { S_OK, S_FAIL, S_SAT } kind_t;

static float   last_rate;       /* reference rate of the last valid sample */
static int16_t cur_bias_raw;

/* One IMU attempt after `ms`, then one Pose update, like the two 10 ms tasks. */
static int step(kind_t kind, float dps, uint32_t ms)
{
  int16_t raw = raw_of(dps, cur_bias_raw);
  uint32_t reads = mock_reads;
  int rc;

  mock_advance_ms(ms);
  mock_data_fault = (kind == S_FAIL) ? 1U : 0U;
  mock_gyro = (kind == S_SAT) ? (int16_t)32767 : raw;
  rc = imu_sample_once();
  check(mock_reads == reads + 1U, "exactly one I2C read per sample attempt");
  if (kind == S_OK)
  {
    last_rate = ref_rate(raw);
  }
  mock_data_fault = 0U;
  pose_update(ms);
  return rc;
}

static void boot(uint32_t tick0, uint32_t cyc0, int16_t bias_raw)
{
  float accum = 0.0f;

  mock_tick = tick0;
  host_dwt.CYCCNT = cyc0;
  mock_data_fault = 0U;
  mock_bus_stuck = 0U;
  mock_wheel_l = 5;
  mock_wheel_r = 5;
  mock_gyro = bias_raw;
  cur_bias_raw = bias_raw;
  check(imu_init() == 0, "boot init");
  check(imu_gap_live_set_enabled(0) && imu_gap_live_set_enabled(1), "enable compensation");
  for (unsigned i = 0; i < 200U; i++) { accum += (float)bias_raw; }
  ref_bias = (accum / 200.0f) / SENS;
  memset(ref_hist, 0, sizeof(ref_hist));
  ref_n = 0U;
  ref_last_n = 0U;
  pose_init();
  pose_reset();          /* clean offsets; the zero is consumed by sample 1 */
}

/* Boot plus `n` valid samples along a ramp, so consecutive filtered rates
 * differ (the median-3 lags the raw value by one sample). */
static void warm(unsigned n, float dps0, float step_dps)
{
  for (unsigned i = 0; i < n; i++)
  {
    (void)step(S_OK, dps0 + step_dps * (float)i, 10U);
  }
}

static float imu_heading(void)
{
  imu_sample_t s;
  imu_get(&s);
  return s.heading_deg;
}

static pose_t pose_now(void)
{
  pose_t p;
  pose_get(&p);
  return p;
}

static float ref_median(void)
{
  float a = ref_last[0], b = ref_last[1], c = ref_last[2];
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { float t = b; b = c; c = t; }
  if (a > b) { float t = a; a = b; b = t; }
  return b;
}

/* ========================================================================== */
/* 1. normal continuous sampling: the original integration path              */
/* ========================================================================== */
static void test_normal(void)
{
  float expect = 0.0f;
  imu_gap_stats_t gs;
  int exact = 1;
  int src_ok = 1;
  int map_ok = 1;

  begin("normal continuous sampling");
  boot(1000U, 12345U, 40);
  for (unsigned i = 0; i < 400U; i++)
  {
    float dps = 300.0f * sinf((float)i * 0.05f) + ((i % 7U) == 0U ? 25.0f : 0.0f);
    uint32_t ms = 10U + (i % 3U);          /* 10..12 ms, all on time */

    (void)step(S_OK, dps, ms);
    if (i == 0U) { expect = 0.0f; }        /* the pending zero lands here */
    expect = angle_wrap180_cc(expect + last_rate * dt_of(ms * CYC_PER_MS));
    if (!near(imu_heading(), expect, 1e-4f)) { exact = 0; }
    if (i >= 4U)
    {
      if (pose_now().heading_src != 0U) { src_ok = 0; }
      if (imu_gap_live_map_ok() == 0U) { map_ok = 0; }
    }
  }
  check(exact, "every heading follows heading += rate * dt (original path; bit-exact OFF/ON "
               "identity is proven by imu_gap_trace)");
  check(src_ok, "pose heading source stays gyro (0)");
  check(map_ok, "the gap gate never pauses the map");
  imu_gap_live_stats(&gs);
  check(gs.misses == 0U && gs.gaps == 0U && gs.filled == 0U && gs.long_gaps == 0U &&
        gs.unfilled == 0U && gs.invalid == 0U, "no gap activity without missing samples");
  check(imu_ready() != 0U, "IMU ready");
}

/* ========================================================================== */
/* 2. single missed frame: prediction, trapezoid, no double integration      */
/* ========================================================================== */
static void test_single_miss(void)
{
  imu_sample_t s;
  imu_stats_t st0;
  imu_stats_t st1;
  imu_gap_view_t v;
  imu_gap_stats_t gs;
  pose_t p0;
  pose_t p1;
  float h0;
  float w_last;
  float pred;
  float fill;
  float h1;
  uint32_t t_gap_pose;

  begin("single missed frame");
  boot(5000U, 777U, 0);
  warm(8U, 50.0f, 10.0f);
  h0 = imu_heading();
  w_last = last_rate;
  p0 = pose_now();
  imu_get_stats(&st0);

  check(step(S_FAIL, 0.0f, 10U) == -2, "read failure reported as before");
  imu_get(&s);
  imu_get_stats(&st1);
  check(s.heading_deg == h0, "confirmed heading untouched by the miss");
  check(s.valid == 1U && imu_ready() != 0U, "one miss leaves the confirmed stream usable (baseline)");
  check(st1.samples == st0.samples && st1.errors == st0.errors + 1U,
        "real-sample counters: no sample counted, one error counted");
  imu_gap_live_view(&v);
  pred = angle_wrap180_cc(h0 + ref_median() * dt_of(10U * CYC_PER_MS));
  check(v.open == 1U && v.predicting == 1U, "miss with 3 valid rates: prediction available");
  check(near(v.heading_deg, pred, 1e-5f), "prediction = confirmed + median3 * elapsed");
  p1 = pose_now();
  t_gap_pose = p1.stamp_ms;
  check(p1.heading_src == IMU_GAP_POSE_SRC, "pose marks the gap heading (src 2)");
  check(near(adiff(p1.heading_deg, p0.heading_deg), adiff(pred, h0), 1e-3f),
        "pose heading follows the prediction, not the wheels");
  check(imu_gap_live_map_ok() == 0U, "OGM writes paused while extrapolating");
  {
    pose_t tmp;
    check(pose_get_at(t_gap_pose, &tmp) == 0, "history entry inside the gap is not usable");
    check(pose_get_at(t_gap_pose - 5U, &tmp) == 0,
          "no interpolation from a trusted entry into the gap entry");
  }

  check(step(S_OK, 50.0f + 10.0f * 8.0f, 10U) == 0, "recovery sample read");
  h1 = imu_heading();
  fill = 0.5f * (w_last + last_rate) * dt_of(20U * CYC_PER_MS);
  check(near(h1, angle_wrap180_cc(h0 + fill), 1e-5f), "recovery adds exactly one trapezoid over 20 ms");
  check(!near(h1, angle_wrap180_cc(h0 + last_rate * dt_of(20U * CYC_PER_MS)), 0.01f),
        "not the baseline rectangle");
  check(!near(h1, angle_wrap180_cc(h0 + fill + last_rate * dt_of(10U * CYC_PER_MS)), 0.01f),
        "not trapezoid plus the normal step (no double integration)");
  imu_gap_live_view(&v);
  imu_gap_live_stats(&gs);
  check(v.open == 0U && gs.filled == 1U && gs.gaps == 1U, "gap closed by the trapezoid");
  check(pose_now().heading_src == 0U, "pose back on the gyro");
  check(imu_gap_live_map_ok() == 1U, "map gate reopens after the short gap");

  h0 = h1;
  (void)step(S_OK, 50.0f + 10.0f * 9.0f, 10U);
  check(near(imu_heading(), angle_wrap180_cc(h0 + last_rate * dt_of(10U * CYC_PER_MS)), 1e-4f),
        "next sample integrates only its own 10 ms (original path)");
}

/* ========================================================================== */
/* 3. exactly 50 ms                                                            */
/* ========================================================================== */
static void test_exactly_50(void)
{
  imu_gap_view_t v;
  imu_gap_stats_t gs;
  float h0;
  float w_last;
  float med;

  begin("exactly 50 ms: filled");
  boot(9000U, 4242U, 0);
  warm(8U, -80.0f, 7.0f);
  h0 = imu_heading();
  w_last = last_rate;
  med = ref_median();
  for (unsigned k = 1U; k <= 4U; k++)
  {
    (void)step(S_FAIL, 0.0f, 10U);
    imu_gap_live_view(&v);
    check(v.predicting == 1U && near(v.heading_deg,
          angle_wrap180_cc(h0 + med * dt_of(10U * k * CYC_PER_MS)), 1e-5f),
          "prediction recomputed from the confirmed angle at each miss");
    check(imu_heading() == h0, "prediction never accumulated into the confirmed angle");
  }
  (void)step(S_OK, -80.0f + 7.0f * 8.0f, 10U);     /* 50 ms after the last valid */
  check(near(imu_heading(), angle_wrap180_cc(h0 + 0.5f * (w_last + last_rate) *
             dt_of(50U * CYC_PER_MS)), 1e-5f), "recovery at exactly 50 ms is filled");
  imu_gap_live_stats(&gs);
  check(gs.filled == 1U && gs.long_gaps == 0U && imu_gap_live_map_ok() == 1U,
        "no long-gap latch at exactly 50 ms");

  begin("exactly 50 ms: prediction allowed, one cycle more is not");
  boot(9000U, 4242U, 0);
  warm(8U, -80.0f, 7.0f);
  h0 = imu_heading();
  med = ref_median();
  for (unsigned k = 1U; k <= 5U; k++)
  {
    (void)step(S_FAIL, 0.0f, 10U);
  }
  imu_gap_live_view(&v);
  check(v.predicting == 1U && v.long_gap == 0U &&
        near(v.heading_deg, angle_wrap180_cc(h0 + med * dt_of(50U * CYC_PER_MS)), 1e-5f),
        "prediction at exactly 50 ms");
  host_dwt.CYCCNT += 1U;                              /* 50 ms + 1 cycle, same HAL tick */
  imu_gap_live_view(&v);
  check(v.predicting == 0U && v.long_gap == 1U && v.heading_deg == h0,
        "50 ms + 1 cycle: no extrapolation, the confirmed angle is held");
  check(imu_gap_live_map_ok() == 0U, "map paused");
  (void)step(S_OK, -80.0f + 7.0f * 8.0f, 0U);        /* recovery at 50 ms + 1 cycle */
  check(imu_heading() == h0, "recovery after 50 ms + 1 cycle adds nothing (no long interpolation)");
  imu_gap_live_stats(&gs);
  check(gs.long_gaps == 1U && gs.filled == 0U, "counted as a long gap");
}

/* ========================================================================== */
/* 4. more than 50 ms: lost angle stays lost, map latched until realign/zero  */
/* ========================================================================== */
static void test_long_gap(void)
{
  imu_gap_view_t v;
  imu_gap_stats_t gs;
  pose_t p0;
  pose_t p;
  float h0;
  float h;

  begin("over 50 ms");
  boot(20000U, 99U, 0);
  warm(8U, 120.0f, 5.0f);
  h0 = imu_heading();
  p0 = pose_now();
  for (unsigned k = 1U; k <= 6U; k++)
  {
    (void)step(S_FAIL, 0.0f, 10U);
    imu_gap_live_view(&v);
    if (k <= 5U)
    {
      check(v.predicting == 1U, "predicting up to 50 ms");
    }
  }
  check(v.predicting == 0U && v.long_gap == 1U && v.map_untrusted == 1U,
        "60 ms: prediction withdrawn, map heading latched untrusted");
  p = pose_now();
  check(p.heading_src == IMU_GAP_POSE_SRC && near(p.heading_deg, p0.heading_deg, 1e-4f),
        "pose holds the last confirmed heading (no extrapolation, no wheels)");
  (void)step(S_OK, 160.0f, 10U);                      /* 70 ms gap */
  check(imu_heading() == h0, "recovery after 70 ms adds nothing: no fill, no rectangle");
  imu_gap_live_stats(&gs);
  check(gs.long_gaps == 1U && gs.filled == 0U, "one long gap");
  h = imu_heading();
  for (unsigned k = 0; k < 20U; k++)
  {
    (void)step(S_OK, 160.0f, 10U);
    h = angle_wrap180_cc(h + last_rate * dt_of(10U * CYC_PER_MS));
  }
  check(near(imu_heading(), h, 1e-4f), "later samples integrate normally; the lost angle is never added back");
  check(imu_ready() != 0U && pose_now().heading_src == 0U, "IMU healthy again");
  check(imu_gap_live_map_ok() == 0U, "fresh samples do not restore map trust");

  pose_correct(3.0f, -2.0f, 1.5f);                    /* the ICP APPLY path */
  (void)step(S_OK, 160.0f, 10U);
  check(imu_gap_live_map_ok() == 0U, "an ICP correction does not restore map trust");

  {
    pose_t fix = { .x_mm = 100.0f, .y_mm = 200.0f, .heading_deg = 90.0f };

    check(pose_reanchor(&fix) == 1, "explicit realignment accepted");
    check(imu_gap_live_map_ok() == 0U, "trust is restored by the IMU task, not before");
    (void)step(S_OK, 160.0f, 10U);
    check(imu_gap_live_map_ok() == 1U, "explicit realignment restores map trust");
  }

  begin("over 50 ms, then zero (clear map + restart)");
  for (unsigned k = 1U; k <= 7U; k++) { (void)step(S_FAIL, 0.0f, 10U); }
  (void)step(S_OK, 160.0f, 10U);
  check(imu_gap_live_map_ok() == 0U, "second long gap latched");
  pose_reset();
  (void)step(S_OK, 160.0f, 10U);
  check(imu_gap_live_map_ok() == 1U, "zero restores map trust");
  imu_gap_live_stats(&gs);
  check(gs.trust_restores == 2U, "two restores: realign and zero");
}

/* ========================================================================== */
/* 5. time and angle wrap                                                      */
/* ========================================================================== */
static void test_wrap(void)
{
  imu_gap_view_t v;
  uint32_t boot_ms;
  uint32_t t_gap;
  uint32_t c_gap;
  float h0;
  float w_last;
  float med;
  pose_t p0;
  pose_t p;
  const unsigned warm_n = 59U;            /* 300 dps * 10 ms * 59 = ~177 deg */

  begin("time and angle wrap");
  /* Measure how long boot + warm-up take, then boot again so the gap starts
   * 15 ms before both the HAL tick and DWT wrap. */
  boot(0U, 0U, 0);
  warm(warm_n, 300.0f, 0.0f);
  boot_ms = mock_tick;
  t_gap = UINT32_MAX - 14U;                          /* last valid sample tick */
  c_gap = 0U - (15U * CYC_PER_MS);                   /* DWT 15 ms before wrap */
  boot(t_gap - boot_ms, c_gap - boot_ms * CYC_PER_MS, 0);
  warm(warm_n, 300.0f, 0.0f);
  check(mock_tick == t_gap && host_dwt.CYCCNT == c_gap, "gap starts 15 ms before both wraps");
  h0 = imu_heading();
  check(h0 > 170.0f && h0 < 180.0f, "heading just below +180");
  w_last = last_rate;
  med = ref_median();
  p0 = pose_now();

  for (unsigned k = 1U; k <= 3U; k++)
  {
    (void)step(S_FAIL, 0.0f, 10U);
  }
  check(mock_tick < 100U && host_dwt.CYCCNT < 100U * CYC_PER_MS, "both counters wrapped");
  imu_gap_live_view(&v);
  check(v.predicting == 1U && v.long_gap == 0U, "30 ms across the wrap is a short gap");
  check(v.heading_deg < 0.0f && near(v.heading_deg, h0 + med * dt_of(30U * CYC_PER_MS), 1e-4f),
        "prediction crosses +180 into the negative range continuously");
  p = pose_now();
  check(near(adiff(p.heading_deg, p0.heading_deg), med * dt_of(30U * CYC_PER_MS), 1e-3f),
        "pose turns by the short way across +-180");
  check(imu_stale() == 0U && imu_nav_stop_due() == 0U, "health timers wrap-safe");

  (void)step(S_OK, 300.0f, 10U);
  check(near(imu_heading(), h0 + 0.5f * (w_last + last_rate) * dt_of(40U * CYC_PER_MS), 1e-4f) &&
        imu_heading() < 0.0f, "trapezoid across both wraps, heading wrapped");
  check(imu_gap_live_map_ok() == 1U, "gap closed");
}

/* ========================================================================== */
/* 6. beams: only after the recovery point, never across an untrusted span     */
/* ========================================================================== */
#define BINS 360U
static uint16_t s_dist[BINS];
static uint32_t s_age[BINS];
static uint8_t  s_ret[BINS];

static void put_beams(uint16_t first, uint32_t stamp, uint32_t scan_ms)
{
  for (uint16_t b = first; b < (uint16_t)(first + 4U); b++)
  {
    s_dist[b] = 1000U;
    s_ret[b] = SCAN_RETURN;
    s_age[b] = scan_ms - stamp;
  }
}

static uint32_t rays_with(ogm_pose_lookup_fn lookup, const pose_t *p, uint32_t scan_ms)
{
  ogm_config_t cfg;
  ogm_stats_t st;

  ogm_init();
  cfg.window.min_x_mm = -2000;
  cfg.window.min_y_mm = -2000;
  cfg.window.cols = OGM_MAX_COLS;
  cfg.window.rows = OGM_MAX_ROWS;
  cfg.lidar_cw = 1U;
  check(ogm_begin(&cfg) == 0, "window configured");
  ogm_update_sliced_deskewed(p, s_dist, s_age, s_ret, scan_ms, 0U, 1U, lookup);
  ogm_get_stats(&st);
  return st.rays;
}

static void test_beams(void)
{
  uint32_t t0;
  uint32_t t_rec;
  uint32_t scan_ms;
  pose_t p;
  uint32_t base_rays;
  uint32_t gap_rays;

  begin("old beams are not mapped");
  boot(30000U, 5U, 0);
  warm(12U, 20.0f, 3.0f);
  t0 = mock_tick;
  (void)step(S_FAIL, 0.0f, 10U);
  check(imu_gap_live_map_ok() == 0U, "write gate closed during the gap");
  (void)step(S_FAIL, 0.0f, 10U);
  (void)step(S_OK, 60.0f, 10U);
  t_rec = mock_tick;
  (void)step(S_OK, 60.0f, 10U);
  (void)step(S_OK, 60.0f, 10U);
  scan_ms = mock_tick;
  check(imu_gap_live_map_ok() == 1U, "write gate open again after the short gap");

  memset(s_dist, 0, sizeof(s_dist));
  memset(s_age, 0, sizeof(s_age));
  memset(s_ret, 0, sizeof(s_ret));
  put_beams(0U, t0 - 5U, scan_ms);      /* a : before the gap             */
  put_beams(10U, t0 + 15U, scan_ms);    /* b : inside the gap             */
  put_beams(20U, t0 + 5U, scan_ms);     /* b2: trusted entry -> gap entry */
  put_beams(30U, t_rec, scan_ms);       /* c : the recovery tick itself   */
  put_beams(40U, t_rec + 15U, scan_ms); /* d : after the recovery point   */
  pose_get(&p);

  base_rays = rays_with(pose_get_at, &p, scan_ms);
  gap_rays = rays_with(pose_get_at_gap, &p, scan_ms);
  printf("rays: baseline lookup %lu, gap lookup %lu\n",
         (unsigned long)base_rays, (unsigned long)gap_rays);
  check(base_rays == 12U, "baseline lookup already refuses beams inside / bordering the gap (a, c, d mapped)");
  check(gap_rays == 4U, "gap lookup maps only beams acquired after the recovery point (d)");
  {
    pose_t tmp;
    check(pose_get_at_gap(t0 - 5U, &tmp) == 0 && pose_get_at(t0 - 5U, &tmp) != 0,
          "a pre-gap beam is refused after the gap although its pose exists");
    check(pose_get_at_gap(t_rec + 15U, &tmp) != 0, "a post-recovery beam gets its pose");
  }

  /* The ogm stamp-dedupe is per bin: a refused beam is not retried with a later
   * (current) pose. */
  {
    ogm_stats_t st;
    ogm_update_sliced_deskewed(&p, s_dist, s_age, s_ret, scan_ms, 0U, 1U, pose_get_at_gap);
    ogm_get_stats(&st);
    check(st.rays == 4U, "a refused beam is never projected later with the current pose");
  }
}

/* ========================================================================== */
/* 7. real IMU loss still triggers the existing stop                           */
/* ========================================================================== */
static void test_real_loss(void)
{
  imu_stats_t st0;
  imu_stats_t st1;
  imu_gap_view_t v;
  pose_stats_t ps0;
  pose_stats_t ps1;
  uint32_t t0;
  uint32_t delay0;
  unsigned attempts = 0U;
  unsigned stale_updates = 0U;

  begin("real IMU loss: existing stale / stop thresholds");
  boot(40000U, 31U, 0);
  warm(10U, 30.0f, 0.0f);
  t0 = mock_tick;
  imu_get_stats(&st0);
  pose_get_stats(&ps0);
  delay0 = mock_delay_ms;

  for (unsigned k = 1U; k <= 9U; k++)
  {
    (void)step(S_FAIL, 0.0f, 10U);
    attempts++;
    imu_gap_live_view(&v);
    check(v.predicting == ((k <= 5U) ? 1U : 0U), "prediction only within 50 ms");
  }
  mock_advance_ms(9U);                                   /* t0 + 99 */
  check(imu_stale() == 0U && imu_ready() != 0U, "99 ms: still fresh (baseline)");
  mock_advance_ms(1U);                                   /* t0 + 100 */
  check(imu_stale() != 0U && imu_ready() == 0U, "100 ms: stale, not ready (baseline)");
  check(imu_nav_stop_due() == 0U, "100 ms: navigation may still continue (baseline)");
  mock_data_fault = 1U;
  (void)imu_sample_once();
  attempts++;
  mock_data_fault = 0U;
  pose_update(10U);
  stale_updates++;
  for (unsigned k = 11U; k <= 14U; k++)
  {
    (void)step(S_FAIL, 0.0f, 10U);
    attempts++;
    stale_updates++;
  }
  mock_advance_ms(9U);                                   /* t0 + 149 */
  check(imu_nav_stop_due() == 0U, "149 ms: no stop yet (baseline)");
  mock_advance_ms(1U);                                   /* t0 + 150 */
  check(imu_nav_stop_due() != 0U, "150 ms: the existing navigation stop is due");
  check(mock_tick == t0 + 150U, "timeline");

  imu_get_stats(&st1);
  pose_get_stats(&ps1);
  check(st1.samples == st0.samples, "no sample counted while the sensor is gone");
  check(st1.errors == st0.errors + attempts, "every failed read counted once");
  check(ps1.imu_missing == ps0.imu_missing + stale_updates,
        "pose keeps the baseline imu_missing count once the IMU is stale");
  check(pose_now().heading_src == IMU_GAP_POSE_SRC, "heading held, not wheel-bridged, in the gap");
  check(imu_gap_live_map_ok() == 0U, "map latched untrusted");
  check(mock_delay_ms == delay0, "no blocking wait added to sampling");

  begin("stuck bus: one bounded read per attempt, no re-read");
  {
    uint32_t reads0 = mock_reads;
    mock_bus_stuck = 1U;
    for (unsigned k = 0; k < 5U; k++)
    {
      check(imu_sample_once() == -2, "stuck bus reported as a failed sample");
    }
    mock_bus_stuck = 0U;
    check(mock_reads == reads0 + 5U, "one I2C transaction per attempt");
    check(imu_nav_stop_due() != 0U && imu_ready() == 0U, "still stopped and not ready");
  }
}

/* ========================================================================== */
/* 8. restart / cancel / zero clear the previous compensation                  */
/* ========================================================================== */
static void test_segment_reset(void)
{
  imu_gap_view_t v;
  imu_gap_stats_t gs0;
  imu_gap_stats_t gs;
  float h0;
  pose_t p;

  begin("restart / cancel (STOP) end the compensation segment");
  boot(50000U, 8U, 0);
  warm(8U, 40.0f, 6.0f);
  h0 = imu_heading();
  (void)step(S_FAIL, 0.0f, 10U);
  imu_gap_live_view(&v);
  check(v.predicting == 1U, "prediction active before the STOP");
  imu_gap_live_stats(&gs0);
  imu_gap_live_end_segment();             /* what the IMU task does on STOP / run start */
  imu_gap_live_view(&v);
  imu_gap_live_stats(&gs);
  check(v.open == 1U && v.predicting == 0U && v.heading_deg == h0,
        "after the STOP the open gap is held, not extrapolated");
  check(gs.segment_ends == gs0.segment_ends + 1U, "segment end counted");
  (void)step(S_OK, 100.0f, 10U);
  imu_gap_live_stats(&gs);
  check(imu_heading() == h0, "the old segment's trapezoid is not applied after the STOP");
  check(gs.unfilled == 1U && gs.filled == 0U, "closed as unfilled");
  (void)step(S_FAIL, 0.0f, 10U);
  imu_gap_live_view(&v);
  check(v.predicting == 0U, "history restarts: one valid rate is not enough");
  (void)step(S_OK, 100.0f, 10U);
  (void)step(S_OK, 100.0f, 10U);
  (void)step(S_OK, 100.0f, 10U);
  (void)step(S_FAIL, 0.0f, 10U);
  imu_gap_live_view(&v);
  check(v.predicting == 1U, "three new valid rates enable prediction again");
  (void)step(S_OK, 100.0f, 10U);

  imu_gap_live_end_segment();             /* a run starts with no gap open */
  (void)step(S_FAIL, 0.0f, 10U);
  imu_gap_live_view(&v);
  check(v.open == 1U && v.predicting == 0U, "restart: no prediction from the previous run's rates");
  (void)step(S_OK, 100.0f, 10U);

  begin("zero (pose_reset) during a gap");
  warm(4U, 100.0f, 0.0f);
  (void)step(S_FAIL, 0.0f, 10U);
  imu_gap_live_view(&v);
  check(v.predicting == 1U, "prediction active before the zero");
  pose_reset();                           /* Pose task; the IMU task has not run yet */
  imu_gap_live_view(&v);
  check(v.predicting == 0U && v.heading_deg == 0.0f, "pending zero withholds the old prediction at once");
  pose_update(10U);
  p = pose_now();
  check(near(p.heading_deg, 90.0f, 1e-5f), "pose stays at the zeroed heading");
  (void)step(S_OK, 100.0f, 10U);          /* consumes the zero */
  check(imu_heading() == 0.0f, "the sample that ends the gap adds nothing in the new frame");
  imu_gap_live_view(&v);
  check(v.open == 0U && imu_gap_live_map_ok() == 1U, "new frame starts clean");
  (void)step(S_FAIL, 0.0f, 10U);
  imu_gap_live_view(&v);
  check(v.predicting == 0U, "zero cleared the rate history");
  (void)step(S_OK, 100.0f, 10U);
}

/* ========================================================================== */
/* 9. history: valid de-biased rates only; short history; saturation          */
/* ========================================================================== */
static void test_history_and_saturation(void)
{
  imu_gap_view_t v;
  imu_gap_stats_t gs;
  imu_sample_t s;
  pose_stats_t ps0;
  pose_stats_t ps1;
  pose_t p0;
  pose_t p1;
  float h0;
  float w_last;
  float med;

  begin("history holds de-biased rates");
  boot(60000U, 3U, 66);                   /* ~2 dps boot bias */
  warm(8U, 100.0f, 0.0f);                 /* raw = bias + 100 dps */
  h0 = imu_heading();
  (void)step(S_FAIL, 0.0f, 10U);
  imu_gap_live_view(&v);
  check(fabsf(ref_median() - 100.0f) < 0.01f, "reference: 100 dps after bias removal");
  check(near(v.heading_deg, h0 + ref_median() * dt_of(10U * CYC_PER_MS), 1e-5f),
        "prediction uses the de-biased rate");
  (void)step(S_OK, 100.0f, 10U);

  begin("history too short: no prediction");
  boot(70000U, 3U, 0);
  (void)step(S_OK, 60.0f, 10U);
  (void)step(S_OK, 70.0f, 10U);
  h0 = imu_heading();
  w_last = last_rate;
  (void)step(S_FAIL, 0.0f, 10U);
  imu_gap_live_view(&v);
  check(v.open == 1U && v.predicting == 0U && v.heading_deg == h0, "two valid rates: hold, no prediction");
  (void)step(S_OK, 80.0f, 10U);
  check(near(imu_heading(), h0 + 0.5f * (w_last + last_rate) * dt_of(20U * CYC_PER_MS), 1e-5f),
        "the trapezoid needs only the two gap ends");

  begin("clipped sample is a missing sample");
  boot(80000U, 3U, 0);
  warm(8U, 200.0f, 20.0f);
  h0 = imu_heading();
  w_last = last_rate;
  med = ref_median();
  p0 = pose_now();
  pose_get_stats(&ps0);
  mock_wheel_l = -50;                     /* the wheels claim a large turn */
  mock_wheel_r = 50;
  (void)step(S_SAT, 0.0f, 10U);
  imu_get(&s);
  check(s.saturated == 1U && s.valid == 1U, "baseline saturation flags unchanged");
  imu_gap_live_view(&v);
  check(v.open == 1U && v.predicting == 1U, "clipped sample opens a gap with prediction");
  p1 = pose_now();
  pose_get_stats(&ps1);
  check(p1.heading_src == IMU_GAP_POSE_SRC &&
        near(adiff(p1.heading_deg, p0.heading_deg), med * dt_of(10U * CYC_PER_MS), 1e-3f),
        "pose heading from the prediction, not from the wheel difference");
  {
    float wheel_dps = ((100.0f * BOARD_MM_PER_COUNT) / BOARD_TRACK_WIDTH_MM) * 57.2957795f / 0.01f;
    check(fabsf(p1.w_dps - wheel_dps) < 0.5f, "reported yaw rate is the wheels' measurement");
  }
  check(ps1.gyro_saturated == ps0.gyro_saturated + 1U, "baseline saturation counter kept");
  mock_wheel_l = 5;
  mock_wheel_r = 5;
  (void)step(S_OK, 400.0f, 10U);
  check(near(imu_heading(), h0 + 0.5f * (w_last + last_rate) * dt_of(20U * CYC_PER_MS), 1e-4f),
        "trapezoid from the last valid rate (clipped sample skipped)");
  check(imu_ready() == 0U, "health: clipping still clears the confirmation counter");
  imu_gap_live_stats(&gs);
  check(gs.filled == 1U, "filled once");

  begin("pose_reanchor refuses an open gap");
  boot(90000U, 3U, 0);
  warm(6U, 10.0f, 0.0f);
  (void)step(S_FAIL, 0.0f, 10U);
  {
    pose_t fix = { .x_mm = 1.0f, .y_mm = 2.0f, .heading_deg = 45.0f };
    check(pose_reanchor(&fix) == 0, "no realignment against a heading still being filled");
    (void)step(S_OK, 10.0f, 10U);
    check(pose_reanchor(&fix) == 1, "accepted once the gap is closed");
  }
}

/* ========================================================================== */
/* 10. pure module: invalid values, history isolation, DWT aliasing            */
/* ========================================================================== */
static void test_pure(void)
{
  imu_gap_t g;
  imu_gap_view_t v;
  float fill;
  const uint32_t hz = 180000000U;
  const uint32_t cpm = hz / 1000U;

  begin("pure: invalid values are missing samples");
  imu_gap_init(&g);
  check(imu_gap_on_sample(&g, 10.0f, 0U, 0U, hz, &fill) == IMU_GAP_STEP_NORMAL, "first");
  check(imu_gap_on_sample(&g, 20.0f, 10U * cpm, 10U, hz, &fill) == IMU_GAP_STEP_NORMAL, "second");
  check(imu_gap_on_sample(&g, 30.0f, 20U * cpm, 20U, hz, &fill) == IMU_GAP_STEP_NORMAL, "third");
  check(imu_gap_on_sample(&g, NAN, 30U * cpm, 30U, hz, &fill) == IMU_GAP_STEP_INVALID && fill == 0.0f,
        "NaN rate rejected");
  check(imu_gap_on_sample(&g, 1500.0f, 40U * cpm, 40U, hz, &fill) == IMU_GAP_STEP_INVALID,
        "rate beyond full scale rejected");
  check(imu_gap_on_sample(&g, INFINITY, 45U * cpm, 45U, hz, &fill) == IMU_GAP_STEP_INVALID,
        "infinite rate rejected");
  check(g.n == 3U && g.hist[0] == 10.0f && g.hist[1] == 20.0f && g.hist[2] == 30.0f,
        "invalid values never enter the history");
  imu_gap_view(&g, 5.0f, 1U, 45U * cpm, 45U, hz, &v);
  check(v.open == 1U && v.predicting == 1U &&
        near(v.heading_deg, 5.0f + 20.0f * 0.025f, 1e-5f), "median3 of 10/20/30 over 25 ms");
  check(g.n == 3U && g.hist[2] == 30.0f, "a prediction is never written into the history");
  check(imu_gap_on_sample(&g, 50.0f, 50U * cpm, 50U, hz, &fill) == IMU_GAP_STEP_FILLED &&
        near(fill, 0.5f * (30.0f + 50.0f) * 0.030f, 1e-6f), "trapezoid from the last VALID rate");
  check(g.hist[0] == 20.0f && g.hist[1] == 30.0f && g.hist[2] == 50.0f, "only real rates shift in");

  begin("pure: long outage cannot alias through the DWT wrap");
  imu_gap_init(&g);
  (void)imu_gap_on_sample(&g, 10.0f, 1000U, 100U, hz, &fill);
  imu_gap_on_miss(&g, 1000U + 10U * cpm, 110U, hz);
  /* 23.86 s later the 32-bit DWT difference looks like 10 ms again */
  check(imu_gap_on_sample(&g, 10.0f, 1000U + 20U * cpm, 100U + 23861U + 20U, hz, &fill) ==
        IMU_GAP_STEP_LONG && fill == 0.0f, "the HAL tick catches the long gap");
  check(g.map_untrusted == 1U, "latched");

  begin("pure: starved task (no miss seen) over 50 ms");
  imu_gap_init(&g);
  (void)imu_gap_on_sample(&g, 10.0f, 0U, 0U, hz, &fill);
  check(imu_gap_map_ok(&g, 51U * cpm, 51U, hz) == 0U, "map gate closes after 50 ms without a sample");
  check(imu_gap_beam_ok(&g, 30U, 51U * cpm, 51U, hz) == 0U, "beams after the last sample refused");
  check(imu_gap_beam_ok(&g, 0U, 51U * cpm, 51U, hz) == 1U, "beams up to the last sample still usable");
  check(imu_gap_on_sample(&g, 10.0f, 60U * cpm, 60U, hz, &fill) == IMU_GAP_STEP_LONG,
        "60 ms without a miss is still a long gap");

  begin("pure: recovery hold window and stamp wrap");
  imu_gap_init(&g);
  (void)imu_gap_on_sample(&g, 0.0f, 0U, UINT32_MAX - 20U, hz, &fill);
  imu_gap_on_miss(&g, 10U * cpm, UINT32_MAX - 10U, hz);
  (void)imu_gap_on_sample(&g, 0.0f, 20U * cpm, UINT32_MAX - 0U, hz, &fill);
  check(imu_gap_beam_ok(&g, UINT32_MAX - 1U, 25U * cpm, 4U, hz) == 0U, "before recovery (across wrap)");
  check(imu_gap_beam_ok(&g, UINT32_MAX, 25U * cpm, 4U, hz) == 0U, "at the recovery tick");
  check(imu_gap_beam_ok(&g, 2U, 25U * cpm, 4U, hz) == 1U, "after recovery (across wrap)");
  for (uint32_t k = 1U; k <= 200U; k++)
  {
    check(imu_gap_on_sample(&g, 0.0f, (20U + 10U * k) * cpm, UINT32_MAX + 10U * k, hz, &fill) ==
          IMU_GAP_STEP_NORMAL, "continuous samples after the recovery");
  }
  check(imu_gap_beam_ok(&g, UINT32_MAX - 1U, 2020U * cpm, UINT32_MAX + 2000U, hz) == 1U,
        "hold window expires (the map's own 250 ms staleness rule takes over)");
}

static void test_skipped_triggers(void)
{
  begin("TIM6 advances without a read attempt");
  boot(12000U, 100U, 0);
  htim6.Instance = TIM6;
  mock_gyro = 3200;
  for (unsigned i = 0; i < 4; ++i)
  {
    mock_advance_ms(10U);
    HAL_TIM_PeriodElapsedCallback(&htim6);
    check(imu_sample_triggered() == 0, "read TIM6 sample");
  }
  imu_gap_stats_t before, after;
  imu_gap_live_stats(&before);
  float confirmed = imu_heading();
  for (unsigned i = 0; i < 3; ++i)
  {
    mock_advance_ms(10U);
    HAL_TIM_PeriodElapsedCallback(&htim6);
  }
  check(imu_sample_triggered() == 0, "read next available trigger");
  imu_gap_live_stats(&after);
  check(after.filled == before.filled + 1U, "sequence jump opens and fills one gap");
  check(near(adiff(imu_heading(), confirmed), (3200.0f / SENS) * 0.03f, 1e-4f),
        "integrates the measured 30 ms interval exactly once");
  mock_advance_ms(10U);
  HAL_TIM_PeriodElapsedCallback(&htim6);
  check(imu_sample_triggered() == 0, "read sequential trigger");
  imu_gap_live_stats(&before);
  check(before.filled == after.filled, "sequential reading does not refill the gap");
}

int main(void)
{
  check(!imu_gap_live_enabled(), "runtime feature defaults off");
  test_skipped_triggers();
  test_normal();
  test_single_miss();
  test_exactly_50();
  test_long_gap();
  test_wrap();
  test_beams();
  test_real_loss();
  test_segment_reset();
  test_history_and_saturation();
  test_pure();
  printf("\nIMU gap fill (ON): %u checks, %u failures\n", checks, failures);
  return failures != 0U;
}
