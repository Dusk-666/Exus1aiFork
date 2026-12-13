/* =============================================================================
 * imu_gap_trace.c - the same deterministic run, built twice:
 *     gcc ... imu_gap_trace.c imu.c pose.c sensor_filter.c [imu_gap.c]
 *     once with the default (IMU_GAP_FILL = 0), once with -DIMU_GAP_FILL=1.
 * The two outputs must be IDENTICAL (run_imu_gap_tests.cmd compares them).
 *
 * Section A - continuous sampling, no sample missing: every IMU heading and
 *   every pose field (x, y, heading, v, w, source, stamp) is hashed bit for
 *   bit.  Proves "switch on, no gap -> the original integration path".
 * Section B - read failures, clipped samples, 10..200 ms outages and a stuck
 *   bus: only the IMU HEALTH is hashed (ready / stale / nav-stop / valid /
 *   saturated, every imu_stats_t counter, the pose's imu_missing and
 *   gyro_saturated counters, wheel totals, I2C reads, blocking waits).
 *   Headings differ by design in gaps; health must not.  Proves "the gap fill
 *   never touches real-sample timestamps, valid-frame counts or health
 *   counters, and cannot hide a lost IMU".
 * ========================================================================== */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "imu.h"
#include "pose.h"
#include "imu_gap_mock.h"

static uint64_t s_hash = 1469598103934665603ULL;
static uint32_t s_lcg = 12345U;

static void mix(const void *p, size_t n)
{
  const uint8_t *b = (const uint8_t *)p;
  for (size_t i = 0; i < n; i++)
  {
    s_hash ^= b[i];
    s_hash *= 1099511628211ULL;
  }
}
static void mixu(uint32_t u) { mix(&u, sizeof(u)); }
static void mixf(float f) { uint32_t u; memcpy(&u, &f, sizeof(u)); mixu(u); }

static uint32_t rnd(void)
{
  s_lcg = s_lcg * 1664525U + 1013904223U;
  return s_lcg >> 8;
}

static void attempt(int16_t raw, uint8_t fail, uint8_t stuck, uint32_t ms)
{
  mock_advance_ms(ms);
  mock_gyro = raw;
  mock_data_fault = fail;
  mock_bus_stuck = stuck;
  (void)imu_sample_once();
  mock_data_fault = 0U;
  mock_bus_stuck = 0U;
  pose_update(ms);
}

static void mix_health(void)
{
  imu_sample_t s;
  imu_stats_t st;
  pose_stats_t ps;

  imu_get(&s);
  imu_get_stats(&st);
  pose_get_stats(&ps);
  mixu(imu_ready());
  mixu(imu_stale());
  mixu(imu_nav_stop_due());
  mixu(s.valid);
  mixu(s.saturated);
  mixf(s.gz_dps);
  mix(&st, sizeof(st));
  mixu(ps.updates);
  mixu(ps.imu_missing);
  mixu(ps.gyro_saturated);
  mixf(ps.left_mm);
  mixf(ps.right_mm);
  mixf(ps.odo_mm);
  mixu(mock_reads);
  mixu(mock_delay_ms);
  mixu(mock_tick);
}

int main(void)
{
  float phase = 0.0f;

  mock_tick = 100U;
  host_dwt.CYCCNT = 7U;
  mock_gyro = 25;
  mock_wheel_l = 3;
  mock_wheel_r = 4;
  if (imu_init() != 0)
  {
    printf("init failed\n");
    return 1;
  }
  pose_init();
  pose_reset();

  /* ---- A: continuous, on-time sampling (8..14 ms), still periods for ZUPT */
  for (uint32_t i = 0; i < 5000U; i++)
  {
    pose_t p;
    imu_sample_t s;
    int16_t raw;
    uint8_t still = ((i % 1000U) >= 700U && (i % 1000U) < 820U) ? 1U : 0U;

    phase += 0.013f + (float)(rnd() % 100U) * 0.0001f;
    if (still)
    {
      raw = (int16_t)(25 + (int32_t)(rnd() % 41U) - 20);
      mock_wheel_l = 0;
      mock_wheel_r = 0;
    }
    else
    {
      raw = (int16_t)(25.0f + 24000.0f * sinf(phase) + (float)((int32_t)(rnd() % 801U) - 400));
      mock_wheel_l = (int16_t)(rnd() % 40U) - 10;
      mock_wheel_r = (int16_t)(rnd() % 40U) - 10;
    }
    if ((i % 97U) == 0U)
    {
      raw = (int16_t)(raw + 6000);        /* one-sample spike for the median */
    }
    attempt(raw, 0U, 0U, 8U + (rnd() % 7U));
    imu_get(&s);
    pose_get(&p);
    mixf(s.heading_deg);
    mix(&p, sizeof(p));
    mix_health();
    if (((i + 1U) % 1000U) == 0U)
    {
      printf("A %4lu heading %+.6f pose %+.3f %+.3f %+.6f src %u hash %016llx\n",
             (unsigned long)(i + 1U), (double)s.heading_deg, (double)p.x_mm, (double)p.y_mm,
             (double)p.heading_deg, (unsigned)p.heading_src, (unsigned long long)s_hash);
    }
  }

  /* ---- B: faults; only health is hashed --------------------------------- */
  s_hash = 1469598103934665603ULL;
  mock_wheel_l = 6;
  mock_wheel_r = 6;
  for (uint32_t i = 0; i < 6000U; i++)
  {
    uint32_t r = rnd() % 1000U;
    int16_t raw = (int16_t)(25 + (int32_t)(rnd() % 20001U) - 10000);
    uint32_t outage = 0U;

    if (r < 60U)        { outage = 1U; }
    else if (r < 80U)   { outage = 2U; }
    else if (r < 88U)   { outage = 5U; }    /* 50 ms */
    else if (r < 94U)   { outage = 6U; }    /* 60 ms */
    else if (r < 97U)   { outage = 12U; }   /* 120 ms: stale */
    else if (r < 99U)   { outage = 20U; }   /* 200 ms: nav stop */
    else                { outage = 0U; }

    if (r >= 990U)
    {
      /* clipped samples, one to three in a row */
      uint32_t n = 1U + (rnd() % 3U);
      for (uint32_t k = 0; k < n; k++)
      {
        attempt((k & 1U) ? (int16_t)-32768 : (int16_t)32767, 0U, 0U, 10U);
        mix_health();
      }
    }
    else if ((r >= 985U) && (r < 990U))
    {
      /* stuck bus for three attempts (each read times out after 10 ms) */
      for (uint32_t k = 0; k < 3U; k++)
      {
        attempt(raw, 0U, 1U, 0U);
        mix_health();
      }
    }
    for (uint32_t k = 0; k < outage; k++)
    {
      attempt(raw, 1U, 0U, 10U);
      mix_health();
    }
    attempt(raw, 0U, 0U, 9U + (rnd() % 3U));
    mix_health();
  }
  {
    imu_stats_t st;
    pose_stats_t ps;
    imu_get_stats(&st);
    pose_get_stats(&ps);
    printf("B health hash %016llx samples %lu errors %lu saturated %lu imu_missing %lu "
           "gyro_saturated %lu reads %lu delays %lu\n",
           (unsigned long long)s_hash, (unsigned long)st.samples, (unsigned long)st.errors,
           (unsigned long)st.saturated, (unsigned long)ps.imu_missing,
           (unsigned long)ps.gyro_saturated, (unsigned long)mock_reads,
           (unsigned long)mock_delay_ms);
  }
  return 0;
}
