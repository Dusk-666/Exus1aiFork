/* =============================================================================
 * 【中文导读】imu_gap.c —— IMU 短缺口补偿的纯逻辑（见 imu_gap.h）
 *
 * 只在 IMU_GAP_FILL = 1 时编译出代码；默认关时本文件是空的翻译单元。
 *
 * 状态分三块，清除规则不同：
 *   1. 真实样本事实：最后一帧有效样本的时间、此后是否缺过样、缺口是否已超 50 ms。
 *      重新起步 / 取消不清它（否则一次 STOP 就能让长缺口"消失"），只有清零重来。
 *   2. 补偿状态：三帧有效、去零偏角速度。重新起步、取消、清零都清掉。
 *   3. 地图可信：长缺口锁存不可信；恢复点之前的雷达束拒收。
 *
 * 时间：DWT 周期给精确时长，HAL 毫秒给粗判。粗判先行——长时间失联时 DWT
 * （180 MHz 下约 23.8 s 回绕一次）可能绕回一个看似很短的差值，毫秒计数不会。
 * ========================================================================== */
#include "imu_gap.h"

#if IMU_GAP_FILL

#include "angle_wrap.h"

#include <math.h>
#include <string.h>

/* 1 when (now - ref) is longer than IMU_GAP_MAX_MS.  Unsigned differences, so
 * a wrap of either counter between ref and now is harmless.  The millisecond
 * test runs first: within IMU_GAP_MAX_MS + 1 ms of HAL ticks the DWT
 * difference cannot have aliased, outside it the gap is long regardless. */
static uint8_t gap_over(uint32_t now_cyc, uint32_t now_ms, uint32_t ref_cyc,
                        uint32_t ref_ms, uint32_t core_hz)
{
  uint32_t age_ms = (uint32_t)(now_ms - ref_ms);

  if (age_ms > (IMU_GAP_MAX_MS + 1U))
  {
    return 1U;
  }
  if (core_hz < 1000U)
  {
    return (age_ms > IMU_GAP_MAX_MS) ? 1U : 0U;
  }
  return ((uint32_t)(now_cyc - ref_cyc) > ((core_hz / 1000U) * IMU_GAP_MAX_MS)) ? 1U : 0U;
}

/* Same formula as the baseline dt in imu_sample_once(). */
static float gap_seconds(uint32_t now_cyc, uint32_t now_ms, uint32_t ref_cyc,
                         uint32_t ref_ms, uint32_t core_hz)
{
  if (core_hz < 1000U)
  {
    return (float)(uint32_t)(now_ms - ref_ms) * 0.001f;
  }
  return (float)(uint32_t)(now_cyc - ref_cyc) / (float)core_hz;
}

static void gap_mark_long(imu_gap_t *g)
{
  g->long_gap = 1U;
  g->map_untrusted = 1U;
  g->n = 0U;              /* rates from before a long gap are not "recent" */
  g->stats.long_gaps++;
}

static void gap_push(imu_gap_t *g, float rate_dps)
{
  if (g->n < IMU_GAP_HIST_LEN)
  {
    g->hist[g->n] = rate_dps;
    g->n++;
    return;
  }
  g->hist[0] = g->hist[1];
  g->hist[1] = g->hist[2];
  g->hist[2] = rate_dps;
}

float imu_gap_median3(float a, float b, float c)
{
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { float t = b; b = c; c = t; }
  if (a > b) { float t = a; a = b; b = t; }
  return b;
}

void imu_gap_init(imu_gap_t *g)
{
  if (g != NULL)
  {
    (void)memset(g, 0, sizeof(*g));
  }
}

void imu_gap_end_segment(imu_gap_t *g)
{
  if (g == NULL)
  {
    return;
  }
  if ((g->n != 0U) || (g->missed != 0U))
  {
    g->stats.segment_ends++;
  }
  g->n = 0U;
}

void imu_gap_new_frame(imu_gap_t *g)
{
  if (g == NULL)
  {
    return;
  }
  if (g->map_untrusted != 0U)
  {
    g->stats.trust_restores++;
  }
  g->stats.segment_ends++;
  /* A miss still pending stays pending: the new frame starts inside a gap,
   * and the sample that ends it adds nothing for the missing time. */
  g->valid_known = 0U;
  g->long_gap = 0U;
  g->n = 0U;
  g->map_untrusted = 0U;
  g->recovery_ok = 0U;
}

void imu_gap_restore_trust(imu_gap_t *g)
{
  if ((g != NULL) && (g->map_untrusted != 0U))
  {
    g->map_untrusted = 0U;
    g->stats.trust_restores++;
  }
}

void imu_gap_on_miss(imu_gap_t *g, uint32_t now_cyc, uint32_t now_ms, uint32_t core_hz)
{
  if (g == NULL)
  {
    return;
  }
  g->stats.misses++;
  if (g->missed == 0U)
  {
    g->missed = 1U;
    g->stats.gaps++;
  }
  /* Without a valid sample in this frame (boot, just after a zero) the gap has
   * no start time: it cannot be measured or filled, only held. */
  if ((g->valid_known != 0U) && (g->long_gap == 0U) &&
      (gap_over(now_cyc, now_ms, g->valid_cyc, g->valid_ms, core_hz) != 0U))
  {
    gap_mark_long(g);
  }
}

imu_gap_step_t imu_gap_on_sample(imu_gap_t *g, float rate_dps, uint32_t now_cyc,
                                 uint32_t now_ms, uint32_t core_hz, float *fill_deg)
{
  imu_gap_step_t step = IMU_GAP_STEP_NORMAL;

  if (fill_deg != NULL)
  {
    *fill_deg = 0.0f;
  }
  if (g == NULL)
  {
    return IMU_GAP_STEP_NORMAL;
  }
  if ((isfinite(rate_dps) == 0) || (fabsf(rate_dps) > IMU_GAP_RATE_LIMIT_DPS))
  {
    g->stats.invalid++;
    imu_gap_on_miss(g, now_cyc, now_ms, core_hz);
    return IMU_GAP_STEP_INVALID;
  }

  if (g->valid_known != 0U)
  {
    if ((g->long_gap != 0U) ||
        (gap_over(now_cyc, now_ms, g->valid_cyc, g->valid_ms, core_hz) != 0U))
    {
      /* Over 50 ms (also when no miss was seen because the task was starved):
       * no extrapolation, no long interpolation, the lost angle stays lost. */
      if (g->long_gap == 0U)
      {
        if (g->missed == 0U)
        {
          g->stats.gaps++;
        }
        gap_mark_long(g);
      }
      step = IMU_GAP_STEP_LONG;
    }
    else if (g->missed != 0U)
    {
      if ((g->n != 0U) && (fill_deg != NULL))
      {
        /* One trapezoid over the whole gap, from the last valid rate to this
         * one.  It replaces the prediction and this sample's own rate*dt. */
        *fill_deg = 0.5f * (g->hist[g->n - 1U] + rate_dps) *
                    gap_seconds(now_cyc, now_ms, g->valid_cyc, g->valid_ms, core_hz);
        step = IMU_GAP_STEP_FILLED;
        g->stats.filled++;
      }
      else
      {
        step = IMU_GAP_STEP_UNFILLED;   /* the gap-start rate was cleared */
        g->stats.unfilled++;
      }
    }
    else
    {
      /* consecutive sample: the original integration */
    }
  }
  else if (g->missed != 0U)
  {
    step = IMU_GAP_STEP_UNFILLED;   /* gap with no start time: nothing to fill */
    g->stats.unfilled++;
  }
  else
  {
    /* first sample of a frame: the original integration */
  }
  if (step != IMU_GAP_STEP_NORMAL)
  {
    g->recovery_ok = 1U;
    g->recovery_ms = now_ms;
  }

  gap_push(g, rate_dps);
  g->valid_known = 1U;
  g->valid_cyc = now_cyc;
  g->valid_ms = now_ms;
  g->missed = 0U;
  g->long_gap = 0U;
  return step;
}

void imu_gap_view(const imu_gap_t *g, float confirmed_deg, uint8_t allow_predict,
                  uint32_t now_cyc, uint32_t now_ms, uint32_t core_hz,
                  imu_gap_view_t *out)
{
  if (out == NULL)
  {
    return;
  }
  (void)memset(out, 0, sizeof(*out));
  out->heading_deg = confirmed_deg;
  if (g == NULL)
  {
    return;
  }
  out->map_untrusted = g->map_untrusted;
  out->long_gap = g->long_gap;
  out->open = g->missed;
  if ((out->open == 0U) || (g->long_gap != 0U) || (g->valid_known == 0U))
  {
    return;               /* hold the confirmed angle */
  }
  if (gap_over(now_cyc, now_ms, g->valid_cyc, g->valid_ms, core_hz) != 0U)
  {
    out->long_gap = 1U;   /* expired before the IMU task noticed: hold */
    return;
  }
  if ((allow_predict != 0U) && (g->n >= IMU_GAP_HIST_LEN))
  {
    /* From the last confirmed angle, never accumulated into it. */
    float rate = imu_gap_median3(g->hist[0], g->hist[1], g->hist[2]);

    out->predicting = 1U;
    out->heading_deg = angle_wrap180_cc(
        confirmed_deg + rate * gap_seconds(now_cyc, now_ms, g->valid_cyc, g->valid_ms, core_hz));
  }
}

uint8_t imu_gap_map_ok(const imu_gap_t *g, uint32_t now_cyc, uint32_t now_ms, uint32_t core_hz)
{
  if (g == NULL)
  {
    return 0U;
  }
  if ((g->map_untrusted != 0U) || (g->missed != 0U))
  {
    return 0U;
  }
  if (g->valid_known == 0U)
  {
    return 1U;            /* nothing measured yet: imu_ready() decides */
  }
  return (gap_over(now_cyc, now_ms, g->valid_cyc, g->valid_ms, core_hz) != 0U) ? 0U : 1U;
}

uint8_t imu_gap_beam_ok(const imu_gap_t *g, uint32_t stamp_ms, uint32_t now_cyc,
                        uint32_t now_ms, uint32_t core_hz)
{
  if (g == NULL)
  {
    return 0U;
  }
  if (g->map_untrusted != 0U)
  {
    return 0U;
  }
  if ((g->missed != 0U) && (g->valid_known == 0U))
  {
    return 0U;            /* a gap with no known start: nothing is trusted */
  }
  /* Inside an open (or starved) gap: after the last valid sample. */
  if ((g->valid_known != 0U) &&
      ((g->missed != 0U) ||
       (gap_over(now_cyc, now_ms, g->valid_cyc, g->valid_ms, core_hz) != 0U)) &&
      ((int32_t)(stamp_ms - g->valid_ms) > 0))
  {
    return 0U;
  }
  /* After a gap closed, only beams acquired after the recovery point. */
  if ((g->recovery_ok != 0U) &&
      ((uint32_t)(now_ms - g->recovery_ms) <= IMU_GAP_BEAM_HOLD_MS) &&
      ((int32_t)(stamp_ms - g->recovery_ms) <= 0))
  {
    return 0U;
  }
  return 1U;
}

#else  /* IMU_GAP_FILL == 0: nothing is compiled */

typedef int imu_gap_disabled_t;

#endif /* IMU_GAP_FILL */
