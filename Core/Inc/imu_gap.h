/* =============================================================================
 * 【中文导读】imu_gap.h —— IMU 短缺口补偿（补帧），上电默认关
 *
 * 裁剪构建（IMU_GAP_FILL = 0）移除补帧实现。常规构建保留运行时开关且上电关闭。
 *
 * 功能编入后仍在上电时关闭，由面板或蓝牙按需启用：
 *   - 缺样 = 读失败、饱和值、无效值（非有限或超出量程的去零偏角速度）。
 *   - 缺口从最后一帧有效陀螺样本的采集时间起算；时间差一律无符号相减（回绕安全）。
 *   - 有效样本的 TIM6 序号跳号也记为缺样，采样间隔仍按实际时间计算。
 *   - 三帧历史只存有效、去零偏的角速度；预测值从不写回历史。
 *   - 确认缺样且历史够三帧时，≤ 50 ms 内用三帧中值临时外推：
 *       预测 = 最后确认角 + 中值 × 已过时间；不逐拍累加到确认角。
 *   - 下一帧真实样本在 ≤ 50 ms（含恰好 50 ms）恢复：用缺口两端有效角速度做一次
 *     梯形积分，替换临时外推；恢复帧不再走普通积分。
 *   - 超过 50 ms：不外推、不插值，丢失角度不补；锁存"地图航向不可信"，
 *     只有显式重新对齐（pose_reanchor）或清零（ZERO，同时清图）才解除。
 *   - 补帧结果不碰真实样本时间戳、有效帧数、健康计数，也不参与停车/防撞判断。
 *
 * 本模块是纯逻辑（无 HAL、无 RTOS），时间由调用者传入，便于主机测试。
 * imu.c 持有唯一实例，只有 IMU 任务写它；其他任务通过第 2 节的访问函数读快照。
 * ========================================================================== */
#ifndef IMU_GAP_H
#define IMU_GAP_H

#include <stdint.h>

#ifndef IMU_GAP_FILL
#define IMU_GAP_FILL 0
#endif

/* Longest gap that may be bridged, measured from the acquisition time of the
 * last valid gyro sample.  A recovery at exactly this age is still filled. */
#define IMU_GAP_MAX_MS          50U
/* Valid de-biased rates kept for the median-3 prediction. */
#define IMU_GAP_HIST_LEN        3U
/* A de-biased rate outside the configured +-1000 dps full scale (or not finite)
 * cannot be a measurement: it is handled as a missing sample. */
#define IMU_GAP_RATE_LIMIT_DPS  1000.0f
/* How long beams stamped at or before a recovery point stay rejected.  Far
 * longer than OGM_STALE_MS (250 ms), after which the map skips them anyway. */
#define IMU_GAP_BEAM_HOLD_MS    1000U
/* pose_t.heading_src while a gap is open: gyro prediction or held gyro angle.
 * Not 0, so the map feed, the deskew lookup and the ICP adapter all refuse it. */
#define IMU_GAP_POSE_SRC        2U

typedef enum
{
  IMU_GAP_STEP_NORMAL = 0, /* no gap: the caller runs the original rate*dt step   */
  IMU_GAP_STEP_FILLED,     /* gap <= 50 ms closed: *fill_deg (trapezoid) replaces it */
  IMU_GAP_STEP_UNFILLED,   /* gap <= 50 ms closed, no gap-start rate kept: 0 deg   */
  IMU_GAP_STEP_LONG,       /* gap > 50 ms: 0 deg, map heading latched untrusted    */
  IMU_GAP_STEP_INVALID     /* rate not finite / out of range: a missing sample     */
} imu_gap_step_t;

typedef struct
{
  uint32_t misses;         /* missing samples seen (read failure, clipped, invalid) */
  uint32_t gaps;           /* gaps opened                                          */
  uint32_t filled;         /* short gaps closed with the trapezoid                 */
  uint32_t unfilled;       /* short gaps closed without a gap-start rate           */
  uint32_t long_gaps;      /* gaps over IMU_GAP_MAX_MS                             */
  uint32_t invalid;        /* samples rejected as invalid values                   */
  uint32_t segment_ends;   /* restart / cancel / zero dropped the compensation     */
  uint32_t trust_restores; /* explicit realign or zero cleared the map latch       */
} imu_gap_stats_t;

typedef struct
{
  /* Real-sample facts (when the last valid gyro sample was taken, whether one
   * has been missed since).  A segment end does not erase them. */
  uint8_t  valid_known;
  uint8_t  missed;
  uint8_t  long_gap;
  uint32_t valid_cyc;      /* DWT cycles at the last valid sample              */
  uint32_t valid_ms;       /* HAL tick at the last valid sample                */

  /* Compensation state of the current segment: valid de-biased rates only,
   * oldest first; hist[n-1] is the rate at the start of an open gap. */
  uint8_t  n;
  float    hist[IMU_GAP_HIST_LEN];

  /* Map trust. */
  uint8_t  map_untrusted;  /* latched by a gap over IMU_GAP_MAX_MS             */
  uint8_t  recovery_ok;
  uint32_t recovery_ms;    /* HAL tick of the sample that closed the last gap  */

  imu_gap_stats_t stats;
} imu_gap_t;

typedef struct
{
  uint8_t open;            /* a sample was missed since the last valid one     */
  uint8_t predicting;      /* heading_deg is the median-3 extrapolation        */
  uint8_t long_gap;        /* the open gap is older than IMU_GAP_MAX_MS        */
  uint8_t map_untrusted;
  float   heading_deg;     /* IMU frame: prediction, or the last confirmed angle */
} imu_gap_view_t;

/* ========================================================================== */
/* 1. Pure logic (imu_gap.c).  core_hz = DWT cycles per second.                */
/* ========================================================================== */
void           imu_gap_init(imu_gap_t *g);
/* Restart, cancel (STOP) or a pending zero: the history and with it any
 * prediction or fill of the open gap are dropped.  Timing facts and the map
 * latch are kept. */
void           imu_gap_end_segment(imu_gap_t *g);
/* Zero consumed by the IMU (heading redefined, map cleared with it): start
 * over as after boot and restore map trust. */
void           imu_gap_new_frame(imu_gap_t *g);
/* Explicit realignment (pose_reanchor): clear the map latch only. */
void           imu_gap_restore_trust(imu_gap_t *g);
/* A sample is missing: read failure or clipped value. */
void           imu_gap_on_miss(imu_gap_t *g, uint32_t now_cyc, uint32_t now_ms,
                               uint32_t core_hz);
/* A sample was read and not clipped.  rate_dps is the filtered, de-biased rate
 * the baseline integrates.  NORMAL: run the original rate*dt step.  Otherwise
 * add *fill_deg (0 unless FILLED) instead of it. */
imu_gap_step_t imu_gap_on_sample(imu_gap_t *g, float rate_dps, uint32_t now_cyc,
                                 uint32_t now_ms, uint32_t core_hz, float *fill_deg);
void           imu_gap_view(const imu_gap_t *g, float confirmed_deg, uint8_t allow_predict,
                            uint32_t now_cyc, uint32_t now_ms, uint32_t core_hz,
                            imu_gap_view_t *out);
/* 1 = the gap logic does not object to writing the map now. */
uint8_t        imu_gap_map_ok(const imu_gap_t *g, uint32_t now_cyc, uint32_t now_ms,
                              uint32_t core_hz);
/* 1 = a beam acquired at stamp_ms may be projected with its historical pose. */
uint8_t        imu_gap_beam_ok(const imu_gap_t *g, uint32_t stamp_ms, uint32_t now_cyc,
                               uint32_t now_ms, uint32_t core_hz);
float          imu_gap_median3(float a, float b, float c);

/* ========================================================================== */
/* 2. The firmware instance (imu.c, IMU_GAP_FILL = 1 only).                    */
/* ========================================================================== */
#if IMU_GAP_FILL
/* Snapshot for the Pose task. */
/* Boot default is disabled even in a build that includes the feature. */
uint8_t imu_gap_live_enabled(void);
int     imu_gap_live_set_enabled(uint8_t on);
int     imu_sample_triggered(void);
void    imu_gap_live_view(imu_gap_view_t *out);
/* LiDAR task: OGM write gate and the per-beam check used by pose_get_at_gap(). */
uint8_t imu_gap_live_map_ok(void);
uint8_t imu_gap_live_beam_ok(uint32_t stamp_ms);
/* IMU task only: a run started or a STOP/ZERO was raised. */
void    imu_gap_live_end_segment(void);
/* Any task: an explicit realignment succeeded (consumed by the IMU task). */
void    imu_gap_live_request_realign(void);
void    imu_gap_live_stats(imu_gap_stats_t *out);
#endif

#endif /* IMU_GAP_H */
