/* =============================================================================
 * 【中文导读】pose.c —— 里程计：编码器算位移，陀螺算朝向
 *
 * 输出的位姿是 (x_mm, y_mm, heading_deg)：
 *   - 位置：左右轮增量取平均，乘"每计数多少毫米"再分解到 x/y；
 *   - 朝向：优先用陀螺（MPU-6500 的 Z 轴角速度积分），陀螺失效时退回
 *           "左右轮差 / 轮距"的差速运动学。
 *
 * 为什么位置用轮子、朝向却优先用陀螺（这是差速底盘的关键取舍）：
 *   轮式里程计对"打滑"和"两轮直径不等"极其敏感，朝向误差会随时间无界累积；
 *   陀螺测的是绝对角速度，短时间内不漂（这里上电做了零偏标定，实测 0.05°/s），
 *   所以用它做朝向基准，轮子只负责"走了多远"。
 *
 * 坐标系约定（最容易搞错、也最值得记的一点）：
 *   导航约定 +y 是车头朝前，而上电时车头朝向 +y 对应数学角 90°，
 *   所以 pose_init() 里 heading_deg 初值是 90，不是 0。全工程只有这一处
 *   做这个转换（POSE_IMU_TO_NAV_DEG），改错它车就会"横着走"。
 * ========================================================================== */

/* -----------------------------------------------------------------------------
 * pose.c - odometry from TIM1/TIM8 counts + gyro heading.
 *
 * WHY THE GYRO IS PREFERRED FOR HEADING AND THE WHEELS ARE THE FALLBACK:
 * differential drive odometry loses heading accuracy from any wheel slip or
 * unequal tyre diameter, and that error grows without bound.  The gyro is
 * absolute-world referenced (relative to boot), so it is used whenever it is
 * fresh.  When it is stale (I2C failure, IMU absent) the wheel difference is
 * integrated instead so the estimate degrades instead of freezing - and the
 * snapshot says which source was used (heading_src), so a bad run can be
 * explained afterwards instead of guessed at.
 * -------------------------------------------------------------------------- */

#include "pose.h"
#include "board_pins.h"
#include "encoder.h"
#include "imu.h"
#include "angle_wrap.h"

#include <math.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#define POSE_DEG_PER_RAD  57.2957795f
#define POSE_RAD_PER_DEG   0.0174533f

/* The gyro integrates from 0 deg at boot along the car's own forward axis.
 * bt_protocol.h defines +y as forward, and this module measures heading from +x,
 * so "facing forward at boot" is +90 deg in the pose frame.  One constant, one
 * place: get this wrong and the car drives 90 degrees off every waypoint. */
#define POSE_IMU_TO_NAV_DEG  90.0f

/* Guard against a division by zero if a caller passes period_ms = 0. */
#define POSE_MIN_PERIOD_MS 1U
#define POSE_HISTORY_MAX_GAP_MS 25U
#define POSE_HISTORY_EXTRAP_MS  15U

static pose_t      s_pose;
static pose_stats_t s_stats;
static uint8_t     s_resync_pending;   /* align on return from wheel heading */

/* ICP correction (pose_correct): requested by the LiDAR task, applied by the
 * Pose task at the start of its next update, under the same lock. */
static float       s_head_off_deg;     /* accumulated heading correction       */
static float       s_corr_x;
static float       s_corr_y;
static float       s_corr_th;
static uint8_t     s_corr_pending;
static pose_t      s_history[POSE_HISTORY_CAPACITY];
static uint8_t     s_history_count;
static uint8_t     s_history_next;

static void pose_lock(void)
{
  /* Short, memory-only critical section (CODING_STANDARDS 1.5): a few float
   * copies, no calls.  Before the scheduler starts there is only one thread, and
   * taskENTER_CRITICAL() is still valid there. */
  taskENTER_CRITICAL();
}

static void pose_unlock(void)
{
  taskEXIT_CRITICAL();
}

static void pose_history_clear_locked(void)
{
  memset(s_history, 0, sizeof(s_history));
  s_history_count = 0U;
  s_history_next = 0U;
}

static void pose_history_push_locked(const pose_t *pose)
{
  uint8_t index;

  if (s_history_count != 0U)
  {
    uint8_t last = (uint8_t)((s_history_next + POSE_HISTORY_CAPACITY - 1U) %
                             POSE_HISTORY_CAPACITY);
    if (s_history[last].stamp_ms == pose->stamp_ms)
    {
      s_history[last] = *pose;
      return;
    }
  }

  index = s_history_next;
  s_history[index] = *pose;
  s_history_next = (uint8_t)((index + 1U) % POSE_HISTORY_CAPACITY);
  if (s_history_count < POSE_HISTORY_CAPACITY)
  {
    s_history_count++;
  }
}

static void pose_history_correct_locked(float dx_mm, float dy_mm, float dtheta_deg)
{
  uint8_t oldest = (uint8_t)((s_history_next + POSE_HISTORY_CAPACITY - s_history_count) %
                             POSE_HISTORY_CAPACITY);

  for (uint8_t i = 0U; i < s_history_count; i++)
  {
    pose_t *sample = &s_history[(oldest + i) % POSE_HISTORY_CAPACITY];
    sample->x_mm += dx_mm;
    sample->y_mm += dy_mm;
    sample->heading_deg = angle_wrap180_cc(sample->heading_deg + dtheta_deg);
  }
}

void pose_init(void)
{
  memset(&s_pose, 0, sizeof(s_pose));
  memset(&s_stats, 0, sizeof(s_stats));
  pose_history_clear_locked();

  /* BUG TRAP: heading 0 means "facing +y" in the navigation convention used by
   * bt_protocol.h (+y is forward).  The pose maths measures heading from +x, so
   * the car's initial orientation is +90 deg, not 0.  Keeping the internal
   * convention in one place (here) is what makes path.c's atan2() comparison
   * correct; changing this line alone will make the car drive sideways. */
  s_pose.heading_deg = 90.0f;
  s_pose.heading_src = 1U;
  s_pose.valid = 0U;
}

void pose_reset(void)
{
  uint32_t now = HAL_GetTick();

  pose_lock();
  pose_history_clear_locked();
  s_pose.x_mm = 0.0f;
  s_pose.y_mm = 0.0f;
  s_pose.heading_deg = 90.0f;
  s_pose.v_mm_s = 0.0f;
  s_pose.w_dps = 0.0f;
  s_pose.stamp_ms = now;
  s_resync_pending = 0U;
  s_head_off_deg = 0.0f;   /* the gyro is re-zeroed below: no offset either */
  s_corr_pending = 0U;
  s_corr_x = 0.0f;
  s_corr_y = 0.0f;
  s_corr_th = 0.0f;
  pose_unlock();

  encoder_zero();
  imu_reset_heading();
}

/* Called at standstill before the stream or waypoint queue is enabled. */
int pose_reanchor(const pose_t *fix)
{
  imu_sample_t sample;
  if (!fix || !isfinite(fix->x_mm) || !isfinite(fix->y_mm) || !isfinite(fix->heading_deg)) return 0;
  pose_lock();
  imu_get(&sample);
  if (!sample.valid || sample.saturated || !isfinite(sample.heading_deg)) {
    pose_unlock();
    return 0;
  }
#if IMU_GAP_FILL
  if (imu_gap_live_enabled())
  {
    /* 【补帧】缺口未闭合时已确认角还会被补算改写，不能拿它对齐。 */
    imu_gap_view_t gap;
    imu_gap_live_view(&gap);
    if (gap.open != 0U) {
      pose_unlock();
      return 0;
    }
  }
#endif
  encoder_zero();
  s_head_off_deg = angle_wrap180_cc(fix->heading_deg - POSE_IMU_TO_NAV_DEG - sample.heading_deg);
  s_pose.x_mm = fix->x_mm;
  s_pose.y_mm = fix->y_mm;
  s_pose.heading_deg = fix->heading_deg;
  s_pose.v_mm_s = s_pose.w_dps = 0;
  s_pose.stamp_ms = HAL_GetTick();
  s_pose.valid = 1U;
  s_corr_pending = s_resync_pending = 0;
  s_corr_x = s_corr_y = s_corr_th = 0;
  pose_history_clear_locked();
  pose_history_push_locked(&s_pose);
  pose_unlock();
#if IMU_GAP_FILL
  /* 【补帧】显式重新对齐：解除"长缺口后地图航向不可信"的锁存。 */
  if (imu_gap_live_enabled()) { imu_gap_live_request_realign(); }
#endif
  return 1;
}

void pose_update(uint32_t period_ms)
{
  int16_t d_left = 0;
  int16_t d_right = 0;
  imu_sample_t imu;
  float dt_s;
  float dl_mm;
  float dr_mm;
  float heading_rad;
  float dtheta_deg;
#if IMU_GAP_FILL
  imu_gap_view_t gap;
  float gap_motion_deg = 0.0f;
#endif
  uint32_t period = (period_ms < POSE_MIN_PERIOD_MS) ? POSE_MIN_PERIOD_MS : period_ms;

  (void)encoder_sample(period, &d_left, &d_right);
  /* Hint for the gyro's zero-velocity bias tracking: no encoder count on
   * either wheel this period means the car is not driving. */
  imu_set_wheels_still(((d_left == 0) && (d_right == 0)) ? 1U : 0U);

  /* 轮子走过的毫米数：计数 * 每计数毫米数（周长/每转计数）。 */
  dl_mm = (float)d_left * BOARD_MM_PER_COUNT;
  dr_mm = (float)d_right * BOARD_MM_PER_COUNT;
  dt_s = (float)period / 1000.0f;

  pose_lock();
  /* A correction requested by the ICP tracker (pose_correct) is applied here,
   * inside the owner's own update, so x/y/heading change in one step.  The
   * heading part is kept as an offset on top of the gyro, because the gyro
   * branch below ASSIGNS the heading every period and would otherwise undo it
   * on the next cycle. */
  if (s_corr_pending != 0U)
  {
    pose_history_correct_locked(s_corr_x, s_corr_y, s_corr_th);
    s_pose.x_mm += s_corr_x;
    s_pose.y_mm += s_corr_y;
    s_pose.heading_deg += s_corr_th;
    s_head_off_deg += s_corr_th;
    s_head_off_deg = angle_wrap180_cc(s_head_off_deg);   /* bounded: inside the lock */
    s_corr_x = 0.0f;
    s_corr_y = 0.0f;
    s_corr_th = 0.0f;
    s_corr_pending = 0U;
    s_stats.corrections++;
  }
  /* 车体中心速度 = 两轮平均速度（差速底盘的运动学）。 */
  s_pose.v_mm_s = ((dl_mm + dr_mm) * 0.5f) / dt_s;

  imu_get(&imu);
#if IMU_GAP_FILL
  gap.open = 0U;
  if (imu_gap_live_enabled()) { imu_gap_live_view(&gap); }
  if (gap.open != 0U)
  {
    /* 【补帧】缺样段（读失败 / 饱和 / 无效值）：航向 = IMU 的短缺口预测
     * （≤ 50 ms、三帧中值），否则保持最后确认角。绝不用轮差算航向。
     * heading_src = 2：建图、去畸变查表和 ICP 都不接收这段位姿。
     * Missing gyro samples: the heading is the IMU's short-gap prediction, or
     * the last confirmed gyro angle; never the wheel difference. */
    dtheta_deg = 0.0f;
    if (s_resync_pending == 0U)
    {
      float gyro_nav = angle_wrap180_cc(gap.heading_deg + POSE_IMU_TO_NAV_DEG + s_head_off_deg);

      dtheta_deg = angle_wrap180_cc(gyro_nav - s_pose.heading_deg);
      s_pose.heading_deg = gyro_nav;
    }
    /* else: the offset is stale (wheel-bridged before the gap): hold. */
    s_pose.heading_src = IMU_GAP_POSE_SRC;
    /* w_dps reports the yaw rate the WHEELS measured, so the collision guard
     * and the stop checks never take the prediction as a measurement.  This
     * is reported motion only; it does not move the heading. */
    gap_motion_deg = ((dr_mm - dl_mm) / BOARD_TRACK_WIDTH_MM) * POSE_DEG_PER_RAD;
    /* The same health counters the baseline keeps for these samples. */
    if ((imu.valid == 0U) || (imu.saturated != 0U))
    {
      if ((imu.valid != 0U) && (imu.saturated != 0U))
      {
        s_stats.gyro_saturated++;
      }
      else
      {
        s_stats.imu_missing++;
      }
    }
  }
  else
#endif
  if ((imu.valid != 0U) && (imu.saturated == 0U) && (s_resync_pending != 0U))
  {
    dtheta_deg = ((dr_mm - dl_mm) / BOARD_TRACK_WIDTH_MM) * POSE_DEG_PER_RAD;
    s_pose.heading_deg += dtheta_deg;
    s_head_off_deg = angle_wrap180_cc(s_pose.heading_deg - POSE_IMU_TO_NAV_DEG -
                                      imu.heading_deg);
    s_pose.heading_src = 0U;
    s_resync_pending = 0U;
  }
  else if ((imu.valid != 0U) && (imu.saturated == 0U))
  {
    /* 陀螺给的是"相对上电时刻"的绝对角度，所以这里直接赋值而不是累加——
     * 这正是朝向不随时间漂的原因。+90° 把"陀螺零点=车头方向"换算成
     * 位姿系的数学角（+x 为 0°）。 */
    /* Gyro heading is absolute (relative to boot), so it is assigned directly
     * rather than integrated - that is why no drift accumulates here.  The
     * offset converts "gyro zero = car forward" into the pose frame. */
    /* 角度都归一到 (-180, 180]，后面所有"角度差"的比较才安全。
     * 2026-12-08: constant-time wrap (angle_wrap.h).  These run inside the pose
     * critical section, where a spinning while loop would stop the scheduler. */
    float gyro_nav = angle_wrap180_cc(imu.heading_deg + POSE_IMU_TO_NAV_DEG + s_head_off_deg);

    /* 本周期转过的角度，同样要处理跨 ±180° 的回绕（例如 179° -> -179°，
     * 真实只转了 -2°，不能算成 -358°）。 */
    dtheta_deg = angle_wrap180_cc(gyro_nav - s_pose.heading_deg);

    s_pose.heading_deg = gyro_nav;
    s_pose.heading_src = 0U;
  }
  else
  {
    /* 陀螺不可用时的退路：差速运动学 Δθ = (右轮 - 左轮)/轮距。
     * 注意这里会累积漂移，但"能退化"比"卡住不动"好，统计里也会记 imu_missing。 */
    /* Fallback: the wheel difference over the track width. */
    dtheta_deg = ((dr_mm - dl_mm) / BOARD_TRACK_WIDTH_MM) * POSE_DEG_PER_RAD;
    s_pose.heading_deg += dtheta_deg;
    s_pose.heading_src = 1U;
    s_resync_pending = 1U;
    if ((imu.valid != 0U) && (imu.saturated != 0U))
    {
      /* Gyro clipped: the wheels carry the heading until it is back. */
      s_stats.gyro_saturated++;
    }
    else
    {
      s_stats.imu_missing++;
    }
  }
  s_pose.heading_deg = angle_wrap180_cc(s_pose.heading_deg);

  /* 一阶欧拉积分：用本周期的朝向把位移分解到 x/y。
   * 10 ms 周期、速度不超过约 300 mm/s 时，单步只走 3 mm，
   * 一阶近似带来的误差远小于轮子打滑，没必要上二阶。 */
  heading_rad = s_pose.heading_deg * POSE_RAD_PER_DEG;
  s_pose.x_mm += s_pose.v_mm_s * dt_s * cosf(heading_rad);
  s_pose.y_mm += s_pose.v_mm_s * dt_s * sinf(heading_rad);

#if IMU_GAP_FILL
  s_pose.w_dps = ((gap.open != 0U) ? gap_motion_deg : dtheta_deg) / dt_s;
#else
  s_pose.w_dps = dtheta_deg / dt_s;
#endif
  s_pose.stamp_ms = HAL_GetTick();
  s_pose.valid = 1U;
  pose_history_push_locked(&s_pose);
  pose_unlock();

  s_stats.updates++;
  s_stats.left_mm += dl_mm;
  s_stats.right_mm += dr_mm;
  s_stats.odo_mm += (dl_mm + dr_mm) * 0.5f;
}

void pose_get(pose_t *out)
{
  if (out == NULL)
  {
    return;
  }
  pose_lock();
  memcpy(out, &s_pose, sizeof(*out));
  pose_unlock();
}

int pose_get_at(uint32_t stamp_ms, pose_t *out)
{
  pose_t before = { 0 };
  pose_t after = { 0 };
  uint8_t have_before = 0U;
  uint8_t have_after = 0U;
  uint8_t exact = 0U;
  uint8_t count;
  uint8_t oldest;

  if (out == NULL)
  {
    return 0;
  }

  pose_lock();
  count = s_history_count;
  oldest = (uint8_t)((s_history_next + POSE_HISTORY_CAPACITY - count) %
                     POSE_HISTORY_CAPACITY);
  for (uint8_t i = 0U; i < count; i++)
  {
    pose_t sample = s_history[(oldest + i) % POSE_HISTORY_CAPACITY];
    int32_t delta = (int32_t)(stamp_ms - sample.stamp_ms);

    if (delta == 0)
    {
      before = sample;
      exact = 1U;
      break;
    }
    if (delta > 0)
    {
      before = sample;
      have_before = 1U;
      continue;
    }
    after = sample;
    have_after = 1U;
    break;
  }
  pose_unlock();

  if (exact != 0U)
  {
    if ((before.valid == 0U) || (before.heading_src != 0U)) { return 0; }
    *out = before;
    return 1;
  }
  if ((have_before == 0U) || (before.valid == 0U) || (before.heading_src != 0U))
  {
    return 0;
  }

  if (have_after == 0U)
  {
    uint32_t extra_ms = (uint32_t)(stamp_ms - before.stamp_ms);
    float dt;
    float theta;
    float omega;

    if (extra_ms > POSE_HISTORY_EXTRAP_MS) { return 0; }
    dt = (float)extra_ms * 0.001f;
    theta = before.heading_deg * POSE_RAD_PER_DEG;
    omega = before.w_dps * POSE_RAD_PER_DEG;
    *out = before;
    if (fabsf(omega) < 0.001f)
    {
      out->x_mm += before.v_mm_s * dt * cosf(theta);
      out->y_mm += before.v_mm_s * dt * sinf(theta);
    }
    else
    {
      float next = theta + omega * dt;
      out->x_mm += (before.v_mm_s / omega) * (sinf(next) - sinf(theta));
      out->y_mm += (before.v_mm_s / omega) * (cosf(theta) - cosf(next));
    }
    out->heading_deg = angle_wrap180_cc(before.heading_deg + before.w_dps * dt);
    out->stamp_ms = stamp_ms;
    return 1;
  }

  if ((after.valid == 0U) || (after.heading_src != 0U)) { return 0; }
  {
    uint32_t span_ms = (uint32_t)(after.stamp_ms - before.stamp_ms);
    uint32_t offset_ms = (uint32_t)(stamp_ms - before.stamp_ms);
    float fraction;
    float turn;

    if ((span_ms == 0U) || (span_ms > POSE_HISTORY_MAX_GAP_MS)) { return 0; }
    fraction = (float)offset_ms / (float)span_ms;
    turn = angle_wrap180_cc(after.heading_deg - before.heading_deg);
    *out = before;
    out->x_mm += fraction * (after.x_mm - before.x_mm);
    out->y_mm += fraction * (after.y_mm - before.y_mm);
    out->heading_deg = angle_wrap180_cc(before.heading_deg + fraction * turn);
    out->v_mm_s += fraction * (after.v_mm_s - before.v_mm_s);
    out->w_dps += fraction * (after.w_dps - before.w_dps);
    out->stamp_ms = stamp_ms;
  }
  return 1;
}

#if IMU_GAP_FILL
int pose_get_at_gap(uint32_t stamp_ms, pose_t *out)
{
  /* 【补帧】缺口内、或恢复点及之前采到的雷达束：不给位姿，该束不入图。
   * 其余照旧走 pose_get_at()（它本身就拒绝 heading_src != 0 的历史点，
   * 所以插值不会跨过缺口里 src = 2 的那几拍）。 */
  if (imu_gap_live_beam_ok(stamp_ms) == 0U)
  {
    return 0;
  }
  return pose_get_at(stamp_ms, out);
}
#endif

void pose_correct(float dx_mm, float dy_mm, float dtheta_deg)
{
  pose_lock();
  s_corr_x += dx_mm;
  s_corr_y += dy_mm;
  s_corr_th += dtheta_deg;
  s_corr_pending = 1U;
  pose_unlock();
}

void pose_get_stats(pose_stats_t *out)
{
  if (out == NULL)
  {
    return;
  }
  pose_lock();
  memcpy(out, &s_stats, sizeof(*out));
  pose_unlock();
}
