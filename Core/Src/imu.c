/* =============================================================================
 * 【中文导读】imu.c —— MPU-6500（I2C1）采样与航向积分
 *
 * 这里每次采样做三件事：
 *   1. 一次 I2C 突发读 14 字节（加速度 6 + 温度 2 + 陀螺 6），只发一次事务；
 *   2. 陀螺原始值 / 131 = °/s（量程 ±250 dps 时的灵敏度）；
 *   3. 航向角 += (角速度 - 零偏) * dt。
 *
 * 三个值得讲的工程点：
 *   - 零偏标定：上电静止采 200 次（2 s）求平均，作为 bias_gz。不标定的话，
 *     零偏（实测约 0.05 °/s 量级，差一点的芯片更大）会被积分成持续漂移。
 *   - dt 用 DWT 周期计数器算，不用标称的 10 ms：任务被抢占/延迟时，
 *     真实间隔才是积分该用的值；同时把 dt 钳到 200 ms，防止调试器暂停后
 *     一次积出一个巨大的角度。
 *   - 为什么采样放在任务里而不是定时器中断里：I2C 事务要拿总线互斥量，
 *     而中断里不能持有互斥量（CMSIS-RTOS2 也不允许）。TIM6 中断只做
 *     "释放一个信号量"，真正的读和积分在 imu_task 里做。
 * ========================================================================== */

/* -----------------------------------------------------------------------------
 * imu.c - MPU-6500 on I2C1, sampled from TASK context.
 *
 * WHAT CHANGED IN PHASE C (and why)
 * ---------------------------------
 * Before: the TIM6 100 Hz interrupt issued HAL_I2C_Mem_Read_IT() and the result
 * was integrated in HAL_I2C_MemRxCpltCallback.  That is exactly what
 * CODING_STANDARDS 0.4 forbids - an ISR starting a bus transaction and a second
 * ISR doing the maths - and it made the shared-bus mutex impossible to hold
 * across the transfer, because an interrupt cannot own a mutex.
 *
 * Now: TIM6 releases a counting semaphore; the IMU task acquires it and calls
 * imu_sample_once(), which waits for one interrupt-driven register read through
 * i2c_bus_mem_read() with a shared deadline, and integrates the
 * heading in the same task context.  No HAL I2C call remains in this file's
 * interrupt path; the only ISR work left is "count the tick, release the
 * semaphore".
 *
 * The TIM6 HAL callback stays in this file because it belongs to the sampling
 * cadence, but it does not touch the bus any more - it calls
 * app_rtos_imu_tick(), which is a bare osSemaphoreRelease().
 *
 * HEADING INTEGRATION: dt comes from DWT (not from the nominal 10 ms) so a
 * late task or a preempted sample does not skew the gyro integration.  dt is
 * clamped to 200 ms so a long stall (debugger, bus recovery) cannot produce a
 * huge heading jump; that clamp is a deliberate, visible approximation.
 * -------------------------------------------------------------------------- */

#include "imu.h"
#include "app_rtos.h"
#include "board_pins.h"
#include "i2c_bus.h"
#include "sensor_filter.h"
#include "angle_wrap.h"
#include "imu_gap.h"

#include <string.h>

#if IMU_GAP_FILL
#include "FreeRTOS.h"
#include "task.h"
#endif

/* Gyro Z filter: median-3 spike rejection + ZUPT bias tracking
 * (sensor_filter.h).  IMU task only; s_wheels_still is the Pose task's hint. */
static gyro_filter_t     s_gf;
static volatile uint8_t  s_wheels_still;

extern TIM_HandleTypeDef htim6;

#define IMU_ADDR7      BOARD_IMU_I2C_ADDR_7BIT
#define IMU_WHO_AM_I   0x75U
#define IMU_PWR_MGMT_1 0x6BU
#define IMU_CONFIG     0x1AU
#define IMU_GYRO_CFG   0x1BU
#define IMU_ACCEL_CFG  0x1CU
#define IMU_ACCEL_XOUT 0x3BU
/* Gyro range ±1000 dps (FS_SEL = 2, 32.8 LSB/dps).  Was ±250 dps until
 * 2026-12-06.  WHY: a wheel pair at full PWM spins this chassis at roughly
 * 2 x 880 mm/s / 130 mm = 13.5 rad/s = ~775 deg/s.  At ±250 the reading
 * clipped, the integrated heading fell to about a third of the real turn, the
 * controller kept turning, and the car lost control in the field (12-06,
 * continuous run, (5,3)->(4,3)).  ±1000 covers a full-PWM spin; the 4x lower
 * resolution (0.03 deg/s per LSB) is far below the bias noise. */
#define IMU_GYRO_FS_BITS 0x10U   /* GYRO_CONFIG[4:3] = 2 -> ±1000 dps */
#define IMU_GYRO_SENS  32.8f
/* |raw| at or above this is treated as clipped (full scale is 32767). */
#define IMU_GYRO_SAT_RAW 32000
#define IMU_ACCEL_SENS 16384.0f

/* Bounded per CODING_STANDARDS 5.1: one sample must never wait on the bus for
 * longer than this, whatever the panel is doing. */
#define IMU_TXN_TMO_MS 10U

/* dt clamp for the gyro integration (see the header comment). */
#define IMU_DT_MAX_S   0.2f

static uint32_t last_cycles;
static volatile uint32_t last_ms;
static volatile uint8_t fresh_samples;
static float    bias_gz;
static float    heading_deg;
static float    gz_dps;
static float    ax_g;
static float    ay_g;
static imu_stats_t stats;
static uint32_t last_read_ticks;
static uint32_t last_read_skipped;
static uint32_t last_read_errors;
static int last_i2c_rc;
static uint8_t  imu_present;
/* Saturation: the last sample was clipped.  While set, heading_deg was NOT
 * advanced by that sample (the true rate is unknown). Pose bridges with the wheels. */
static volatile uint8_t  gz_saturated;
static volatile uint8_t  reset_heading_req;

#if IMU_GAP_FILL
/* 【补帧】短缺口补偿状态（imu_gap.h）。只有 IMU 任务写；其他任务经
 * imu_gap_live_*() 在短临界区里读快照。heading_deg 仍是"已确认角"：
 * 预测值从不写进它，也从不写进三帧历史。 */
static imu_gap_t         s_gap;
static volatile uint8_t  s_gap_enabled;
static volatile uint32_t s_gap_generation;
static uint8_t s_trigger_known;
static uint32_t s_last_valid_trigger;
static volatile uint32_t s_trigger_sequence;
static volatile uint8_t  s_gap_realign_req;   /* set by pose_reanchor() */

/* IMU task, top of every sample attempt.  A pending zero must not let an
 * old-frame prediction or fill survive; an explicit realignment clears the
 * map latch. */
static void imu_gap_service_requests(void)
{
  if (reset_heading_req != 0U)
  {
    imu_gap_end_segment(&s_gap);
  }
  if (s_gap_realign_req != 0U)
  {
    s_gap_realign_req = 0U;
    imu_gap_restore_trust(&s_gap);
  }
}
#endif

uint32_t imu_diag_status;
uint32_t imu_diag_err;
uint32_t imu_diag_who;

static int16_t be16(const uint8_t *p)
{
  return (int16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static int imu_wr(uint8_t reg, uint8_t val)
{
  return (i2c_bus_mem_write(IMU_ADDR7, reg, &val, 1U, IMU_TXN_TMO_MS) == I2C_BUS_OK) ? 0 : -1;
}

static int imu_rd(uint8_t reg, uint8_t *buf, uint16_t len)
{
  return (i2c_bus_mem_read(IMU_ADDR7, reg, buf, len, IMU_TXN_TMO_MS) == I2C_BUS_OK) ? 0 : -1;
}

static int imu_configure(void (*wait_ms)(uint32_t))
{
  if (imu_wr(IMU_PWR_MGMT_1, 0x80U) != 0) { return -3; }
  wait_ms(100U);
  if (imu_wr(IMU_PWR_MGMT_1, 0x01U) != 0) { return -4; }
  if (imu_wr(IMU_CONFIG, 0x03U) != 0)     { return -5; }
  if (imu_wr(IMU_GYRO_CFG, IMU_GYRO_FS_BITS) != 0) { return -6; }
  if (imu_wr(IMU_ACCEL_CFG, 0x00U) != 0)  { return -7; }
  wait_ms(50U);
  return 0;
}

int imu_recover(void (*wait_ms)(uint32_t))
{
  uint8_t who = 0U;
  int rc = i2c_bus_recover();

  if (rc != I2C_BUS_OK)
  {
    return rc;
  }
  if (imu_present && imu_sample_once() == 0)
  {
    return 0;
  }

  rc = i2c_bus_mem_read(IMU_ADDR7, IMU_WHO_AM_I, &who, 1U, IMU_TXN_TMO_MS);
  if (rc != I2C_BUS_OK)
  {
    return rc;
  }
  if (who != 0x70U && who != 0x71U && who != 0x73U)
  {
    return -1;
  }
  rc = imu_configure(wait_ms);
  if (rc == 0)
  {
    imu_present = 1U;
    gyro_filter_init(&s_gf, bias_gz);
  }
  return rc;
}

/* ========================================================================== */
/* init (boot context, scheduler not running yet)                             */
/* ========================================================================== */
int imu_init(void)
{
  uint8_t who = 0U;
  uint8_t ok = 0U;
  uint8_t raw[14];

  imu_present = 0U;
  fresh_samples = 0U;

  /* HOW LONG TO WAIT FOR THE CHIP (fixed 2026-11-19)
   * ------------------------------------------------
   * This used to be 5 attempts x 20 ms = a 100 ms window, and it was too
   * short.  On 2026-11-19 22:05 the board rebooted on battery power and the
   * MPU-6500 never answered WHO_AM_I inside that window: it ACKed its address
   * on an I2C scan (`d` found 0x68) but every register read failed, so the
   * firmware declared the sensor absent.  That costs the gyro AND it stopped
   * TIM6 (see imu_start), which made the whole 1 Hz line look broken.
   *
   * A battery cold start raises 3V3 more slowly than the USB-powered bench
   * setup this was developed on, and the MPU-6500 wants up to ~100 ms of
   * stable supply on top of that.  So: wait up to ~1 s, and poke the device
   * out of sleep halfway through in case it is sitting in a state where it
   * ACKs but does not serve reads.
   *
   * This only costs time when the sensor really is absent (boot, no
   * scheduler, HAL_Delay is legal here - see the note above the bias loop). */
  for (uint16_t attempt = 0U; attempt < 50U; attempt++)
  {
    who = 0U;
    imu_diag_status = (uint32_t)imu_rd(IMU_WHO_AM_I, &who, 1U);
    imu_diag_who = who;

    if ((imu_diag_status == 0U) &&
        ((who == 0x70U) || (who == 0x71U) || (who == 0x73U)))
    {
      ok = 1U;
      break;
    }

    /* Halfway: release the device from sleep and its own self-test.  If the
     * chip is merely sluggish this is what brings it back; if it is absent the
     * write fails harmlessly. */
    if (attempt == 25U)
    {
      (void)imu_wr(IMU_PWR_MGMT_1, 0x80U);
      HAL_Delay(50U);
    }

    /* Boot only (no scheduler yet), so a blocking delay is acceptable here and
     * nowhere else in this file. */
    HAL_Delay(20U);
  }

  if (ok == 0U)
  {
    return (who == 0U) ? -1 : -2;
  }

  int rc = imu_configure(HAL_Delay);
  if (rc != 0)
  {
    return rc;
  }

  /* 零偏标定：车必须在上电这 2 秒内保持静止。
   * 取 raw[12]（Z 轴陀螺）200 次的平均，除以灵敏度换成 °/s。
   * 如果一次都读失败(n=0)，bias 置 0 而不是除零。 */
  /* Gyro zero bias: the car must stand still during boot.  200 samples at
   * 10 ms = 2 s.  This is a boot-time calibration, not a measurement result. */
  {
    float accum = 0.0f;
    uint16_t n = 0U;

    for (uint16_t i = 0U; i < 200U; i++)
    {
      if (imu_rd(IMU_ACCEL_XOUT, raw, 14U) == 0)
      {
        accum += (float)be16(&raw[12]);
        n++;
      }
      HAL_Delay(10U);
    }
    bias_gz = (n > 0U) ? ((accum / (float)n) / IMU_GYRO_SENS) : 0.0f;
    gyro_filter_init(&s_gf, bias_gz);
  }

  heading_deg = 0.0f;
  gz_dps = 0.0f;
  ax_g = 0.0f;
  ay_g = 0.0f;
  last_cycles = DWT->CYCCNT;
  last_ms = HAL_GetTick();

  {
    uint32_t keep = stats.recoveries;
    memset(&stats, 0, sizeof(stats));
    stats.recoveries = keep;
  }

#if IMU_GAP_FILL
  imu_gap_init(&s_gap);
  s_trigger_known = 0U;
#endif
  imu_present = 1U;
  return 0;
}

void imu_start(void)
{
  if (imu_present != 0U)
  {
    last_cycles = DWT->CYCCNT;
    last_ms = HAL_GetTick();
  }

  /* TIM6 starts even when the sensor was not found.
   *
   * It used to return here, which meant one failed init also stopped the 10 ms
   * cadence: the IMU task then timed out once per 100 ms (iw climbing at 10/s)
   * and the 1 Hz line looked like a second, unrelated fault.  The cadence is a
   * system resource, not a property of the sensor; with the sensor absent the
   * task simply wakes, gets -1 from imu_sample_once() and returns. */
  HAL_TIM_Base_Start_IT(&htim6);
}

/* TIM6 only signals the acquisition task. I2C starts in task context. */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance != TIM6)
  {
    return;
  }

  stats.ticks++;
#if IMU_GAP_FILL
  s_trigger_sequence++;
#endif
  if (app_rtos_imu_tick() != 0)
  {
    stats.skipped++;
  }
}

void imu_reset_heading(void)
{
  reset_heading_req = 1U;
  heading_deg = 0.0f;
}

/* ========================================================================== */
/* task context                                                               */
/* ========================================================================== */
#if IMU_GAP_FILL
static int imu_sample(uint8_t triggered)
#else
int imu_sample_once(void)
#endif
{
  uint8_t raw[14];
  int16_t axr;
  int16_t ayr;
  int16_t gzr;
  uint32_t now;
  float dt;

  if (imu_present == 0U)
  {
    return -1;
  }

#if IMU_GAP_FILL
  /* Snapshot before I2C. TIM6 ticks during the transfer belong to later reads,
   * and the sequence also advances when a semaphore release fails. */
  uint32_t trigger = s_trigger_sequence;
  uint32_t generation = s_gap_generation;
  uint8_t enabled = s_gap_enabled;
  if (enabled) { imu_gap_service_requests(); }
#endif

  last_i2c_rc = i2c_bus_mem_read(IMU_ADDR7, IMU_ACCEL_XOUT, raw,
                                sizeof(raw), IMU_TXN_TMO_MS);
  if (last_i2c_rc != I2C_BUS_OK)
  {
    /* Count once per sample. The task handles persistent failures after stop. */
    stats.errors++;
    /* Recovery requires consecutive good samples. An already confirmed
     * stream can ride out a transient read failure within its age budget. */
    if (fresh_samples < IMU_READY_SAMPLES ||
        (uint32_t)(HAL_GetTick() - last_ms) >= IMU_STALE_MS)
    {
      fresh_samples = 0U;
    }
#if IMU_GAP_FILL
    /* 【补帧】读失败 = 缺样。只记缺口，不碰 last_ms / fresh_samples / stats。 */
    if (enabled && generation == s_gap_generation)
    {
      imu_gap_on_miss(&s_gap, DWT->CYCCNT, HAL_GetTick(), SystemCoreClock);
    }
#endif
    return -2;
  }

  axr = be16(&raw[0]);
  ayr = be16(&raw[2]);
  gzr = be16(&raw[12]);

  /* 用 DWT 硬件周期计数器算真实 dt（秒）。
   * SystemCoreClock 是每秒周期数，所以 (now-last)/SystemCoreClock 就是秒。
   * 这里不做"绝对值"保护：CYCCNT 是 32 位、70 MHz 下约 61 s 回绕一次，
   * 无符号相减在回绕时结果仍然正确——这是它比 HAL_GetTick 更精确的原因。 */
  now = DWT->CYCCNT;
  dt = (float)(uint32_t)(now - last_cycles) / (float)SystemCoreClock;
  last_cycles = now;
  if ((uint32_t)(HAL_GetTick() - last_ms) >= IMU_STALE_MS)
  {
    fresh_samples = 0U;
    dt = 0.0f;  /* missing samples have no measured angular displacement */
  }

  /* 单次积分步长上限 200 ms：调试器暂停、总线恢复等长停顿后，
   * 不能把"停了 10 秒"当成"以当前角速度转了 10 秒"。 */
  if (dt > IMU_DT_MAX_S)
  {
    dt = IMU_DT_MAX_S;
  }

  ax_g = (float)axr / IMU_ACCEL_SENS;
  ay_g = (float)ayr / IMU_ACCEL_SENS;
  gz_dps = (float)gzr / IMU_GYRO_SENS;

  if (reset_heading_req != 0U)
  {
    reset_heading_req = 0U;
    heading_deg = 0.0f;
#if IMU_GAP_FILL
    /* 【补帧】清零在这一帧生效：航向重新定义、地图已随 ZERO 清掉。 */
    imu_gap_new_frame(&s_gap);
    s_trigger_known = 0U;
#endif
  }

  /* A clipped sample says only "at least full scale": integrating it would
   * under-count the turn.  Skip it and let pose.c bridge with the wheels. */
  if ((gzr >= IMU_GYRO_SAT_RAW) || (gzr <= -IMU_GYRO_SAT_RAW))
  {
    gz_saturated = 1U;
    stats.saturated++;
#if IMU_GAP_FILL
    /* 【补帧】饱和值 = 缺样（不入历史、不积分）。 */
    if (enabled && generation == s_gap_generation)
    {
      imu_gap_on_miss(&s_gap, now, HAL_GetTick(), SystemCoreClock);
    }
#endif
  }
  else
  {
    gz_saturated = 0U;
    /* 航向积分：中值去尖峰 + 静止时零偏跟踪（gyro_filter_step），再乘真实 dt。
     * 结果归一到 (-180, 180]，否则长时间单向转会把角度越积越大。 */
#if IMU_GAP_FILL
    if (enabled && generation == s_gap_generation)
    {
      float rate = gyro_filter_step(&s_gf, gzr, IMU_GYRO_SENS, s_wheels_still, dt);
      float fill = 0.0f;
      uint32_t sample_ms = HAL_GetTick();

      if (triggered && s_trigger_known && trigger - s_last_valid_trigger > 1U &&
          !s_gap.missed)
      {
        imu_gap_on_miss(&s_gap, now, sample_ms, SystemCoreClock);
      }
      imu_gap_step_t step = imu_gap_on_sample(&s_gap, rate, now, sample_ms,
                                              SystemCoreClock, &fill);
      if (step != IMU_GAP_STEP_INVALID)
      {
        s_trigger_known = triggered;
        s_last_valid_trigger = trigger;
      }
      heading_deg += (step == IMU_GAP_STEP_NORMAL) ? rate * dt : fill;
    }
    else
#endif
    {
      heading_deg += gyro_filter_step(&s_gf, gzr, IMU_GYRO_SENS, s_wheels_still, dt) * dt;
    }
    bias_gz = s_gf.bias_dps;
  }
  heading_deg = angle_wrap180_cc(heading_deg);   /* bounded; was a while loop */

  if (stats.samples == 0U)
  {
    stats.first_sample_ms = HAL_GetTick();
  }
  stats.samples++;
  last_read_ticks = stats.ticks;
  last_read_skipped = stats.skipped;
  last_read_errors = stats.errors;
  last_ms = HAL_GetTick();
  if (gz_saturated != 0U)
  {
    fresh_samples = 0U;
  }
  else if (fresh_samples < IMU_READY_SAMPLES)
  {
    fresh_samples++;
  }
  return 0;
}

#if IMU_GAP_FILL
int imu_sample_once(void) { return imu_sample(0U); }
int imu_sample_triggered(void) { return imu_sample(1U); }
#endif

uint8_t imu_ready(void)
{
  return (fresh_samples >= IMU_READY_SAMPLES &&
          (uint32_t)(HAL_GetTick() - last_ms) < IMU_STALE_MS) ? 1U : 0U;
}

static uint8_t imu_sample_expired(uint32_t timeout_ms)
{
  return (stats.samples == 0U || (uint32_t)(HAL_GetTick() - last_ms) >= timeout_ms) ? 1U : 0U;
}

uint8_t imu_stale(void)
{
  return imu_sample_expired(IMU_STALE_MS);
}

uint8_t imu_nav_stop_due(void)
{
  return imu_sample_expired(150U);
}

void imu_get_outage(imu_outage_t *out)
{
  out->age_ms = HAL_GetTick() - last_ms;
  out->ticks = stats.ticks - last_read_ticks;
  out->skipped = stats.skipped - last_read_skipped;
  out->read_errors = stats.errors - last_read_errors;
  out->last_i2c_rc = last_i2c_rc;
}

void imu_get(imu_sample_t *out)
{
  if (out == NULL)
  {
    return;
  }
  out->heading_deg = heading_deg;
  out->gz_dps = gz_dps;
  out->ax_g = ax_g;
  out->ay_g = ay_g;
  out->saturated = gz_saturated;
  out->valid = (imu_stale() == 0U && (gz_saturated != 0U || fresh_samples >= IMU_READY_SAMPLES)) ? 1U : 0U;
}

void imu_get_stats(imu_stats_t *out)
{
  if (out == NULL)
  {
    return;
  }
  memcpy(out, &stats, sizeof(*out));
}

void imu_set_wheels_still(uint8_t still)
{
  s_wheels_still = (still != 0U) ? 1U : 0U;
}

void imu_get_filter(float *bias_dps, uint32_t *spikes, uint32_t *zupt_samples)
{
  if (bias_dps != NULL)     { *bias_dps = s_gf.bias_dps; }
  if (spikes != NULL)       { *spikes = s_gf.spikes; }
  if (zupt_samples != NULL) { *zupt_samples = s_gf.zupt_samples; }
}

#if IMU_GAP_FILL
/* ========================================================================== */
/* 【补帧】readers of the gap state (imu_gap.h section 2)                      */
/* ========================================================================== */
/* Short, memory-only critical sections: a consistent copy of a few words
 * against the higher-priority IMU task.  They nest inside pose_lock(). */
uint8_t imu_gap_live_enabled(void) { return s_gap_enabled; }

int imu_gap_live_set_enabled(uint8_t on)
{
  int accepted = 0;
  taskENTER_CRITICAL();
  /* Keep the map trust latch across a switch. Once a long gap invalidates
   * the map, require the existing clear/realign operation first. */
  if (on == s_gap_enabled)
  {
    accepted = 1;
  }
  else if (!s_gap.map_untrusted && !s_gap.missed)
  {
    s_gap_enabled = on;
    s_gap_generation++;
    imu_gap_init(&s_gap);
    s_trigger_known = 0U;
    accepted = 1;
  }
  taskEXIT_CRITICAL();
  return accepted;
}

void imu_gap_live_view(imu_gap_view_t *out)
{
  if (out == NULL)
  {
    return;
  }
  taskENTER_CRITICAL();
  /* While a zero is pending the old frame's prediction is withheld. */
  imu_gap_view(&s_gap, heading_deg, (reset_heading_req == 0U) ? 1U : 0U,
               DWT->CYCCNT, HAL_GetTick(), SystemCoreClock, out);
  taskEXIT_CRITICAL();
}

uint8_t imu_gap_live_map_ok(void)
{
  uint8_t ok;

  taskENTER_CRITICAL();
  ok = imu_gap_map_ok(&s_gap, DWT->CYCCNT, HAL_GetTick(), SystemCoreClock);
  taskEXIT_CRITICAL();
  return ok;
}

uint8_t imu_gap_live_beam_ok(uint32_t stamp_ms)
{
  uint8_t ok;

  taskENTER_CRITICAL();
  ok = imu_gap_beam_ok(&s_gap, stamp_ms, DWT->CYCCNT, HAL_GetTick(), SystemCoreClock);
  taskEXIT_CRITICAL();
  return ok;
}

void imu_gap_live_end_segment(void)
{
  imu_gap_end_segment(&s_gap);
  s_trigger_known = 0U;
}

void imu_gap_live_request_realign(void)
{
  s_gap_realign_req = 1U;
}

void imu_gap_live_stats(imu_gap_stats_t *out)
{
  if (out == NULL)
  {
    return;
  }
  taskENTER_CRITICAL();
  *out = s_gap.stats;
  taskEXIT_CRITICAL();
}
#endif /* IMU_GAP_FILL */
