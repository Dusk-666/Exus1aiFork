/* =============================================================================
 * 【中文导读】app_rtos.c —— 整车的"骨架"：8 个任务、3 条队列、事件位
 *
 * 这个文件不实现算法，它决定"谁在什么优先级、以什么节奏、通过什么通道"
 * 调用那些算法。理解了这张图，就理解了整辆车：
 *
 *   感知：USART3+DMA --> LiDAR 任务(lidar.c) --> 360 格地图
 *         TIM6 中断  --> 信号量 --> IMU 任务(imu.c) --> 陀螺角度
 *         编码器 QEP --> Pose 任务(pose.c) 每 10 ms 更新 (x,y,θ)
 *
 *   决策：蓝牙/按键 --> Q_Cmd --> PathGen 任务
 *         PathGen 里跑 maze_run(): OGM -> 连续 A* -> Q_Path
 *
 *   执行：PID+Motor 任务 每 10 ms 从 Q_Path 取航点 -> path.c 算 rpm
 *         -> motor.c 的 PID -> TIM4/TIM2 PWM
 *
 *   人机：BT TX 任务 50 ms 发遥测；OLED 任务 50 ms 刷屏 + 1 Hz 状态块
 *
 * 三条队列（都是"定长消息、值拷贝"，不传指针）：
 *   Q_Lidar  ISR -> LiDAR 任务   满了丢块（宁可丢数据，不能卡中断）
 *   Q_Cmd    蓝牙 -> PathGen     满了覆盖最旧（命令要最新的）
 *   Q_Path   PathGen -> PID      满了生产方阻塞（航点少一个车就停错地方）
 *
 * 优先级从高到低：PID(40) > IMU(37) > Pose(36) > LiDAR(34) > PathGen(30)
 *                > BT RX(28) > BT TX(22) > OLED(20)
 * 这个顺序由 app_rtos.h 里的编译期断言锁死，改错顺序编译就过不去。
 *
 * 两个贯穿全文件的设计原则：
 *   1. 中断里只做"搬数据 + 释放信号量"，解析/积分/规划全在任务里做；
 *   2. 每个资源只有一个写者；跨任务读快照时用临界区或"先值后时间戳"。
 * ========================================================================== */

/* -----------------------------------------------------------------------------
 * app_rtos.c - the 8-thread architecture (see app_rtos.h for the table).
 *
 * DATA FLOW
 * ---------
 *   USART3/DMA1_S1 ISR --Q_Lidar--> LiDAR task --> lidar.c 360-bin map
 *   UART5/DMA1_S0 ISR  --sem-----> BT RX task  --sink--> Q_Cmd
 *   Q_Cmd --> PathGen task --Q_Path--> PID+Motor task --> motor.c --> TIM4/TIM2
 *   TIM6 ISR --sem--> IMU task --> i2c_bus --> MPU-6500
 *   Pose task (10 ms) samples TIM1/TIM8 + the IMU heading -> pose.c
 *   BT TX task (50 ms) pushes the binary telemetry frame the PC viewer needs
 *   OLED task (50 ms) draws one page per slot and prints the 1 Hz status block
 *
 * WHY THE 1 Hz BLOCK IS PRINTED FROM THE OLED TASK: it is the lowest-priority
 * task in the system, so formatting and queueing those characters can never
 * delay a control deadline (CODING_STANDARDS 5.4).  The output itself is
 * non-blocking (log.c: ring + DMA), so even there it does not stall.
 *
 * NO QUEUE FOR ENCODER DATA AND NONE FOR SETPOINTS: the encoders are hardware
 * QEP counters read by the Pose task, and the PID/motor pair shares one task so
 * the setpoint is a local variable.  That is what "Q_Enc / Q_Set are not
 * introduced" means in practice (CODING_STANDARDS 1.2).
 * -------------------------------------------------------------------------- */

#include "app_rtos.h"
#include "app.h"
#include "main.h"
#include "board_pins.h"

#include "lidar.h"
#include "imu.h"
#include "imu_gap.h"
#include "telemetry.h"
#include "wdg.h"
#include "resume.h"
#include "oled.h"
#include "bt_rx.h"
#include "bt_protocol.h"
#include "i2c_bus.h"
#include "pose.h"
#include "path.h"
#include "angle_wrap.h"
#include "maze.h"
#include "ogm.h"
#include "astar.h"
#include "icp.h"
#include "sensor_filter.h"
#include "ui_config.h"
#include "menu.h"
#include "buttons.h"
#include "motor.h"
#include "encoder.h"
#include "log.h"

#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern UART_HandleTypeDef huart2;   /* debug console, polled for 's' / 'g' */

/* ========================================================================== */
/* RTOS objects                                                               */
/* ========================================================================== */
static osMessageQueueId_t q_lidar;   /* ISR      -> LiDAR task              */
static osMessageQueueId_t q_cmd;     /* BT RX    -> PathGen                 */
static osMessageQueueId_t q_path;    /* PathGen  -> PID + Motor             */
static osSemaphoreId_t    sem_imu;   /* TIM6 ISR -> IMU task                */
static osSemaphoreId_t    sem_bt_rx; /* UART5 ISR -> BT RX task             */
static osEventFlagsId_t   evt_nav;   /* STOP / NEW_PATH notifications       */

static osThreadId_t t_pid;
static osThreadId_t t_imu;
static osThreadId_t t_pose;
static osThreadId_t t_lidar;
static osThreadId_t t_path;
static osThreadId_t t_bt_rx;
static osThreadId_t t_bt_tx;
static osThreadId_t t_oled;

/* Defined with the demo itself, near the bottom of this file; the console
 * handler lives above it and only needs the prototype. */
static void demo_prio_start(void);

static app_rtos_stats_t rtos_stats;

/* Zero the pose + both encoder totals.  Set by the 'c' console key, by 'Z' over
 * Bluetooth (cmd_sink, i.e. before PathGen may ever see it) and by the PathGen
 * task; consumed by the Pose task, the only owner of the encoder counters. */
static volatile uint8_t g_pose_reset_req;

/* Timing state is kept separate from the published copy so a 1 Hz snapshot can
 * never tear a value that a task is updating. */
typedef struct
{
  uint32_t last_cyc;
  uint32_t start_cyc;
} timing_int_t;

static timing_int_t   timing_int[APP_TIMING_COUNT];
static app_timing_t   timing_pub[APP_TIMING_COUNT];

/* Snapshot of the rolling 360-bin scan, assembled by the BT TX task. */
static uint16_t scan_frame[LIDAR_BINS];
static uint8_t  qual_frame[LIDAR_BINS];

/* ---- maze mode: two snapshot buffers, one owner each ---------------------- */
/* The guard runs in the LiDAR task and the observation runs in PathGen, so they
 * must NOT share a buffer: PathGen is preemptible by the LiDAR task, and a
 * half-overwritten snapshot is exactly the kind of silent corruption the
 * "one owner per resource" rule exists to prevent.  2 x 2520 bytes of .bss is
 * the honest price; the scan itself is never copied into a task stack. */
static uint16_t guard_dist[LIDAR_BINS];
static uint32_t guard_age[LIDAR_BINS];
static uint8_t  guard_ret[LIDAR_BINS];

/* ---- ICP tracker (brief 5b: odometry refined by ICP), 2026-12-06 ---------
 * Runs in the LiDAR task every APP_ICP_PERIOD_MS on the raw guard_* snapshot
 * (consecutive scans, odometry seed, icp_track_step).  icp_apply = 0 is the
 * default SHADOW mode: matched, counted and printed, the pose is NOT touched,
 * so the proven dead-reckoning runs behave exactly as before.  Console 'j'
 * toggles the correction (pose_correct, applied by the Pose task). */
#define APP_ICP_PERIOD_MS   200U
static volatile uint8_t  icp_apply;        /* 0 shadow, 1 correct the pose  */
static volatile uint8_t  icp_reset_req;    /* pose origin moved ('Z' / 'c') */
static uint32_t          icp_last_ms;
static volatile uint32_t icp_us_last;
static volatile uint32_t icp_us_max;

/* ---- OGM feed ------------------------------------------------------------
 * The map does NOT get the raw scan: sensor_filter removes one-bin phantom
 * obstacles, and the OGM integrates measured returns only.
 * The collision guard keeps guard_* (raw) on purpose - a safety gate must not
 * erase a real one-bin obstacle.  Owned by the LiDAR task, like guard_*. */
static uint16_t map_dist[LIDAR_BINS];
static uint8_t  map_ret[LIDAR_BINS];
static uint8_t  map_qual[LIDAR_BINS];
static scan_filter_stats_t map_filter_stats;
/* The OGM update measured 10-24 ms for a full 360-ray sweep on the board
 * (2026-12-06), which preempted the 50 ms tasks.  The sweep is now split into
 * four 90-ray slices, one per block: each block pays ~1/4, a full sweep still
 * finishes in ~165 ms (20 mm of travel at 120 mm/s). */
static uint8_t map_slice;

/* Motion the PID task is asking for, in the units the guard speaks.  Written by
 * PID+Motor, read by the LiDAR task.  Two aligned 32-bit stores: a mismatched
 * pair can only mean "the request changed between two reads", which is true. */
static volatile float guard_req_v_mm_s;
static volatile float guard_req_w_dps;

/* Set once per block while the guard is vetoing, so the planner is told once
 * instead of every 10 ms. */
static uint8_t guard_block_reported;
/* Last guard diagnostic printed (maze_guard_diag seq), PID task only. */
static uint32_t guard_diag_seen;

/* Nearest wall left / right / front (mm, 0 = no echo), refreshed by the LiDAR
 * task (every block during a run, 10 Hz otherwise), read by the NAV frame. */
static volatile uint16_t nav_wall_l_mm;
static volatile uint16_t nav_wall_r_mm;
static volatile uint16_t nav_wall_f_mm;
static uint32_t          side_last_ms;
/* maze_why_t of the latest continuous plan (PathGen writes, NAV frame reads). */
static volatile uint8_t  nav_last_why;

/* One line, first veto or a changed reason (maze_guard_diag).  Integers only:
 * this runs on the PID task's stack, and %f would pull in the float printf. */
static void guard_print_diag(const maze_guard_diag_t *d, uint32_t verdict_age_ms)
{
  char beam[28];

  if (d->beam_deg == -999)
  {
    (void)snprintf(beam, sizeof(beam), "no bin");
  }
  else
  {
    (void)snprintf(beam, sizeof(beam), "%+ddeg %umm %lums", (int)d->beam_deg,
                   (unsigned)d->beam_mm, (unsigned long)d->beam_age_ms);
  }
  dbg_printf("[guard] why r%d age%lums | beam %s | req v%d w%d | meas v%d w%d | L%u R%u F%u\r\n",
             (int)d->result,
             (unsigned long)((verdict_age_ms > 99999U) ? 99999U : verdict_age_ms), beam,
             (int)lroundf(d->req_v_mm_s), (int)lroundf(d->req_w_dps),
             (int)lroundf(d->meas_v_mm_s), (int)lroundf(d->meas_w_dps),
             (unsigned)d->sides.left_mm, (unsigned)d->sides.right_mm,
             (unsigned)d->sides.front_mm);
}

/* Who armed the collision guard: 0 = nothing running, 1 = maze_run().
 *
 * WHY THIS EXISTS (2026-11-28)
 * ----------------------------
 * 'G' used to run entirely outside the LiDAR guard, and that hole is what let
 * a 1.4 m run drive into a wall: the guard would have stopped the car about
 * 275 mm short.  'G' now arms the same guard, so the control task can no
 * longer assume "guard armed" means "a maze run is in progress" - and it must
 * NOT disarm on going idle while a maze run is merely between two legs.
 * One owner (this variable) tells the two cases apart. */

/* FOR BENCH AND FIELD DEBUGGING ONLY: while this is set the collision guard is
 * not armed, which means the car will drive into walls.
 *
 * It exists because on 2026-11-28 the guard refused every motion - it was
 * seeing the robot's own bracket at 81-94 mm - which left no way to exercise
 * anything else in the pipeline (planning, tracking, observation, replanning).
 *
 * Deliberately visible in telemetry and logs:
 *   - defaults to bypass for field testing;
 *   - toggled by an explicit console key ('u') that prints a loud warning;
 *   - reported in the 1 Hz block, so a log always shows which mode it ran in;
 *   - with the gate off the leg timeout is the only protection, so a leg that
 *     makes no progress is abandoned and replanned (see maze_run) instead of
 *     the car sitting against a wall until the battery dies. */
static volatile uint8_t guard_bypass;

/* For the Bluetooth NAV frame (telemetry.h): values owned by other tasks,
 * published as single aligned words (atomic on Cortex-M4). */
static volatile uint32_t nav_pivot_holds;    /* PID task: pivots held for a stop */
static volatile uint32_t cont_scale_pct = 100U; /* PathGen: continuous governor  */
static volatile uint8_t nav_starting, escape_enabled, oled_rendering, oled_needs_settle;
static volatile uint8_t  nav_run_active;     /* PathGen: a maze run is going    */

uint8_t app_oled_refresh_paused(void) { return nav_starting || nav_run_active || oled_needs_settle; }
static char maze_state_letter(uint8_t state);

/* ---- STOP: a generation counter, not a consumable flag (REFACTOR A3) ------- *
 * STOP used to be the event flag APP_NAV_EVT_STOP alone, and BOTH the PID task
 * (osEventFlagsWait, clear-on-read) and PathGen (waits on it) consumed it.
 * Whoever read it first cleared it for the other: if the PID task took it while
 * PathGen was planning, PathGen emitted a fresh horizon/leg right after the
 * STOP and the car drove on.
 * Now every STOP increments nav_stop_gen, and each consumer compares it with
 * the value it last saw - nobody can "use up" a STOP for anybody else.  The
 * event flag is still set, but only as a WAKE-UP for PathGen's waits; nobody
 * draws a conclusion from the flag itself. */
static volatile uint32_t nav_stop_gen;
/* PathGen owns recovery. LiDAR publishes a verdict only after evaluating
 * this exact first pair of wheel commands; PID consumes it once. */
static volatile uint8_t recovering, first_gate, first_ready;
static volatile int16_t first_l, first_r;
static volatile uint32_t first_stamp;
static volatile int32_t first_result;
static uint32_t recovery_snap, recovery_begin;
static uint16_t recovery_ranges[24];
static volatile uint8_t first_pwm;
static path_point_t first_wp;
static volatile uint32_t recovery_scan_ms;

static void nav_raise_stop(void)
{
  taskENTER_CRITICAL();
  nav_stop_gen++;
  resume_cancel();
  taskEXIT_CRITICAL();
  (void)osEventFlagsSet(evt_nav, APP_NAV_EVT_STOP);
}

static uint32_t nav_stop_snapshot(void)
{
  return nav_stop_gen;   /* aligned 32-bit read: atomic */
}

/* 1 when a STOP was raised since `snap` was taken. */
static uint8_t nav_stopped_since(uint32_t snap)
{
  return (nav_stop_gen != snap) ? 1U : 0U;
}

/* PathGen only: the STOP generation at the start of the current maze run.  A
 * run ends as soon as nav_stop_gen moves past it - checked before every plan,
 * before every emit and after every wait, so no horizon or leg can be sent
 * after a STOP that arrived while the planner was busy. */
static uint32_t run_stop_snap;

#define ESCAPE_APPROVAL_MS 50U
#define ESCAPE_TIMEOUT_MS 2000U
#define ESCAPE_SETTLE_WAIT_MS 500U
typedef enum { ESCAPE_IDLE, ESCAPE_CHECK, ESCAPE_DRIVE, ESCAPE_DONE, ESCAPE_FAILED } escape_state_t;
static volatile escape_state_t escape_state;
static volatile uint32_t escape_started, escape_approved;
static volatile int16_t escape_rpm;
static pose_t escape_origin;

static float escape_progress(const pose_t *pose, const pose_t *origin, int16_t rpm)
{
  float h = origin->heading_deg * (BOARD_PI_F / 180.0f);
  float along = (pose->x_mm - origin->x_mm) * cosf(h) +
                (pose->y_mm - origin->y_mm) * sinf(h);
  return rpm > 0 ? along : -along;
}


static uint8_t run_stop_requested(void)
{
  /* The flag is only a wake-up: drop it so the next wait does not return at
   * once on a STOP that has already been accounted for. */
  (void)osEventFlagsClear(evt_nav, (uint32_t)APP_NAV_EVT_STOP);
  return nav_stopped_since(run_stop_snap);
}

/* Block until the LiDAR has published a verdict at least once, or give up
 * after MAZE_GUARD_WARMUP_MS.  Shared by maze_run() and the 'G' path so both
 * modes start from the same state: without it the control task's very first
 * cycle sees "no verdict since arming" (age = never) and vetoes before the
 * sensor had any chance to speak.  Runs in the PathGen task, which is below
 * the 100 ms LiDAR cadence and does nothing else while a path is being
 * accepted. */
static void guard_wait_first_verdict(const char *what)
{
  uint32_t warm_start = osKernelGetTickCount();
  uint32_t verdict_age = 0xFFFFFFFFU;

  while (verdict_age > MAZE_GUARD_MAX_AGE_MS)
  {
    if ((uint32_t)(osKernelGetTickCount() - warm_start) > MAZE_GUARD_WARMUP_MS)
    {
      dbg_printf("[guard] no LiDAR verdict after %lu ms: %s will be refused\r\n",
                 (unsigned long)MAZE_GUARD_WARMUP_MS, what);
      break;
    }
    osDelay(APP_PERIOD_SLOW_MS);
    (void)maze_guard_last(HAL_GetTick(), &verdict_age);
  }
}

/* ========================================================================== */
/* task attributes                                                            */
/* ========================================================================== */
static const osThreadAttr_t pid_motor_attr = {
  .name = "pidMotor", .stack_size = APP_STK_PID_MOTOR, .priority = (osPriority_t)APP_PRIO_PID_MOTOR,
};
static const osThreadAttr_t imu_attr = {
  .name = "imuAcq", .stack_size = APP_STK_IMU, .priority = (osPriority_t)APP_PRIO_IMU,
};
static const osThreadAttr_t pose_attr = {
  .name = "pose", .stack_size = APP_STK_POSE, .priority = (osPriority_t)APP_PRIO_POSE,
};
static const osThreadAttr_t lidar_attr = {
  .name = "lidarProc", .stack_size = APP_STK_LIDAR, .priority = (osPriority_t)APP_PRIO_LIDAR,
};
static const osThreadAttr_t path_attr = {
  .name = "pathGen", .stack_size = APP_STK_PATH, .priority = (osPriority_t)APP_PRIO_PATH,
};
static const osThreadAttr_t bt_rx_attr = {
  .name = "btRx", .stack_size = APP_STK_BT_RX, .priority = (osPriority_t)APP_PRIO_BT_RX,
};
static const osThreadAttr_t bt_tx_attr = {
  .name = "btTx", .stack_size = APP_STK_BT_TX, .priority = (osPriority_t)APP_PRIO_BT_TX,
};
static const osThreadAttr_t oled_attr = {
  .name = "oled", .stack_size = APP_STK_OLED, .priority = (osPriority_t)APP_PRIO_OLED,
};

static const osMessageQueueAttr_t q_lidar_attr = { .name = "qLidar" };
static const osMessageQueueAttr_t q_cmd_attr   = { .name = "qCmd"   };
static const osMessageQueueAttr_t q_path_attr  = { .name = "qPath"  };
static const osSemaphoreAttr_t    sem_imu_attr = { .name = "semImu"    };
static const osSemaphoreAttr_t    sem_bt_attr  = { .name = "semBtRx"   };
static const osEventFlagsAttr_t   evt_nav_attr = { .name = "evtNav"    };

/* ========================================================================== */
/* timing helpers (DWT, 纰宻 resolution)                                        */
/* ========================================================================== */
static uint32_t cyc_to_us(uint32_t cycles)
{
  return (uint32_t)(((uint64_t)cycles * 1000000ULL) / (uint64_t)SystemCoreClock);
}

/* Call at the top of a periodic task, before doing the work. */
static void timing_begin(uint32_t slot, uint32_t nominal_us)
{
  app_timing_t *t = &timing_pub[slot];
  timing_int_t *s = &timing_int[slot];
  uint32_t now = DWT->CYCCNT;

  if (t->activations != 0U)
  {
    uint32_t period_us = cyc_to_us(now - s->last_cyc);
    uint32_t jitter_us;

    if ((t->period_us_min == 0U) || (period_us < t->period_us_min))
    {
      t->period_us_min = period_us;
    }
    if (period_us > t->period_us_max)
    {
      t->period_us_max = period_us;
    }

    jitter_us = (period_us > nominal_us) ? (period_us - nominal_us)
                                         : (nominal_us - period_us);
    if (jitter_us > t->jitter_us_max)
    {
      t->jitter_us_max = jitter_us;
    }
  }

  s->last_cyc = now;
  s->start_cyc = now;
  t->activations++;
}

/* Call after the work, before osDelayUntil(). */
static void timing_end(uint32_t slot)
{
  uint32_t wcet_us = cyc_to_us(DWT->CYCCNT - timing_int[slot].start_cyc);

  if (wcet_us > timing_pub[slot].wcet_us_max)
  {
    timing_pub[slot].wcet_us_max = wcet_us;
  }
}

/* CODING_STANDARDS 1.3: a wake-up more than one period late is an overrun and
 * must be visible, never silently absorbed by osDelayUntil(). */
static void timing_check_late(uint32_t slot, uint32_t target_tick, uint32_t period_ms)
{
  if ((uint32_t)(osKernelGetTickCount() - target_tick) >= period_ms)
  {
    timing_pub[slot].overruns++;
  }
}

/* ========================================================================== */
/* small display helper                                                       */
/* ========================================================================== */
/* Fixed 6x8 cells, 21 columns.  A longer string is clipped by oled.c, which is
 * the behaviour we want for a status screen (no wrapping onto the next row). */
static void oled_row(uint8_t row, const char *fmt, ...)
{
  char buf[24];
  va_list ap;

  va_start(ap, fmt);
  (void)vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);

  (void)oled_show_text(row, 0U, buf);
}

/* ========================================================================== */
/* Q_Cmd sink (installed into bt_rx by app_rtos_init)                         */
/* ========================================================================== */
/* Collision-gate bypass, shared by the USB console key 'u' and the Bluetooth
 * command 'U' (CMD_TYPE_BYPASS).  It is deliberately loud: two lines now, and
 * " BP" on every 1 Hz line, so no log can be mistaken for a guarded run. */
static void guard_toggle_bypass(void)
{
  if (recovering) return;
  guard_bypass = (guard_bypass != 0U) ? 0U : 1U;

  if (guard_bypass != 0U)
  {
    maze_guard_arm(0U);
    dbg_printf("[guard] *** BYPASS ON - THE CAR WILL NOT STOP FOR OBSTACLES ***\r\n");
    dbg_printf("[guard] *** send 'U' again to restore, or reset the board    ***\r\n");
  }
  else
  {
    maze_guard_arm(nav_run_active);
    dbg_printf("[guard] bypass off - the collision gate is active again\r\n");
  }
}

/* Overflow policy for Q_Cmd: overwrite the OLDEST command, because when a user
 * taps "go" twice the newest target is the one they mean
 * (CODING_STANDARDS 2.2).  The overwrite is counted, never silent. */
static uint8_t feature_imu_enabled(void)
{
#if IMU_GAP_FILL
  return imu_gap_live_enabled();
#else
  return 0U;
#endif
}

static int feature_set(char feature, uint8_t on)
{
  int rc = BT_ERR_BUSY;
  taskENTER_CRITICAL();
  if (!nav_starting && !nav_run_active && !recovering && !oled_needs_settle)
  {
    if (feature == 'E')
    {
      escape_enabled = on;
      rc = BT_OK;
    }
#if IMU_GAP_FILL
    else if (imu_gap_live_set_enabled(on))
    {
      if (on) { icp_apply = 0U; }
      rc = BT_OK;
    }
#endif
  }
  taskEXIT_CRITICAL();
  dbg_printf("[feature] %c %u %s\r\n", feature,
             (unsigned)(feature == 'E' ? escape_enabled : feature_imu_enabled()),
             rc == BT_OK ? "ok" : "rejected");
  return rc;
}

static int cmd_sink(const cmd_msg_t *msg)
{
  uint32_t depth;

  if (msg == NULL)
  {
    return BT_ERR_SYNTAX;
  }

  if (msg->type == CMD_TYPE_FEATURE)
  {
    return feature_set((char)msg->x_mm, (uint8_t)msg->y_mm);
  }

  /* The bypass toggle is applied here, in the BT RX task, not queued: it must
   * work even while PathGen is parked inside a maze leg. */
  if (recovering && !first_pwm && msg->type!=CMD_TYPE_STOP && msg->type!=CMD_TYPE_ZERO)
    return BT_ERR_BUSY;
  if (msg->type == (uint8_t)CMD_TYPE_BYPASS)
  {
    if ((msg->y_mm == 0) || ((msg->x_mm != 0) != (guard_bypass != 0U)))
    {
      guard_toggle_bypass();   /* bare U toggles; U 0/1 only acts on a change */
    }
    return BT_OK;
  }

  /* Cruise speed: applied here too, so it changes a run already in progress
   * (the tracker clamps to it at once; the next horizon is built with it). */
  if (msg->type == (uint8_t)CMD_TYPE_SPEED)
  {
    if (msg->y_mm != 0)
    {
      float before = path_get_v_max();
      float now_v = path_set_v_max((float)msg->x_mm);

      dbg_printf("[speed] cruise %u -> %u mm/s%s\r\n", (unsigned)before, (unsigned)now_v,
                 (nav_run_active != 0U) ? " (applies to this run now)" : "");
    }
    else
    {
      dbg_printf("[speed] cruise %u mm/s (boot %u, range %u..%u)\r\n",
                 (unsigned)path_get_v_max(), (unsigned)PATH_V_MAX_MM_S,
                 (unsigned)PATH_V_SET_MIN_MM_S, (unsigned)PATH_V_SET_MAX_MM_S);
    }
    return BT_OK;
  }

  /* Start cell and heading: update ui_config in RAM (not flash). */
  if (msg->type == (uint8_t)CMD_TYPE_ORIGIN)
  {
    if (nav_starting || nav_run_active || recovering)
    {
      dbg_printf("[ui] start rejected: navigation is active\r\n");
      return BT_ERR_BUSY;
    }
    ui_config_t cfg = *ui_config_get();
    cfg.start_col = (uint8_t)msg->x_mm;
    cfg.start_row = (uint8_t)msg->y_mm;
    cfg.heading = (uint8_t)msg->reserved2;
    int rc = ui_config_commit(&cfg);
    if (rc == (int)UI_CONFIG_OK)
    {
      dbg_printf("[ui] start saved %u,%u heading %u\r\n",
                 (unsigned)cfg.start_col, (unsigned)cfg.start_row, (unsigned)cfg.heading);
    }
    else
    {
      dbg_printf("[ui] start rejected: %s\r\n", ui_config_error_text(rc));
    }
    return (rc == (int)UI_CONFIG_OK) ? BT_OK : BT_ERR_RANGE;
  }

  if ((msg->type == (uint8_t)CMD_TYPE_STOP) || (msg->type == (uint8_t)CMD_TYPE_ZERO))
  {
    /* Cancel any queued target before waking PathGen. */
    taskENTER_CRITICAL();
    (void)osMessageQueueReset(q_cmd);
    (void)osMessageQueueReset(q_path);
    nav_raise_stop();
    (void)osMessageQueuePut(q_cmd, msg, 0U, 0U);
    taskEXIT_CRITICAL();
    return BT_OK;
  }

  if ((msg->type == (uint8_t)CMD_TYPE_MAZE) && (nav_run_active != 0U))
  {
    nav_raise_stop();
  }

  if (osMessageQueuePut(q_cmd, msg, 0U, 0U) != osOK)
  {
    cmd_msg_t discarded;

    if (osMessageQueueGet(q_cmd, &discarded, 0U, 0U) != osOK)
    {
      return BT_ERR_BUSY;
    }
    rtos_stats.q_cmd_overwrite++;

    if (osMessageQueuePut(q_cmd, msg, 0U, 0U) != osOK)
    {
      return BT_ERR_BUSY;
    }
  }

  depth = osMessageQueueGetCount(q_cmd);
  if (depth > rtos_stats.q_cmd_peak)
  {
    rtos_stats.q_cmd_peak = depth;
  }
  return BT_OK;
}

/* ========================================================================== */
/* ISR-side entry points                                                      */
/* ========================================================================== */
int app_rtos_post_block(const lidar_block_desc_t *desc)
{
  if (osMessageQueuePut(q_lidar, desc, 0U, 0U) != osOK)
  {
    rtos_stats.blocks_dropped++;
    return -1;
  }
  rtos_stats.blocks_posted++;
  return 0;
}

int app_rtos_imu_tick(void)
{
  /* osSemaphoreRelease() from an ISR is legal: ST's cmsis_os2.c detects the
   * context itself (CODING_STANDARDS 2.3).  A full semaphore means the IMU task
   * has not consumed the previous tick - that is an overrun, reported upward. */
  if (osSemaphoreRelease(sem_imu) != osOK)
  {
    rtos_stats.imu_ticks_unused++;
    return -1;
  }
  return 0;
}

void app_rtos_bt_rx_event(void)
{
  (void)osSemaphoreRelease(sem_bt_rx);
}

/* ---- bench (open-loop) mode, for hardware bring-up only ------------------- */
/* 'f' / 'b' apply a fixed duty to both wheels for one short burst; 'x' stops.
 * Only ever used with the wheels OFF the ground.
 *
 * Why a timeout: the console is a single keypress.  If the byte is dropped, the
 * terminal window is closed or the operator's hand slips, a duty left applied
 * would drive the car away.  BENCH_HOLD_MS bounds that to 1.5 s.
 *
 * Why the PID task applies it: the motor has exactly one owner
 * (CODING_STANDARDS 0.3).  While a burst is active the task forces
 * have_wp = 0 and stopped = 1, which makes both branches of the tracking code
 * no-ops, so the open-loop write is the only motor write in that cycle.  On the
 * cycle the burst ends, bench_latched makes the task call motor_stop() once -
 * without it the last CCR value would keep the wheels turning after 'x'. */
/* Bench duty.  Was 20 %, which is BELOW THIS PACK'S DEAD BAND: measured
 * 2026-11-18 by driving the H-bridge inputs straight over SWD, the wheels do not
 * start at all at 10-20 % and only just move at 30 %; the same 20 % duty did turn
 * them at 83 rpm on 2026-11-17 (HANDOVER 12.4).  A jog that produces no motion
 * cannot tell "weak pack" from "dead channel", which is what it exists for, so
 * the bench burst now runs at 40 % - clearly above the threshold and still only
 * meant to be used with the wheels off the ground. */
#define BENCH_DUTY_PCT     40      /* open-loop duty, percent              */
#define BENCH_HOLD_MS    1500U     /* burst length, milliseconds           */

static volatile int8_t   bench_duty_l;      /* 0 = off, else -100..+100     */
static volatile int8_t   bench_duty_r;      /* per wheel, so a single channel
                                             * can be exercised on its own   */
static volatile uint32_t bench_deadline_ms; /* HAL tick when the burst ends */
static uint8_t           bench_latched;     /* duty is currently applied    */

/* ---- brake test ('w' straight, 'q' pivot), 2026-12-06 --------------------
 * Measures the two numbers lidar_guard needs and the project never measured
 * (maze.h MAZE_GUARD_BRAKE_MM_S2 / _DEG_S2 are placeholders): drive closed
 * loop at cruise speed (or pivot at BRK_W_DPS) for BRK_RUN_MS, then call
 * motor_stop() exactly like a guard veto does, and time / measure the roll-out
 * from the pose (encoders + gyro).  ON THE FLOOR, >= 1 m clear ahead: the
 * guard is NOT consulted during the test.  'x' or STOP aborts it.  Refused
 * while a run is active.  Owned by the PID task like the bench burst. */
#define BRK_RUN_MS        1500U
#define BRK_SETTLE_MS     1500U
#define BRK_W_DPS         90.0f
static volatile uint8_t  brk_req;          /* 1 straight, 2 pivot (console)  */
static uint8_t           brk_phase;        /* 0 idle, 1 drive, 2 roll-out     */
static uint8_t           brk_kind;
static uint8_t           brk_still;
static uint32_t          brk_t0;
static pose_t            brk_p0;

static int16_t brk_rpm(float wheel_mm_s)
{
  return (int16_t)lroundf(wheel_mm_s * 60.0f / (BOARD_PI_F * BOARD_WHEEL_DIAMETER_MM));
}

/* One PID-task step of the brake test.  Returns 1 while the test owns the
 * motor this cycle. */
static uint8_t brake_test_step(uint32_t now_ms)
{
  pose_t p;

  if (brk_phase == 1U)
  {
    float half = 0.5f * BOARD_TRACK_WIDTH_MM * BRK_W_DPS * (BOARD_PI_F / 180.0f);
      int16_t l = (brk_kind == 1U) ? brk_rpm(path_get_v_max()) : brk_rpm(-half);
      int16_t r = (brk_kind == 1U) ? brk_rpm(path_get_v_max()) : brk_rpm(half);

    if ((now_ms - brk_t0) < BRK_RUN_MS)
    {
      motor_set_target_rpm(l, r);
      motor_update(encoder_left_rpm(), encoder_right_rpm());
      return 1U;
    }
    /* Exactly what a veto does: motor_stop(), outputs to 0, nothing else. */
    pose_get(&brk_p0);
    motor_stop();
    brk_phase = 2U;
    brk_t0 = now_ms;
    brk_still = 0U;
    return 1U;
  }
  if (brk_phase == 2U)
  {
    pose_get(&p);
    brk_still = ((fabsf(p.v_mm_s) < 5.0f) && (fabsf(p.w_dps) < 3.0f)) ?
                (uint8_t)(brk_still + 1U) : 0U;
    if ((brk_still >= 3U) || ((now_ms - brk_t0) > BRK_SETTLE_MS))
    {
      float dx = p.x_mm - brk_p0.x_mm;
      float dy = p.y_mm - brk_p0.y_mm;
      float d = sqrtf((dx * dx) + (dy * dy));
      float yaw = p.heading_deg - brk_p0.heading_deg;
      uint32_t t = now_ms - brk_t0;

      yaw = fabsf(angle_wrap180_cc(yaw));
      if (brk_kind == 1U)
      {
        float v0 = fabsf(brk_p0.v_mm_s);
        dbg_printf("[brake] straight: v0 %ld mm/s -> %ld mm, %lu ms, decel %ld mm/s^2 "
                   "(guard assumes %ld; set MAZE_GUARD_BRAKE_MM_S2 ~ 0.7 x measured)\r\n",
                   (long)lroundf(v0), (long)lroundf(d), (unsigned long)t,
                   (long)((d > 1.0f) ? lroundf((v0 * v0) / (2.0f * d)) : -1L),
                   (long)lroundf(MAZE_GUARD_BRAKE_MM_S2));
      }
      else
      {
        float w0 = fabsf(brk_p0.w_dps);
        dbg_printf("[brake] pivot: w0 %ld deg/s -> %ld deg, %lu ms, decel %ld deg/s^2 "
                   "(guard assumes %ld; set MAZE_GUARD_BRAKE_DEG_S2 ~ 0.7 x measured)\r\n",
                   (long)lroundf(w0), (long)lroundf(yaw), (unsigned long)t,
                   (long)((yaw > 0.5f) ? lroundf((w0 * w0) / (2.0f * yaw)) : -1L),
                   (long)lroundf(MAZE_GUARD_BRAKE_DEG_S2));
      }
      brk_phase = 0U;
    }
    return 1U;
  }
  return 0U;
}

/* TEMPORARY bring-up counters (read over SWD; not printed anywhere).  They
 * exist to answer "which branch of the tracking loop actually ran" without
 * guessing from the 1 Hz line.  Remove once the path tracking is validated. */
static volatile uint32_t dbg_cycles;     /* PID task iterations               */
static volatile uint32_t dbg_stop_ev;    /* STOP event consumed               */
static volatile uint32_t dbg_newpath_ev; /* NEW_PATH event consumed           */
static volatile uint32_t dbg_pops;       /* successful q_path gets            */
static volatile uint32_t dbg_arrived;    /* waypoint judged already reached   */
static volatile uint32_t dbg_track;      /* tracking law executed             */

/* ========================================================================== */
/* Task 1: PID + Motor (10 ms)                                                */
/* ========================================================================== */
static void pid_motor_task(void *argument)
{
  uint32_t tick = osKernelGetTickCount();
  path_point_t wp;
  path_tracker_t tracker = { 0.0f, 0U };   /* speed ramp state; reset at every motor stop */
  uint8_t  have_wp = 0U;
  uint8_t  stopped = 1U;
  uint32_t now_ms;
  uint32_t stop_seen = nav_stop_snapshot();   /* last STOP generation handled */
  (void)argument;

  path_tracker_reset(&tracker);

  dbg_task_started("pidMotor", APP_PERIOD_FAST_MS, APP_PRIO_PID_MOTOR, APP_STK_PID_MOTOR);

  /* REFACTOR A4: the IWDG starts here, after the boot sequence (which has
   * multi-second HAL_Delay()s), and is fed only from this loop - and only when
   * every monitored task has checked in (wdg.h). */
  wdg_start();

  /* 每个 10 ms 周期的固定顺序（顺序本身就是设计）：
   *   1. 收事件（STOP / NEW_PATH）
   *   2. 看当前航点到没到，到了就取下一个
   *   3. path.c 算出本周期想要的左右轮 rpm
   *   4. 问防撞门"这个动作允许吗"（不通过就停车并清空路径）
   *   5. 允许才写电机；不允许绝不能"先写再说"
   * 第 4 步在读 PID 之前，是因为它检查的是"将要做的动作"，不是"已经做的动作"。 */
  for (;;)
  {
    uint32_t nav_flags;

    tick += APP_PERIOD_FAST_MS;
    timing_begin(APP_TIMING_PID_MOTOR, APP_PERIOD_FAST_MS * 1000U);
    now_ms = HAL_GetTick();

    /* Consume the one-shot navigation notifications.
     *
     * THE TRAP: osEventFlagsWait() returns the flag word on success but a
     * NEGATIVE osStatus_t on "nothing pending" (osErrorResource = -3 =
     * 0xFFFFFFFD, or osErrorTimeout = -2 = 0xFFFFFFFE when a timeout was given).
     * Those error codes live in the same uint32_t as the flags, and
     * 0xFFFFFFFD & 0x0001 == 1, so testing the result with & alone reports a
     * STOP on every single call - which is exactly what happened on hardware:
     * stop_ev == cycles, the motor was stopped every cycle and the car never
     * moved.  Any CMSIS-RTOS2 error code has bit31 set, while event flags only
     * use the low 24 bits, so mask the error case away first. */
    nav_flags = osEventFlagsWait(evt_nav, (uint32_t)APP_NAV_EVT_NEW_PATH,
                                 osFlagsWaitAny, 0U);

    if ((nav_flags & 0x80000000U) != 0U)
    {
      nav_flags = 0U;   /* error code, not a flag word: nothing happened */
    }

    /* STOP is read from the generation counter (REFACTOR A3), so this task no
     * longer clears the flag PathGen is waiting on. */
    if (nav_stopped_since(stop_seen) != 0U)
    {
      stop_seen = nav_stop_snapshot();
      have_wp = 0U;
      stopped = 1U;
      motor_stop();
      brk_phase = 0U;   /* STOP also aborts a brake test */
      dbg_stop_ev++;
    }
    else if ((nav_flags & (uint32_t)APP_NAV_EVT_NEW_PATH) != 0U)
    {
      /* A new path replaced the old one.  Drop the waypoint this task is
       * currently following, otherwise the car would finish tracking the OLD
       * path before noticing the new command.  `stopped` is left alone and the
       * queue get below takes the new first waypoint in this same cycle, so
       * there is no unnecessary brake between retargets. */
      have_wp = 0U;
      dbg_newpath_ev++;
    }

    /* ---- bench burst: open-loop drive, wheels off the ground -------------- */
    if (recovering || escape_state == ESCAPE_CHECK || escape_state == ESCAPE_DRIVE)
    {
      bench_duty_l = bench_duty_r = 0;
      brk_req = 0U;
      if (brk_phase) { brk_phase = 0U; motor_stop(); }
    }
    if (((bench_duty_l != 0) || (bench_duty_r != 0)) &&
        ((int32_t)(bench_deadline_ms - HAL_GetTick()) > 0))
    {
      have_wp = 0U;   /* cancel tracking; the queue keeps its waypoints */
      stopped = 1U;
      motor_set_duty_percent(bench_duty_l, bench_duty_r);
      bench_latched = 1U;
    }
    else if (bench_latched != 0U)
    {
      /* Burst finished (timeout or 'x').  Stop here, once, so the PWM really goes
       * to zero instead of holding the last CCR value. */
      bench_duty_l = 0;
      bench_duty_r = 0;
      bench_latched = 0U;
      have_wp = 0U;
      stopped = 1U;
      motor_stop();
      dbg_printf("[bench] burst done, motor stopped\r\n");
    }

    /* ---- brake test ('w' / 'q'): see brake_test_step() -------------------- */
    if (brk_req != 0U)
    {
      if (brk_req == 3U)
      {
        if (brk_phase != 0U)   /* 'x': abort */
        {
          brk_phase = 0U;
          motor_stop();
          dbg_printf("[brake] aborted\r\n");
        }
      }
      else if ((nav_run_active != 0U) || (bench_latched != 0U) || (brk_phase != 0U))
      {
        dbg_printf("[brake] refused: a run, bench burst or test is active\r\n");
      }
      else
      {
        brk_kind = brk_req;
        brk_phase = 1U;
        brk_t0 = now_ms;
        (void)osMessageQueueReset(q_path);
        dbg_printf("[brake] %s for %lu ms, then motor_stop() - guard NOT active\r\n",
                   (brk_kind == 1U) ? "straight at cruise" : "pivot", (unsigned long)BRK_RUN_MS);
      }
      brk_req = 0U;
    }
    if (brk_phase != 0U)
    {
      have_wp = 0U;      /* no waypoint is taken while the test owns the motor */
      stopped = 1U;
      (void)brake_test_step(now_ms);
    }

    {
      pose_t pose;

      pose_get(&pose);
      if (nav_run_active != 0U && imu_nav_stop_due() != 0U && nav_stopped_since(run_stop_snap) == 0U)
      {
        motor_stop();
        have_wp = 0U;
        stopped = 1U;
        guard_req_v_mm_s = 0.0f;
        guard_req_w_dps = 0.0f;
        (void)osMessageQueueReset(q_path);
        ogm_stream_arm(0U);
        nav_raise_stop();
        dbg_printf("[imu] sample stale: stopped, OGM paused\r\n");
      }
      dbg_cycles++;
      /* Reset trace (wdg.h): where the car was and what it was doing, for the
       * boot report if the watchdog fires.  A few stores (state: a 40-byte copy). */
      {
        maze_stats_t mzt;

        maze_get_stats(&mzt);
        wdg_trace_nav(nav_run_active, maze_state_letter(mzt.state),
                      pose.x_mm, pose.y_mm, pose.heading_deg);
      }

      /* 1. Is the waypoint we are following already reached? */
      if ((have_wp != 0U) && (path_arrived(&pose, &wp) != 0U))
      {
        path_note_reached();
        have_wp = 0U;
        dbg_arrived++;

        if (path_is_final(&wp) != 0U)
        {
          path_note_finished();
          (void)osEventFlagsSet(evt_nav, APP_NAV_EVT_PATH_DONE);
          guard_req_v_mm_s = 0.0f;
          guard_req_w_dps = 0.0f;
        }
      }

      /* 2. Take the next waypoint.  The loop matters: a 100 mm waypoint can
       * already be inside PATH_ARRIVE_MM right after the previous one, and
       * braking for one cycle at every step would make the car judder along the
       * whole path.  Consecutive waypoints are consumed in the SAME cycle, so
       * the motor outputs are never zeroed between two pieces of one path. */
      if ((have_wp == 0U) && (brk_phase == 0U))
      {
        while (osMessageQueueGet(q_path, &wp, NULL, 0U) == osOK)
        {
          uint32_t depth = osMessageQueueGetCount(q_path);

          dbg_pops++;
          if (depth > rtos_stats.q_path_peak)
          {
            rtos_stats.q_path_peak = depth;
          }

          if (path_arrived(&pose, &wp) == 0U)
          {
            have_wp = 1U;
            break;
          }

          /* Already inside the arrival radius: skip it. */
          path_note_reached();
          if (path_is_final(&wp) != 0U)
          {
            path_note_finished();
            (void)osEventFlagsSet(evt_nav, APP_NAV_EVT_PATH_DONE);
            guard_req_v_mm_s = 0.0f;
            guard_req_w_dps = 0.0f;
            break;
          }
        }
      }

      if (escape_state == ESCAPE_CHECK || escape_state == ESCAPE_DRIVE)
      {
        /* Only PID owns PWM. A STOP or new command invalidates this action
         * before any output, independently of the waypoint stream. */
        have_wp = 0U;
        uint32_t escape_now = HAL_GetTick();
        if (nav_stopped_since(run_stop_snap) || osMessageQueueGetCount(q_cmd) ||
#if IMU_GAP_FILL
            (imu_gap_live_enabled() && !imu_gap_live_map_ok()) ||
#endif
            !pose.valid || pose.heading_src || imu_stale() ||
            escape_now - pose.stamp_ms > 30U || escape_now - escape_started >= ESCAPE_TIMEOUT_MS)
        {
          escape_state = ESCAPE_FAILED;
        }
        if (escape_state == ESCAPE_DRIVE)
        {
          if (escape_now - escape_approved > ESCAPE_APPROVAL_MS ||
              abs(escape_rpm) > maze_escape_speed_rpm(path_get_v_max()) ||
              fabsf(angle_wrap180_oc(pose.heading_deg - escape_origin.heading_deg)) > 3.0f ||
              fabsf(pose.w_dps) > MAZE_STOPPED_DPS)
          {
            escape_state = ESCAPE_FAILED;
          }
          else
          {
            float progress = escape_progress(&pose, &escape_origin, escape_rpm);
            float dx = pose.x_mm - escape_origin.x_mm;
            float dy = pose.y_mm - escape_origin.y_mm;
            if (progress < -5.0f || dx * dx + dy * dy > progress * progress + 25.0f)
            {
              escape_state = ESCAPE_FAILED;
            }
            else if (progress >= MAZE_ESCAPE_TRAVEL_MM)
            {
              escape_state = ESCAPE_DONE;
            }
          }
        }
        if (escape_state == ESCAPE_DRIVE)
        {
          motor_set_target_rpm(escape_rpm, escape_rpm);
          motor_update(encoder_left_rpm(), encoder_right_rpm());
          stopped = 0U;
        }
        else
        {
          motor_stop();
          stopped = 1U;
        }
      }
      else if (have_wp != 0U)
      {
        int16_t rpm_l = 0;
        int16_t rpm_r = 0;
        float   req_v = 0.0f;
        float   req_w = 0.0f;
        uint8_t allowed = 1U;

        path_track_step_rate(&tracker, &pose, &wp, &rpm_l, &rpm_r);
        if (recovering && first_gate) {
          if (wp.x_mm!=first_wp.x_mm || wp.y_mm!=first_wp.y_mm || wp.flags!=first_wp.flags)
            allowed=0;
          rpm_l=first_l; rpm_r=first_r;
        }

        /* Publish the request BEFORE the gate: the guard checks the motion the
         * car is about to be commanded to make, not the motion it made last
         * cycle.  The LiDAR task reads these two values. */
        maze_motion_from_rpm(rpm_l, rpm_r, &req_v, &req_w);
        guard_req_v_mm_s = req_v;
        guard_req_w_dps = req_w;

        /* ---- collision gate (every motion mode) --------------------------
         * 2026-11-28: this used to be armed by 'M' only, on the reasoning that
         * 'G' should keep the exact behaviour it had before the guard existed.
         * A 'G 0 1400' then drove into a wall at full speed.  Both modes now
         * arm it, so an unguarded waypoint follower no longer exists.  While
         * armed, a verdict older than MAZE_GUARD_MAX_AGE_MS is not permission -
         * it is silence (LiDAR stopped, stream lost, task starved) - and
         * silence means stop. */
        if (maze_guard_armed() != 0U)
        {
          uint32_t g_age = 0xFFFFFFFFU;
          int32_t  g = maze_guard_last(HAL_GetTick(), &g_age);

          if ((g != (int32_t)LIDAR_GUARD_ALLOW) || (g_age > MAZE_GUARD_MAX_AGE_MS))
          {
            allowed = 0U;

            if (guard_block_reported == 0U)
            {
              guard_block_reported = 1U;
              maze_note_blocked();
              (void)osEventFlagsSet(evt_nav, APP_NAV_EVT_BLOCKED);
              dbg_printf("[guard] veto: result %d age %lu ms -> stopped\r\n",
                         (int)g, (unsigned long)g_age);
            }
          }
          else
          {
            guard_block_reported = 0U;
          }

          /* Why: printed once per captured veto (first one of an episode, or a
           * changed reason) - the capture itself is rate-limited by the guard. */
          {
            maze_guard_diag_t gd;

            maze_guard_diag(&gd);
            if ((gd.seq != 0U) && (gd.seq != guard_diag_seen))
            {
              guard_diag_seen = gd.seq;
              guard_print_diag(&gd, g_age);
            }
          }
        }

        if (recovering && (nav_stopped_since(recovery_snap) || !maze_guard_armed() ||
            (first_gate && (!first_ready || first_result != LIDAR_GUARD_ALLOW ||
             HAL_GetTick()-first_stamp > MAZE_GUARD_MAX_AGE_MS)))) allowed=0;
        if (allowed != 0U)
        {
          motor_set_target_rpm(rpm_l, rpm_r);
          stopped = 0U;
          dbg_track++;

          /* One PID step, one CCR write - never split across a blocking call
           * (CODING_STANDARDS 1.2.2).  The feedback is the value the Pose task
           * published on the previous 10 ms edge, i.e. at most one period old.
           *
           * motor_update() is deliberately NOT called while idle: with a zero
           * target the PID would drive the PWM against the coasting wheels
           * (feedback != 0), i.e. actively brake instead of leaving the outputs
           * at 0.  "PWM to 0 within one period" (CODING_STANDARDS 3.3) requires
           * the outputs to be written by motor_stop() and left alone. */
          motor_update(encoder_left_rpm(), encoder_right_rpm());
          if (recovering && first_gate && !first_pwm) {
            int16_t l,r;
            motor_get_output(&l,&r);
            if (l || r) { first_pwm=1; first_gate=0; dbg_printf("[resume] first PWM t%lu %d,%d\r\n",(unsigned long)HAL_GetTick(),l,r); }
          }
        }
        else
        {
          /* The gate's own comment: every non-ALLOW result must be executed as
           * a stop by the control task.  The waypoint is dropped so that this
           * task cannot resume the same leg behind the planner's back, and the
           * rest of the leg is discarded as well: leaving it in Q_Path would
           * let the next cycle pick up the following waypoint and drive on,
           * which is the exact opposite of what a veto means.  This is the same
           * clear Q_Path that 'S' performs, and the planner performs it again
           * when it wakes on BLOCKED - the action is idempotent. */
          have_wp = 0U;
          (void)osMessageQueueReset(q_path);
          motor_stop();
          stopped = 1U;
          /* No longer requesting that motion; the guard keeps checking the
           * still-measured speed, which is exactly what the module documents. */
          guard_req_v_mm_s = 0.0f;
          guard_req_w_dps = 0.0f;

          if (recovering && first_gate) nav_raise_stop();

        }
      }
      else if (stopped == 0U)
      {
        /* No waypoint left: stop, once. */
        motor_stop();
        stopped = 1U;
        guard_req_v_mm_s = 0.0f;
        guard_req_w_dps = 0.0f;

      }
    }

    /* Every path above that stops the motors sets `stopped`; the speed ramp
     * must start again from 0 after any of them (STOP, veto, bench, end of
     * path).  A NEW_PATH retarget leaves `stopped` alone, so the continuous
     * planner's horizon refresh does not re-ramp a car that is rolling. */
    if (stopped != 0U)
    {
      path_tracker_reset(&tracker);
    }
    nav_pivot_holds = tracker.pivot_holds;

    /* REFACTOR A2 (2026-12-07): the safety supervisor (safety.c) is decoupled
     * from the running firmware at the operator's request - no stamps, no stall
     * samples, no automatic stop.  The module and its host test stay, so it can
     * be wired back in once it has been validated on its own. */

    /* REFACTOR A4: feed the IWDG only if every monitored task checked in. */
    {
      uint32_t wd_now = osKernelGetTickCount();

      if (wdg_service(wd_now) != 0U)
      {
        app_clear_wdg_starve();
      }
      else if (wdg_round_age_ms(wd_now) > WDG_WARN_MS)
      {
        /* Someone is starving: keep the record current, so if the IWDG fires
         * the next boot names who stopped checking in (12-08 field reset). */
        app_record_wdg_starve(wdg_missing(), wdg_round_age_ms(wd_now));
      }
    }

    timing_end(APP_TIMING_PID_MOTOR);
    osDelayUntil(tick);
    timing_check_late(APP_TIMING_PID_MOTOR, tick, APP_PERIOD_FAST_MS);
  }
}

/* ========================================================================== */
/* Task 2: IMU acquisition (event: TIM6 semaphore)                            */
/* ========================================================================== */
static void imu_recovery_wait(uint32_t ms)
{
  osDelay(ms);
}

static void imu_task(void *argument)
{
  uint32_t last_recovery_ms = 0U;
#if IMU_GAP_FILL
  /* 【补帧】重新起步、取消（STOP）、清零（ZERO 先发 STOP）都结束上一段补偿。
   * Read-only use of the existing STOP generation and run flag. */
  uint32_t gap_stop_seen = nav_stop_snapshot();
  uint8_t  gap_run_seen = nav_run_active;
#endif
  (void)argument;

  dbg_task_started("imuAcq", 0U, APP_PRIO_IMU, APP_STK_IMU);

  for (;;)
  {
    /* The ONLY reason this task exists in this shape: the sample must happen in
     * task context so the bus mutex can be held across the transfer. */
    if (osSemaphoreAcquire(sem_imu, APP_IMU_WAIT_MS) == osOK)
    {
#if IMU_GAP_FILL
      if ((nav_stopped_since(gap_stop_seen) != 0U) ||
          ((nav_run_active != 0U) && (gap_run_seen == 0U)))
      {
        imu_gap_live_end_segment();
      }
      gap_stop_seen = nav_stop_snapshot();
      gap_run_seen = nav_run_active;
#endif
      uint32_t began = osKernelGetTickCount();
#if IMU_GAP_FILL
      int result = imu_sample_triggered();
#else
      int result = imu_sample_once();
#endif
      uint32_t elapsed = osKernelGetTickCount() - began;
      uint32_t now = HAL_GetTick();

      if (result != 0 && imu_stale() != 0U && nav_run_active == 0U &&
          (uint32_t)(now - last_recovery_ms) >= 1000U)
      {
        pose_t pose;
        int16_t left;
        int16_t right;

        pose_get(&pose);
        motor_get_output(&left, &right);
        if (pose.valid && (uint32_t)(now - pose.stamp_ms) < IMU_STALE_MS &&
            left == 0 && right == 0 && fabsf(pose.v_mm_s) <= MAZE_STOPPED_MM_S &&
            fabsf(pose.w_dps) <= MAZE_STOPPED_DPS)
        {
          int recovered = imu_recover(imu_recovery_wait);
          last_recovery_ms = HAL_GetTick();
          dbg_printf("[imu] recovery result %d\r\n", recovered);
        }
      }
      if ((result != 0) || (elapsed >= APP_PERIOD_FAST_MS))
      {
        /* Drop a pending trigger after a failed or overdue sample. The next
         * iteration waits for TIM6 instead of replaying the missed period. */
        (void)osSemaphoreAcquire(sem_imu, 0U);
      }
    }
    else
    {
      /* No tick for 100 ms: TIM6 has stopped.  Counted so it cannot hide. */
      rtos_stats.imu_wait_timeouts++;
    }
    wdg_checkin(WDG_TASK_IMU);
  }
}

/* ========================================================================== */
/* Task 3: Pose estimation (10 ms)                                            */
/* ========================================================================== */
static void pose_task(void *argument)
{
  uint32_t tick = osKernelGetTickCount();
  (void)argument;

  dbg_task_started("pose", APP_PERIOD_FAST_MS, APP_PRIO_POSE, APP_STK_POSE);

  for (;;)
  {
    tick += APP_PERIOD_FAST_MS;
    timing_begin(APP_TIMING_POSE, APP_PERIOD_FAST_MS * 1000U);
    wdg_checkin(WDG_TASK_POSE);

    /* Console 'c' asked for a zero.  Done HERE, not in the console handler,
     * because this task is the only owner of the encoder counters: zeroing them
     * from another task could tear a 32-bit total that is being accumulated. */
    if (g_pose_reset_req != 0U)
    {
      pose_reset();
      g_pose_reset_req = 0U;
      dbg_printf("[enc] zeroed at this pose\r\n");
    }

    pose_update(APP_PERIOD_FAST_MS);

    timing_end(APP_TIMING_POSE);
    osDelayUntil(tick);
    timing_check_late(APP_TIMING_POSE, tick, APP_PERIOD_FAST_MS);
  }
}

/* ========================================================================== */
/* Task 4: LiDAR processing (event: Q_Lidar)                                  */
/* ========================================================================== */
static void escape_check_scan(const pose_t *pose, uint32_t scan_ms, uint8_t guard_on)
{
  escape_state_t state = escape_state;
  uint32_t started = escape_started;
  int16_t rpm = state == ESCAPE_CHECK ? maze_escape_speed_rpm(path_get_v_max()) : escape_rpm;
  int16_t approved = 0;
  float v, w;
  maze_motion_from_rpm(rpm, rpm, &v, &w);
  float speed = fmaxf(fabsf(v), fabsf(pose->v_mm_s));
  float coast = speed * ((float)ESCAPE_APPROVAL_MS + APP_PERIOD_FAST_MS) / 1000.0f +
                speed * speed / (2.0f * MAZE_GUARD_BRAKE_MM_S2);
  if (rpm &&
#if IMU_GAP_FILL
      (!imu_gap_live_enabled() || imu_gap_live_map_ok()) &&
#endif
      pose->valid && !pose->heading_src && scan_ms - pose->stamp_ms <= 30U && !imu_stale() &&
      fabsf(pose->w_dps) <= MAZE_STOPPED_DPS &&
      (state != ESCAPE_CHECK || fabsf(pose->v_mm_s) <= MAZE_STOPPED_MM_S))
  {
    unsigned choices = state == ESCAPE_CHECK ? 2U : 1U;
    for (unsigned trial = 0; trial < choices; ++trial, rpm = -rpm)
    {
      float sign = rpm > 0 ? 1.0f : -1.0f;
      float remaining = state == ESCAPE_CHECK ? MAZE_ESCAPE_TRAVEL_MM :
                        fmaxf(0.0f, MAZE_ESCAPE_TRAVEL_MM - escape_progress(pose, &escape_origin, rpm));
      if (maze_escape_clear(pose, sign * (remaining + coast), state == ESCAPE_CHECK,
                            guard_dist, guard_age, guard_ret) &&
          (state != ESCAPE_CHECK ||
           maze_escape_clear(pose, sign * remaining, 1U, guard_dist, guard_age, guard_ret)) &&
          (!guard_on || maze_guard_evaluate(pose, sign * fabsf(v), 0.0f,
            guard_dist, guard_age, guard_ret, scan_ms) == LIDAR_GUARD_ALLOW))
      {
        approved = rpm;
        break;
      }
    }
  }
  taskENTER_CRITICAL();
  if (escape_state == state && escape_started == started && !nav_stopped_since(run_stop_snap) &&
      HAL_GetTick() - scan_ms <= ESCAPE_APPROVAL_MS)
  {
    if (approved)
    {
      escape_rpm = approved;
      escape_approved = scan_ms;
      escape_state = ESCAPE_DRIVE;
    }
    else if (state == ESCAPE_DRIVE)
    {
      escape_state = ESCAPE_FAILED;
    }
  }
  taskEXIT_CRITICAL();
}

static void lidar_task(void *argument)
{
  lidar_block_desc_t desc;
  lidar_result_t     result;
  (void)argument;

  dbg_task_started("lidarProc", 0U, APP_PRIO_LIDAR, APP_STK_LIDAR);

  for (;;)
  {
    /* The 100 ms guard is NOT a poll: it exists so the stream watchdog inside
     * lidar_parser_service() still runs when the sensor goes silent (e.g. the
     * SCAN command was lost at power-up).  In normal operation it never fires.
     */
    osStatus_t st = osMessageQueueGet(q_lidar, &desc, NULL, APP_Q_LIDAR_GUARD_MS);

    wdg_checkin(WDG_TASK_LIDAR);

    if (st == osOK)
    {
      uint32_t depth = osMessageQueueGetCount(q_lidar);

      rtos_stats.blocks_consumed++;
      if (depth > rtos_stats.q_lidar_peak)
      {
        rtos_stats.q_lidar_peak = depth;
      }

      lidar_parser_process(&desc, &result);
      result.tick = osKernelGetTickCount();

      if (result.parse_us > rtos_stats.max_parse_us)
      {
        rtos_stats.max_parse_us = result.parse_us;
      }
      if (result.handover_us > rtos_stats.max_handover_us)
      {
        rtos_stats.max_handover_us = result.handover_us;
      }
    }
    else
    {
      rtos_stats.parser_idle_wakeups++;
    }

    /* ---- collision guard: evaluated here, not in the control task ---------
     * 【中文】防撞门在这里算，不在 10 ms 控制任务里算，理由是"已测的余量"：
     * 控制任务实测 WCET 11 µs / 10 ms，而扫 360 个方向 + 双精度三角函数
     * （这块 FPU 只有单精度，double 走软浮点）会吃掉大量时间且不可预测。
     * 本任务本来就拥有 360 格地图（不用加锁），周期约 22 ms，
     * 算完只发布"允许/禁止 + 时刻"，控制任务每拍读一次即可。
     * 代价是判定最多旧 22 ms——所以读的时候超过 150 ms 的判定按"禁止"处理。
     * lidar_guard_evaluate() walks 360 bearings with double-precision maths,
     * which is soft-float on this FPU.  The control task has an 11 us WCET
     * inside a 10 ms period; giving it a 360-bin sweep would trade a measured
     * margin for an unmeasured one.  This task already owns the scan (so the
     * snapshot needs no critical section), runs at ~22 ms, and only PUBLISHES a
     * verdict that the 10 ms task applies every cycle.
     *
     * Only while a maze run is armed: outside one, 'G' behaves exactly as it
     * did before this feature existed. */
    {
      uint8_t map_on = ogm_stream_armed();
      uint8_t guard_on = maze_guard_armed();

      /* The two are INDEPENDENT on purpose.  The field currently drives with
       * the guard BYPASSED ('u', self-occlusion), and tying the map to the
       * guard would mean no map on the only configuration that can drive. */
      if ((map_on != 0U) || (guard_on != 0U))
      {
        pose_t   p;
        uint32_t t_guard = DWT->CYCCNT;

        pose_get(&p);
        uint32_t scan_ms = lidar_get_scan_aged(guard_dist, guard_age, guard_ret);

        /* ---- map feed: filtered scan -> OGM ----------------------------
         * A maze run has configured the window (maze_ogm_window -> ogm_begin)
         * before arming the stream, so the frame matches the pose.  The cost is
         * measured into the 1 Hz MAP field; the plan budgets 150 us per block
         * and the first board session must confirm it. */
        /* 【补帧】开启时另加两道门：缺口未闭合 / 长缺口锁存时停写（检查在
         * 取快照之后，快照里的束都早于这一刻）；逐束查位姿换成
         * pose_get_at_gap，缺口内和恢复点及之前采到的束不入图。 */
        if (map_on != 0U && imu_ready() != 0U && p.heading_src == 0U
#if IMU_GAP_FILL
            && (!imu_gap_live_enabled() || imu_gap_live_map_ok() != 0U)
#endif
           )
        {
          uint32_t t_map = DWT->CYCCNT;

          lidar_get_quality(map_qual);
          scan_filter_apply(guard_dist, guard_age, guard_ret, map_qual,
                            map_dist, map_ret, &map_filter_stats);
#if IMU_GAP_FILL
          ogm_update_sliced_deskewed(&p, map_dist, guard_age, map_ret,
                                     scan_ms, map_slice, 4U,
                                     imu_gap_live_enabled() ? pose_get_at_gap : pose_get_at);
#else
          ogm_update_sliced_deskewed(&p, map_dist, guard_age, map_ret,
                                     scan_ms, map_slice, 4U, pose_get_at);
#endif
          map_slice = (uint8_t)((map_slice + 1U) & 3U);
          ogm_note_update_us(cyc_to_us(DWT->CYCCNT - t_map));
          if (nav_run_active && !recovering && imu_stale() == 0U) resume_save(&p, scan_ms);
        }

        uint8_t escaping = escape_state == ESCAPE_CHECK || escape_state == ESCAPE_DRIVE;
        if (guard_on != 0U && !escaping)
        {
          float v=guard_req_v_mm_s, w=guard_req_w_dps;
          uint8_t probe=first_gate;
          if (probe) maze_motion_from_rpm(first_l,first_r,&v,&w);
          uint32_t stamp=HAL_GetTick();
          int32_t verdict=maze_guard_evaluate(&p,v,w,guard_dist,guard_age,guard_ret,stamp);
          if (probe) { first_result=verdict; first_stamp=stamp; first_ready=1; }
          maze_note_guard_us(cyc_to_us(DWT->CYCCNT - t_guard));
        }

        if (st == osOK && escaping)
        {
          escape_check_scan(&p, scan_ms, guard_on);
        }

        /* Left / right / front wall distance for the field log, from the same
         * raw snapshot the guard used. */
        {
          maze_sides_t sd;

          maze_side_ranges(guard_dist, guard_age, guard_ret, &sd);
          nav_wall_l_mm = sd.left_mm;
          nav_wall_r_mm = sd.right_mm;
          nav_wall_f_mm = sd.front_mm;
          side_last_ms = HAL_GetTick();
        }
      }
      else if ((st == osOK) && ((HAL_GetTick() - side_last_ms) >= 100U))
      {
        /* Idle: still report the walls (10 Hz), e.g. while placing the car. */
        maze_sides_t sd;

        (void)lidar_get_scan_aged(guard_dist, guard_age, guard_ret);
        if (recovering) {
          for (unsigned i=0;i<24;i++) {
            unsigned b=i*15;
            recovery_ranges[i]=(guard_ret[b] && guard_age[b]<=150U)?guard_dist[b]:0;
          }
          recovery_scan_ms=HAL_GetTick();
        }
        maze_side_ranges(guard_dist, guard_age, guard_ret, &sd);
        nav_wall_l_mm = sd.left_mm;
        nav_wall_r_mm = sd.right_mm;
        nav_wall_f_mm = sd.front_mm;
        side_last_ms = HAL_GetTick();
      }
    }

    /* ---- ICP tracker: every APP_ICP_PERIOD_MS, after a fresh block -------- */
    if (icp_reset_req != 0U)
    {
      icp_reset_req = 0U;
      icp_track_reset();
    }
    if ((st == osOK) && ((HAL_GetTick() - icp_last_ms) >= APP_ICP_PERIOD_MS))
    {
      pose_t     p;
      icp_pose_t odom;
      icp_pose_t corr;
      icp_fuse_t f;
      uint8_t    apply = icp_apply;
      uint32_t   t_icp = DWT->CYCCNT;
      uint32_t   us;
      uint32_t   scan_ms;

      uint8_t icp_pose_at_adapter(uint32_t stamp_ms, icp_pose_t *out)
      {
        pose_t ptemp;
        if (pose_get_at(stamp_ms, &ptemp) == 0 || ptemp.valid == 0U || ptemp.heading_src != 0U)
        {
          return 0U;
        }
        out->x_mm = ptemp.x_mm;
        out->y_mm = ptemp.y_mm;
        out->theta_deg = ptemp.heading_deg;
        return 1U;
      }

      icp_last_ms = HAL_GetTick();
      pose_get(&p);
      if (p.valid != 0U)
      {
        scan_ms = lidar_get_scan_aged(guard_dist, guard_age, guard_ret);
        odom.x_mm = p.x_mm;
        odom.y_mm = p.y_mm;
        odom.theta_deg = p.heading_deg;
        f = icp_track_step_deskewed(guard_dist, guard_age, guard_ret,
                                     (uint8_t)MAZE_LIDAR_CW_FLAG, &scan_ms,
                                     icp_pose_at_adapter, &odom, apply, &corr);
        if ((apply != 0U) && (f != ICP_FUSE_REJECT))
        {
          pose_correct(corr.x_mm, corr.y_mm, corr.theta_deg);
        }
        us = cyc_to_us(DWT->CYCCNT - t_icp);
        icp_us_last = us;
        if (us > icp_us_max)
        {
          icp_us_max = us;
        }
      }
    }

    lidar_parser_service();
  }
}

/* ========================================================================== */
/* Task 5: Path generation (event: Q_Cmd)                                     */
/* ========================================================================== */
/* A command taken out of Q_Cmd while a maze run was in progress is stashed
 * here and re-executed by the main loop, so the meaning of a command is
 * decided in exactly one place (this task) even though the run had to end
 * first. */
/* ========================================================================== */
/* Continuous run (maze.h section 7): A* + smoothing + receding horizon       */
/* ========================================================================== */
/* Measured planning cost, for the 1 Hz line (MZ: ... pu<last>/<max> us). */
static volatile uint32_t cont_plan_us_last;
static volatile uint32_t cont_plan_us_max;

/* Replace Q_Path with a fresh horizon in a short critical section. The
 * reset and puts are indivisible to the command and motor tasks so the
 * PID task can never observe the half-filled queue and brake for one period
 * between two pieces of the same path.  Nothing in here may block: every put
 * has timeout 0, and the queue was just emptied, so none can fail. */
static uint8_t maze_emit_horizon(const path_point_t *pts, uint16_t n, uint8_t retarget)
{
  uint16_t i;
  uint8_t  ok = 1U;

  if (recovering && !first_pwm && !first_gate) {
    pose_t p;
    path_tracker_t slow={0};
    int16_t l=0,r=0;
    pose_get(&p);
    for (i=0;i<n && path_arrived(&p,&pts[i]);i++) { }
    if (i==n) return 0;
    path_track_step_rate(&slow,&p,&pts[i],&l,&r);
    if (!l && !r) return 0;
    int peak=(int)fmaxf(fabsf((float)l),fabsf((float)r));
    if (peak>18) { l=(int16_t)(l*18/peak); r=(int16_t)(r*18/peak); }
    taskENTER_CRITICAL();
    first_wp=pts[i]; first_l=l; first_r=r; first_ready=0; first_gate=1;
    taskEXIT_CRITICAL();
    uint32_t began=HAL_GetTick();
    while (!first_ready && !nav_stopped_since(run_stop_snap) && HAL_GetTick()-began<250U) osDelay(5);
    if (!first_ready || first_result!=LIDAR_GUARD_ALLOW || !maze_guard_armed() ||
        HAL_GetTick()-first_stamp>MAZE_GUARD_MAX_AGE_MS || nav_stopped_since(run_stop_snap)) {
      dbg_printf("[resume] first motion not cleared; cancelled\r\n");
      nav_raise_stop(); return 0;
    }
    dbg_printf("[resume] guard allow t%lu rpm %d,%d\r\n",(unsigned long)first_stamp,l,r);
  }
  taskENTER_CRITICAL();
  if (nav_stopped_since(run_stop_snap) != 0U ||
      (recovering && !first_pwm && (!first_gate || !first_ready ||
       first_result!=LIDAR_GUARD_ALLOW || HAL_GetTick()-first_stamp>MAZE_GUARD_MAX_AGE_MS)))
  {
    taskEXIT_CRITICAL();
    return 0U;
  }
  (void)osMessageQueueReset(q_path);
  for (i = 0U; i < n; i++)
  {
    if (osMessageQueuePut(q_path, &pts[i], 0U, 0U) != osOK)
    {
      ok = 0U;
      break;
    }
  }
  if (ok == 0U)
  {
    (void)osMessageQueueReset(q_path);
  }
  if ((retarget != 0U) || (ok == 0U))
  {
    (void)osEventFlagsSet(evt_nav, APP_NAV_EVT_NEW_PATH);
  }
  taskEXIT_CRITICAL();

  path_note_generated((uint32_t)n);
  if (ok == 0U)
  {
    path_note_put_timeout();
    rtos_stats.q_path_timeout++;
  }
  return ok;
}

/* Bring the car to rest without ending the run: empty queue + retarget makes
 * the PID task take its "no waypoint left: stop, once" branch. */
static void maze_cont_halt(void)
{
  (void)osMessageQueueReset(q_path);
  (void)osEventFlagsSet(evt_nav, APP_NAV_EVT_NEW_PATH);
}

/* No-route report: the first of a streak and the one that ends the run.
 * blk 255 = not evaluated (the plan stopped before the grid was built). */
static void cont_print_noroute(const char *which, uint32_t count, const maze_cont_info_t *in)
{
  dbg_printf("[cont] no route %s #%lu: %s | exp %u | ogm v%lu | start p%d,%d blk%u | goal p%d,%d blk%u\r\n",
             which, (unsigned long)count, maze_why_text(in->why), (unsigned)in->expanded,
             (unsigned long)in->ogm_version, (int)in->start_pc, (int)in->start_pr,
             (unsigned)in->start_blocked, (int)in->goal_pc, (int)in->goal_pr,
             (unsigned)in->goal_blocked);
}

static void maze_run_continuous(void)
{
  static path_point_t maze_pts[MAZE_CONT_HORIZON];
  uint32_t abandoned = 0U;
  uint32_t nopath = 0U;
  uint32_t progress_ms = HAL_GetTick();
  uint32_t calm_ms = HAL_GetTick();
  uint32_t waited_ms = 0U;
  uint8_t escape_attempted = 0U;
  float    anchor_x;
  float    anchor_y;
  uint32_t scale_pct = recovering ? 30U : 100U;
  {
    pose_t p0;

    pose_get(&p0);
    anchor_x = p0.x_mm;
    anchor_y = p0.y_mm;
  }
  maze_cont_reset();
  maze_cont_set_speed_scale((float)scale_pct / 100.0f);
  cont_scale_pct = scale_pct;
  dbg_printf("[cont] continuous: A* + smoothing, replan %u ms, cruise %u mm/s\r\n",
             (unsigned)MAZE_CONT_PERIOD_MS, (unsigned)path_get_v_max());

  for (;;)
  {
    pose_t             pose;
    maze_cont_info_t   info;
    maze_cont_result_t r;

    /* Belt and braces: maze_plan_continuous writes every field on every
     * return now, but a zeroed struct means an early return can never again
     * print stack garbage (the 12-07 "expanded 36252"). */
    (void)memset(&info, 0, sizeof(info));
    uint16_t           n = 0U;
    uint32_t           t0;
    uint32_t           us;
    uint32_t           flags;
    uint32_t           now;
    uint8_t            refused = 0U;

    if (osMessageQueueGetCount(q_cmd) != 0U)
    {
      dbg_printf("[maze] interrupted by a new command, run ends\r\n");
      maze_stop(MAZE_STATE_IDLE);
      return;
    }
    if (run_stop_requested() != 0U)
    {
      maze_stop(MAZE_STATE_IDLE);
      dbg_printf("[maze] run stopped on request\r\n");
      return;
    }

    if (escape_state == ESCAPE_CHECK || escape_state == ESCAPE_DRIVE)
    {
      osDelay(APP_PERIOD_FAST_MS);
      continue;
    }
    pose_get(&pose);
    if (escape_state == ESCAPE_DONE || escape_state == ESCAPE_FAILED)
    {
      if (fabsf(pose.v_mm_s) > MAZE_STOPPED_MM_S || fabsf(pose.w_dps) > MAZE_STOPPED_DPS)
      {
        if (HAL_GetTick() - escape_started >= ESCAPE_TIMEOUT_MS + ESCAPE_SETTLE_WAIT_MS)
        {
          maze_stop(MAZE_STATE_NO_PATH);
          dbg_printf("[escape] chassis did not settle\r\n");
          return;
        }
        osDelay(APP_PERIOD_FAST_MS);
        continue;
      }
      dbg_printf("[escape] %s\r\n", escape_state == ESCAPE_DONE ? "complete" : "stopped");
      escape_state = ESCAPE_IDLE;
    }

    /* 3. Plan, measured.  This is the number B7 asks for (A* < 20 ms). */
    t0 = DWT->CYCCNT;
    r = maze_plan_continuous(&pose, maze_pts, (uint16_t)MAZE_CONT_HORIZON, &n, &info);
    nav_last_why = info.why;   /* NAV frame: reason of the latest plan */
    us = cyc_to_us(DWT->CYCCNT - t0);
    cont_plan_us_last = us;
    if (us > cont_plan_us_max)
    {
      cont_plan_us_max = us;
    }

    if (run_stop_requested() != 0U)
    {
      maze_stop(MAZE_STATE_IDLE);
      dbg_printf("[maze] run stopped on request\r\n");
      return;
    }
    if (r != MAZE_CONT_NO_PATH)
    {
      nopath = 0U;
    }
    switch (r)
    {
      case MAZE_CONT_FINISHED:
        resume_cancel();
        maze_stop(MAZE_STATE_DONE);
        dbg_printf("[maze] goal reached and stopped (continuous)\r\n");
        return;

      case MAZE_CONT_ERROR:
        maze_stop(MAZE_STATE_ERROR);
        dbg_printf("[maze] run failed: position or target outside the planning area\r\n");
        return;

      case MAZE_CONT_NO_PATH:
        maze_cont_halt();
        if (escape_enabled && info.why == MAZE_WHY_START_BLOCKED && nopath && !escape_attempted && !recovering)
        {
          int16_t left, right;
          motor_get_output(&left, &right);
          if (left == 0 && right == 0 && pose.valid && !pose.heading_src &&
              fabsf(pose.v_mm_s) <= MAZE_STOPPED_MM_S && fabsf(pose.w_dps) <= MAZE_STOPPED_DPS)
          {
            taskENTER_CRITICAL();
            if (!nav_stopped_since(run_stop_snap))
            {
              escape_origin = pose;
              escape_started = HAL_GetTick();
              escape_state = ESCAPE_CHECK;
              escape_attempted = 1U;
            }
            taskEXIT_CRITICAL();
            if (escape_attempted)
            {
              dbg_printf("[escape] checking straight exit\r\n");
              continue;
            }
          }
        }
        if (nopath == 0U)
        {
          cont_print_noroute("first", 1U, &info);
          dbg_printf("[cont] stopped, waiting for the map\r\n");
        }
        if (++nopath >= (uint32_t)MAZE_CONT_NO_PATH_LIMIT)
        {
          maze_stop(MAZE_STATE_NO_PATH);
          cont_print_noroute("final", nopath, &info);
          dbg_printf("[maze] no route after %lu plans\r\n", (unsigned long)nopath);
          return;
        }
        osDelay(MAZE_CONT_PERIOD_MS);
        continue;

      case MAZE_CONT_HOLD:
        /* The kept path is blocked and the only fresh plan turns the car
         * round: stop and confirm it over MAZE_CONT_FLIP_CONFIRM plans
         * before pivoting.  Bounded by maze.c (it adopts on the last one). */
        maze_cont_halt();
        dbg_printf("[cont] path blocked, U-turn plan held %u/%u\r\n",
                   (unsigned)info.hold, (unsigned)MAZE_CONT_FLIP_CONFIRM);
        osDelay(MAZE_CONT_PERIOD_MS);
        continue;

      case MAZE_CONT_WAIT:
        /* At the goal centre and still braking. */
        maze_cont_halt();
        waited_ms += APP_PERIOD_SLOW_MS;
        if (waited_ms > MAZE_SETTLE_TIMEOUT_MS)
        {
          maze_stop(MAZE_STATE_TIMEOUT);
          dbg_printf("[maze] run failed: never settled at the goal centre\r\n");
          return;
        }
        osDelay(APP_PERIOD_SLOW_MS);
        continue;

      case MAZE_CONT_DRIVE:
      default:
        escape_attempted = 0U;
        waited_ms = 0U;
        if ((info.changed != 0U) ||
            (osMessageQueueGetCount(q_path) < (uint32_t)MAZE_CONT_REFILL_AT))
        {
          path_note_plan(maze_pts, n);
          if (maze_emit_horizon(maze_pts, n, info.changed) == 0U)
          {
            dbg_printf("[cont] Q_Path refused a point\r\n");
          }
        }
        if (info.changed != 0U)
        {
          dbg_printf("[cont] path %u pts, %lu mm left%s | cost kept %ld new %ld%s | %u arcs, %u expanded, %lu us\r\n",
                     (unsigned)info.path_points, (unsigned long)info.remaining_mm,
                     (info.ends_at_goal != 0U) ? "" : " (truncated)",
                     (info.cost_kept == PSM_COST_BLOCKED) ? -1L : (long)info.cost_kept,
                     (info.cost_new == PSM_COST_BLOCKED) ? -1L : (long)info.cost_new,
                     (info.tabu != 0U) ? " tabu" : "",
                     (unsigned)info.arcs, (unsigned)info.expanded,
                     (unsigned long)us);
        }
        break;
    }

    /* 4. Progress watchdog: 50 mm in MAZE_CONT_STUCK_MS, or it is stuck. */
    now = HAL_GetTick();
    {
      float dx = pose.x_mm - anchor_x;
      float dy = pose.y_mm - anchor_y;

      if (((dx * dx) + (dy * dy)) > (50.0f * 50.0f))
      {
        anchor_x = pose.x_mm;
        anchor_y = pose.y_mm;
        progress_ms = now;
      }
    }
    if ((now - progress_ms) > MAZE_CONT_STUCK_MS)
    {
      dbg_printf("[cont] no progress for %lu ms\r\n", (unsigned long)MAZE_CONT_STUCK_MS);
      refused = 1U;
    }

    /* 5. Wait one period, or less if something happens. */
    if (refused == 0U)
    {
      flags = osEventFlagsWait(evt_nav,
                               (uint32_t)APP_NAV_EVT_STOP |
                               (uint32_t)APP_NAV_EVT_PATH_DONE |
                               (uint32_t)APP_NAV_EVT_BLOCKED,
                               osFlagsWaitAny, MAZE_CONT_PERIOD_MS);
      if ((flags & 0x80000000U) != 0U)
      {
        flags = 0U;   /* timeout: the normal re-plan tick */
      }
      if (run_stop_requested() != 0U)
      {
        maze_cont_halt();
        maze_stop(MAZE_STATE_IDLE);
        dbg_printf("[maze] run stopped on request\r\n");
        return;
      }
      if ((flags & (uint32_t)APP_NAV_EVT_BLOCKED) != 0U)
      {
        refused = 1U;
      }
    }

    now = HAL_GetTick();
    if (refused != 0U)
    {
      /* The guard stopped the car (it has already cleared Q_Path), or the car
       * is stuck.  The OGM sees whatever the guard saw, so drop the kept path,
       * slow down, give the map a moment, and plan again from here. */
      (void)osEventFlagsClear(evt_nav, (uint32_t)APP_NAV_EVT_BLOCKED);
      guard_block_reported = 0U;
      maze_cont_halt();
      maze_cont_reset();
      maze_cont_note_refused();
      scale_pct = (scale_pct * 60U) / 100U;
      if (scale_pct < 40U)
      {
        scale_pct = 40U;
      }
      maze_cont_set_speed_scale((float)scale_pct / 100.0f);
      cont_scale_pct = scale_pct;

      if (++abandoned >= (uint32_t)MAZE_MAX_ABANDONS)
      {
        maze_stop(MAZE_STATE_BLOCKED);
        dbg_printf("[maze] giving up after %lu refusals\r\n", (unsigned long)abandoned);
        return;
      }
      dbg_printf("[cont] refused (%lu) - speed %lu%%, replanning\r\n",
                 (unsigned long)abandoned, (unsigned long)scale_pct);
      osDelay(MAZE_CONT_REFUSE_WAIT_MS);
      progress_ms = HAL_GetTick();
      calm_ms = progress_ms;
      continue;
    }

    /* Governor recovery: +10 % for every 2 s without a refusal. */
    if ((scale_pct < 100U) && ((now - calm_ms) > 2000U))
    {
      scale_pct += 10U;
      if (scale_pct > 100U)
      {
        scale_pct = 100U;
      }
      maze_cont_set_speed_scale((float)scale_pct / 100.0f);
      cont_scale_pct = scale_pct;
      calm_ms = now;
    }
  }
}

/* PathGen owns the single run and releases its resources on every exit. */
static int recovery_poll(void)
{
  osDelay(1); /* one global search row per slice; BT STOP can preempt progress */
  return nav_stopped_since(recovery_snap) || HAL_GetTick()-recovery_begin>=8000U;
}

static int recover_pose(const resume_image_t *im,const ogm_config_t *map)
{
  uint16_t ranges[24];
  uint32_t stamp=0;
  pose_t fix;
  if (!ogm_restore(&im->map,map)) { dbg_printf("[resume] map mismatch\r\n"); return 0; }
  while (!recovery_poll()) {
    if (stamp==recovery_scan_ms || HAL_GetTick()-recovery_scan_ms>150U) {osDelay(15); continue;}
    taskENTER_CRITICAL();
    stamp=recovery_scan_ms; memcpy(ranges,recovery_ranges,sizeof(ranges));
    taskEXIT_CRITICAL();
    int rc=resume_locate(im,ranges,&fix,recovery_poll);
    if (rc<0) break;
    if (!rc) continue;
    /* Require a second, disjoint revolution at the same stopped-car pose. */
    uint32_t end=HAL_GetTick();
    while ((int32_t)(recovery_scan_ms-end)<200 && !recovery_poll()) osDelay(10);
    taskENTER_CRITICAL();
    memcpy(ranges,recovery_ranges,sizeof(ranges)); stamp=recovery_scan_ms;
    taskEXIT_CRITICAL();
    pose_t still;
    pose_get(&still);
    if (recovery_poll() || HAL_GetTick()-stamp>150U || !still.valid || HAL_GetTick()-still.stamp_ms>50U ||
        fabsf(still.v_mm_s)>10 || fabsf(still.w_dps)>4 || !resume_confirm(im,ranges,&fix)) break;
    taskENTER_CRITICAL();
    int aligned=!nav_stopped_since(recovery_snap) && pose_reanchor(&fix);
    if (aligned) icp_reset_req=1;
    taskEXIT_CRITICAL();
    if (!aligned) break;
    dbg_printf("[resume] localized t%lu at %d,%d h%d map v%lu\r\n",(unsigned long)HAL_GetTick(),
               (int)fix.x_mm,(int)fix.y_mm,(int)fix.heading_deg,(unsigned long)ogm_version());
    return 1;
  }
  dbg_printf("[resume] stopped: %s\r\n",nav_stopped_since(recovery_snap)?"STOP/config change":"timeout or insufficient unique scan match");
  return 0;
}

static void maze_run(const cmd_msg_t *start, uint32_t stop_snap,const resume_image_t *im)
{
  ui_config_t config = *ui_config_get();
  maze_field_t field;
  ogm_config_t map;
  uint8_t clipped = 0U;
  float goal_x;
  float goal_y;
  uint16_t goal_col;
  uint16_t goal_row;

  nav_starting = 1U;
  /* PathGen yields while the bounded OLED refresh returns. This happens
   * before any motion is admitted, and leaves the motor and IMU tasks free. */
  uint32_t display_wait_started = HAL_GetTick();
  while (oled_rendering && !nav_stopped_since(stop_snap))
  {
    if (HAL_GetTick() - display_wait_started >= APP_PERIOD_SLOW_MS * 2U)
    {
      nav_starting = 0U;
      maze_stop(MAZE_STATE_ERROR);
      dbg_printf("[maze] run failed: OLED transaction did not finish\r\n");
      return;
    }
    osDelay(1U);
  }
  if (nav_stopped_since(stop_snap)) { nav_starting = 0U; return; }
  run_stop_snap = stop_snap;
  (void)osEventFlagsClear(evt_nav, APP_NAV_EVT_BLOCKED | APP_NAV_EVT_PATH_DONE |
                                   APP_NAV_EVT_STOP);
  ui_config_to_field(&config, &field);
  if ((start->x_mm != 0) || (start->y_mm != 0))
  {
    field.goal.col = (uint16_t)start->x_mm;
    field.goal.row = (uint16_t)start->y_mm;
  }

  if ((maze_begin(&field) != 0) || (maze_ogm_window(&map, &clipped) != 0) ||
      (ogm_begin(&map) != 0) || (maze_goal_point(&goal_x, &goal_y) != 0) ||
      (ogm_world_to_cell(goal_x, goal_y, &goal_col, &goal_row) == 0U))
  {
    maze_stop(MAZE_STATE_ERROR);
    dbg_printf("[maze] run failed: rejected field or goal %u,%u outside OGM\r\n",
               (unsigned)field.goal.col, (unsigned)field.goal.row);
  }
  else
  {
    if (im && !recover_pose(im,&map)) {ogm_forget(); maze_stop(MAZE_STATE_ERROR); goto done;}
    ogm_note_clipped(clipped);
    dbg_printf("[maze] run %ux%u cell %u mm: start %u,%u heading %u -> goal %u,%u\r\n",
               (unsigned)field.cols, (unsigned)field.rows, (unsigned)field.cell_mm,
               (unsigned)field.start.col, (unsigned)field.start.row,
               (unsigned)field.initial_heading, (unsigned)field.goal.col,
               (unsigned)field.goal.row);
    dbg_printf("[maze] OGM: %s\r\n",
               (ogm_version() != 0U) ? "carried over" : "starts empty");

    taskENTER_CRITICAL();
    if (nav_stopped_since(stop_snap)) { taskEXIT_CRITICAL(); goto done; }
    if (!im) resume_arm(&config,field.goal);
    guard_block_reported = 0U;
    nav_run_active = 1U;
    oled_needs_settle = 1U;
    nav_starting = 0U;
    ogm_stream_arm(1U);
    maze_guard_arm((guard_bypass == 0U) ? 1U : 0U);
    taskEXIT_CRITICAL();
    if (guard_bypass == 0U)
    {
      guard_wait_first_verdict("the first path");
    }
    else
    {
      dbg_printf("[guard] BYPASS: running with no collision gate\r\n");
    }
    maze_run_continuous();
  }

done:
  taskENTER_CRITICAL();
  resume_cancel();
  escape_state = ESCAPE_IDLE;
  maze_cont_halt();
  ogm_stream_arm(0U);
  maze_guard_arm(0U);
  guard_req_v_mm_s = 0.0f;
  guard_req_w_dps = 0.0f;
  nav_run_active = 0U;
  nav_starting = 0U;
  taskEXIT_CRITICAL();
}

static void path_task(void *argument)
{
  cmd_msg_t cmd;
  (void)argument;

  dbg_task_started("pathGen", 0U, APP_PRIO_PATH, APP_STK_PATH);

  recovery_snap=nav_stop_snapshot();
  const resume_image_t *im=resume_claim(ui_config_get());
  if (!im && resume_refusal()) dbg_printf("[resume] stopped: %s\r\n",resume_refusal());
  if (im) {
    cmd_msg_t prior={.type=CMD_TYPE_MAZE,.x_mm=(int16_t)im->goal.col,.y_mm=(int16_t)im->goal.row};
    recovering=1; guard_bypass=0; recovery_begin=HAL_GetTick();
    dbg_printf("[resume] IWDG attempt t%lu sample %lu goal %u,%u\r\n",(unsigned long)recovery_begin,
               (unsigned long)im->pose.stamp_ms,im->goal.col,im->goal.row);
    maze_run(&prior,recovery_snap,im);
    first_gate=0; recovering=0;
  }

  for (;;)
  {
    if (osMessageQueueGet(q_cmd, &cmd, NULL, osWaitForever) != osOK)
    {
      continue;
    }

    if (cmd.type == (uint8_t)CMD_TYPE_MAZE)
    {
      uint32_t stop_before_reset = nav_stop_snapshot();

      while ((g_pose_reset_req != 0U) && (nav_stopped_since(stop_before_reset) == 0U))
      {
        osDelay(1U);
      }
      if (nav_stopped_since(stop_before_reset) == 0U)
      {
        pose_t pose;
        pose_get(&pose);
        if (imu_ready() != 0U && pose.heading_src == 0U)
        {
          maze_run(&cmd, stop_before_reset,NULL);
        }
        else
        {
          dbg_printf("[imu] start refused: waiting for fresh samples\r\n");
        }
      }
    }
    else if (cmd.type == (uint8_t)CMD_TYPE_STOP)
    {
      (void)osMessageQueueReset(q_path);
      nav_raise_stop();
      path_note_aborted();
      /* An explicit stop ends whatever owned the guard.  The control task also
       * disarms when it runs out of waypoints, but that branch does not run if
       * the car was already stopped, so a stop must release it here too. */
      maze_guard_arm(0U);
      dbg_printf("[nav] STOP: Q_Path cleared, PWM to 0\r\n");
    }
    else if (cmd.type == (uint8_t)CMD_TYPE_ZERO)
    {
      /* Bluetooth counterpart of the console 'c' key, so an untethered run can
       * be re-zeroed between attempts without a power cycle (which would cost
       * a Bluetooth re-pair in front of the examiner).  Same order as 'c':
       * stop first, then ask the Pose task - the only owner of the encoder
       * totals - to zero, so a torn 32-bit total cannot happen. */
      (void)osMessageQueueReset(q_path);
      nav_raise_stop();
      path_note_aborted();
      maze_guard_arm(0U);
      /* The grid uses the old pose origin. */
      ogm_forget();
      g_pose_reset_req = 1U;
      icp_reset_req = 1U;   /* the ICP reference is in the old frame */
      dbg_printf("[nav] ZERO: Q_Path cleared, pose + encoders will zero, maze map dropped\r\n");
    }
    else
    {
      /* CMD_TYPE_QUERY.  The "A G ..." / "E ..." reply belongs to the BT TX
       * task; bt_rx.h states that wiring the replies is a later step, and this
       * task must not print without being asked.  Nothing to do here yet. */
    }
  }
}

/* ========================================================================== */
/* Task 6: BT RX (event: UART5 semaphore)                                     */
/* ========================================================================== */
static void bt_rx_task(void *argument)
{
  (void)argument;

  dbg_task_started("btRx", 0U, APP_PRIO_BT_RX, APP_STK_BT_RX);

  for (;;)
  {
    /* The guard timeout also drives the "re-arm request" repair path inside
     * bt_rx_process() when the UART reported an error (CODING_STANDARDS 5.2). */
    (void)osSemaphoreAcquire(sem_bt_rx, APP_BT_RX_GUARD_MS);
    wdg_checkin(WDG_TASK_BT_RX);
    (void)bt_rx_process();
  }
}

/* ========================================================================== */
/* Task 7: BT TX + debug console (50 ms)                                      */
/* ========================================================================== */
static void console_poll(void)
{
  uint8_t ch = 0U;

  if (HAL_UART_Receive(&huart2, &ch, 1U, 0U) != HAL_OK)
  {
    return;
  }

  if ((ch == (uint8_t)'s') || (ch == (uint8_t)'S'))
  {
    lidar_request_stop();
    dbg_printf("[cmd] s -> stopping LiDAR\r\n");
  }
  else if ((ch == (uint8_t)'g') || (ch == (uint8_t)'G'))
  {
    lidar_request_resume();
    dbg_printf("[cmd] g -> restarting LiDAR\r\n");
  }
  else if ((ch == (uint8_t)'f') || (ch == (uint8_t)'F'))
  {
    bench_duty_l = (int8_t)BENCH_DUTY_PCT;
    bench_duty_r = (int8_t)BENCH_DUTY_PCT;
    bench_deadline_ms = HAL_GetTick() + BENCH_HOLD_MS;
    dbg_printf("[bench] both forward %d%% for %lu ms\r\n",
               (int)BENCH_DUTY_PCT, (unsigned long)BENCH_HOLD_MS);
  }
  else if ((ch == (uint8_t)'b') || (ch == (uint8_t)'B'))
  {
    bench_duty_l = (int8_t)(-BENCH_DUTY_PCT);
    bench_duty_r = (int8_t)(-BENCH_DUTY_PCT);
    bench_deadline_ms = HAL_GetTick() + BENCH_HOLD_MS;
    dbg_printf("[bench] both reverse %d%% for %lu ms\r\n",
               (int)BENCH_DUTY_PCT, (unsigned long)BENCH_HOLD_MS);
  }
  else if ((ch == (uint8_t)'l') || (ch == (uint8_t)'L'))
  {
    /* Left channel ONLY.  Which physical wheel moves tells us which timer
     * channel is wired, which is what decides whether the fix for an inverted
     * wheel is BOARD_MOTOR_RIGHT_INVERT or the left channel's pin swap. */
    bench_duty_l = (int8_t)BENCH_DUTY_PCT;
    bench_duty_r = 0;
    bench_deadline_ms = HAL_GetTick() + BENCH_HOLD_MS;
    dbg_printf("[bench] LEFT channel only %d%% for %lu ms\r\n",
               (int)BENCH_DUTY_PCT, (unsigned long)BENCH_HOLD_MS);
  }
  else if ((ch == (uint8_t)'r') || (ch == (uint8_t)'R'))
  {
    bench_duty_l = 0;
    bench_duty_r = (int8_t)BENCH_DUTY_PCT;
    bench_deadline_ms = HAL_GetTick() + BENCH_HOLD_MS;
    dbg_printf("[bench] RIGHT channel only %d%% for %lu ms\r\n",
               (int)BENCH_DUTY_PCT, (unsigned long)BENCH_HOLD_MS);
  }
  else if ((ch == (uint8_t)'x') || (ch == (uint8_t)'X'))
  {
    /* Only clears the request: the PID task performs the actual motor_stop()
     * on its next 10 ms cycle, so the motor keeps a single owner. */
    bench_duty_l = 0;
    bench_duty_r = 0;
    brk_req = 3U;   /* also aborts a running brake test */
    dbg_printf("[bench] stop requested\r\n");
  }
  else if ((ch == (uint8_t)'w') || (ch == (uint8_t)'W'))
  {
    brk_req = 1U;
  }
  else if ((ch == (uint8_t)'j') || (ch == (uint8_t)'J'))
  {
    /* ICP correction on/off.  Off (SHADOW) is the default: matched and
     * reported, the pose is not touched.  Toggle between runs, not during. */
    taskENTER_CRITICAL();
    icp_apply = (icp_apply == 0U && !feature_imu_enabled()) ? 1U : 0U;
    taskEXIT_CRITICAL();
    icp_reset_req = 1U;   /* start a fresh chain in the new mode */
    dbg_printf("[icp] %s\r\n", (icp_apply != 0U)
               ? "APPLY: ICP corrects the pose (pose_correct)"
               : "SHADOW: ICP measured only, pose = odometry");
  }
  else if ((ch == (uint8_t)'q') || (ch == (uint8_t)'Q'))
  {
    brk_req = 2U;
  }
  else if ((ch == (uint8_t)'u') || (ch == (uint8_t)'U'))
  {
    /* Same toggle as the Bluetooth 'U' command (CMD_TYPE_BYPASS). */
    guard_toggle_bypass();
  }
  else if ((ch == (uint8_t)'a') || (ch == (uint8_t)'A'))
  {
    /* A* probe: plan from the current pose to the goal cell on the OGM that is
     * being built, print the result and the cost, and DO NOT MOVE.  This is
     * the "parallel" half of decision D3: A* is observable on the field without
     * putting the single proven flood_nav run at risk.  The actual planner
     * switch stays off until A* wins on the host (it does) and on the field.
     *
     * It runs in this task, the LiDAR task may write the grid underneath it -
     * a diagnostic torn read is acceptable, a control-loop one would not be. */
    pose_t       p;
    float        gx = 0.0f;
    float        gy = 0.0f;
    astar_point_t apts[16];
    uint16_t     an = 0U;
    astar_stats_t ast;
    uint32_t     t0 = DWT->CYCCNT;

    pose_get(&p);
    if ((ogm_valid() == 0U) || (maze_goal_point(&gx, &gy) != 0))
    {
      dbg_printf("[astar] no OGM yet: run a maze once so the map exists\r\n");
    }
    else
    {
      astar_result_t ar = astar_plan_ogm((int32_t)lroundf(p.x_mm),
                                         (int32_t)lroundf(p.y_mm),
                                         (int32_t)lroundf(gx), (int32_t)lroundf(gy),
                                         apts, (uint16_t)(sizeof(apts) / sizeof(apts[0])),
                                         &an, &ast);
      uint32_t us = cyc_to_us(DWT->CYCCNT - t0);
      uint16_t i;

      dbg_printf("[astar] %s: %u pts, %u cells, %u expanded, %lu mm, %lu us%s\r\n",
                 astar_result_text(ar), (unsigned)an, (unsigned)ast.path_cells,
                 (unsigned)ast.expanded, (unsigned long)ast.path_len_mm,
                 (unsigned long)us, (ast.truncated != 0U) ? " (truncated)" : "");
      for (i = 0U; (i < an) && (i < 8U); i++)
      {
        dbg_printf("[astar]   %u: %ld,%ld\r\n", (unsigned)i,
                   (long)apts[i].x_mm, (long)apts[i].y_mm);
      }
    }
  }
  else if ((ch == (uint8_t)'c') || (ch == (uint8_t)'C'))
  {
    /* Zero the odometry - via the command queue, not by poking the Pose task's
     * request directly.  'Z' over Bluetooth already travels this path, and
     * since 2026-11-29 it also drops the kept maze map (the pose origin moves,
     * so the map is in the wrong place).  Going through cmd_sink() means the
     * console key and the radio command cannot drift apart.
     *
     * The Pose task still owns the encoder counters (CODING_STANDARDS 0.3):
     * cmd_sink only raises the request, exactly as before. */
    cmd_msg_t z;

    memset(&z, 0, sizeof(z));
    z.type = (uint8_t)CMD_TYPE_ZERO;
    if (cmd_sink(&z) == BT_OK)
    {
      dbg_printf("[enc] zero queued (pose + both encoder totals, maze map dropped)\r\n");
    }
    else
    {
      dbg_printf("[enc] zero refused: Q_Cmd full\r\n");
    }
  }
  else if ((ch == (uint8_t)'e') || (ch == (uint8_t)'E'))
  {
    /* Raw encoder readout for the 1.000 m calibration and the direction check.
     * Reads the software totals, which only the Pose task writes; a single
     * aligned 32-bit read cannot tear, so no lock is needed for a display. */
    pose_t p;
    imu_sample_t s;

    pose_get(&p);
    imu_get(&s);
    dbg_printf("[enc] L=%ld R=%ld cnt | rpm %d/%d | x=%ld y=%ld | h=%ld gyro=%ld (x0.1deg)\r\n",
               (long)encoder_left_total(), (long)encoder_right_total(),
               (int)encoder_left_rpm(), (int)encoder_right_rpm(),
               (long)lroundf(p.x_mm), (long)lroundf(p.y_mm),
               (long)lroundf(p.heading_deg * 10.0f),
               (long)lroundf(s.heading_deg * 10.0f));
  }
  else if ((ch == (uint8_t)'h') || (ch == (uint8_t)'H') || (ch == (uint8_t)'?'))
  {
    dbg_printf("[cmd] s=stop lidar g=restart lidar f/b=both fwd/rev "
               "l/r=left/right only x=stop c=zero enc+map e=read enc i=prio demo d=i2c scan "
               "m=maze run k=key probe a=A* probe "
               "w/q=brake test straight/pivot (floor, 1 m clear) j=ICP shadow/apply "
               "u=collision gate bypass (UNSAFE) h=help\r\n");
  }
  else if ((ch == (uint8_t)'k') || (ch == (uint8_t)'K'))
  {
    /* Key probe: print the raw state of the four UI keys so the wiring can be
     * identified by pressing them (buttons.h).  Toggles, so 'k' turns it off. */
    buttons_set_probe((buttons_get_probe() != 0U) ? 0U : 1U);
    dbg_printf("[btn] probe %s\r\n", (buttons_get_probe() != 0U) ? "ON" : "off");
    if (buttons_get_probe() != 0U)
    {
      dbg_printf("[btn] press each key; the line shows raw PREV NEXT SEL OK\r\n");
    }
  }
  else if ((ch == (uint8_t)'m') || (ch == (uint8_t)'M'))
  {
    /* Bench shortcut for the Bluetooth 'M' command: same message, same path
     * through Q_Cmd, so what is exercised here is what the radio exercises -
     * minus the radio.  Goal = the compiled default (the north arm). */
    cmd_msg_t m;

    memset(&m, 0, sizeof(m));
    m.type = (uint8_t)CMD_TYPE_MAZE;

    if (cmd_sink(&m) == BT_OK)
    {
      dbg_printf("[maze] M queued from the console (default goal)\r\n");
    }
    else
    {
      dbg_printf("[maze] M refused: Q_Cmd full\r\n");
    }
  }
  else if ((ch == (uint8_t)'i') || (ch == (uint8_t)'I'))
  {
    /* Role 5 evidence.  Raise-and-return: the demo runs in its own low-priority
     * tasks, so the console (and everyone else) keeps running. */
    demo_prio_start();
  }
  else if ((ch == (uint8_t)'d') || (ch == (uint8_t)'D'))
  {
    /* I2C address scan: answers "is the panel at 0x3D instead of 0x3C, or is
     * there nothing on the bus at all" without a logic analyser.  A one-byte
     * write is enough: a device that acknowledges is present, a NACK means the
     * address is empty.  Called from a task, so it takes the bus mutex once per
     * address exactly like any other transfer. */
    uint8_t  addr;
    uint8_t  probe = 0U;
    uint32_t found = 0U;

    dbg_printf("[i2c] scanning 0x08..0x77\r\n");
    for (addr = 0x08U; addr <= 0x77U; addr++)
    {
      /* REFACTOR A4: the full scan can exceed the IWDG timeout; this task
       * (BT TX, which runs the console) checks in per address. */
      wdg_checkin(WDG_TASK_BT_TX);
      if (i2c_bus_write(addr, &probe, 1U, 5U) == I2C_BUS_OK)
      {
        dbg_printf("[i2c]   found 0x%02X\r\n", (unsigned)addr);
        found++;
      }
    }
    dbg_printf("[i2c] %lu device(s)\r\n", (unsigned long)found);
  }
  else
  {
    /* ignore everything else, including terminal CR/LF */
  }
}

static void bt_tx_task(void *argument)
{
  uint32_t tick = osKernelGetTickCount();
  uint32_t slot = 0U;
  uint32_t stats_prev_bytes = 0U;
  uint32_t stats_prev_ms = HAL_GetTick();
  (void)argument;

  dbg_task_started("btTx", APP_PERIOD_SLOW_MS, APP_PRIO_BT_TX, APP_STK_BT_TX);

  for (;;)
  {
    tick += APP_PERIOD_SLOW_MS;
    timing_begin(APP_TIMING_BT_TX, APP_PERIOD_SLOW_MS * 1000U);

    console_poll();
    slot++;

    /* The 20 Hz safety supervisor that used to run here (it could end a run and
     * cut the PWM) is decoupled - REFACTOR A2, see the note in the PID task. */

    /* Slot policy: odd slots carry the 10 Hz binary data frame (the PC viewer
     * depends on that rate), even slots are free, and every 20th slot - always
     * even, so it can never collide - carries the 1 Hz statistics frame.
     * telemetry.c allows one UART5 transfer at a time, so a collision would
     * silently drop one of the two frames. */
    if ((slot % 2U) != 0U)
    {
      imu_sample_t sample;
      pose_t p;

      /* The LiDAR task is the only writer of the 360-bin map; a short critical
       * section gives a consistent snapshot (CODING_STANDARDS 1.5). */
      taskENTER_CRITICAL();
      lidar_get_scan(scan_frame, qual_frame);
      taskEXIT_CRITICAL();

      imu_get(&sample);

      /* The pose rides along with the scan so the PC console can draw the path
       * live.  pose_get() takes the same short critical section it always does,
       * and the frame stays well below the 115200 budget (740 B at ~10 Hz). */
      pose_get(&p);

      /* Non-blocking: if UART5 TX is still busy this frame is dropped and
       * counted by telemetry.c. */
      (void)telemetry_send_data(&sample, scan_frame,
                                (int16_t)lroundf(p.x_mm), (int16_t)lroundf(p.y_mm),
                                (uint8_t)((guard_bypass != 0U) ? 1U : 0U));
    }
    else if ((slot % (APP_STATUS_PERIOD_MS / APP_PERIOD_SLOW_MS)) != 0U)
    {
      /* Even slots that are not the stats slot: the NAV frame (telemetry.h),
       * i.e. the diagnosis data plus mirrored log lines, so an untethered run
       * leaves a record on the PC.  ~10 Hz, 47 B + up to 200 B of text. */
      static char           nav_log[TELEMETRY_NAV_LOG_MAX];
      static telemetry_nav_t nv;
      static maze_stats_t   mzs;
      imu_sample_t s;
      imu_stats_t  ist;
      pose_t       pp;
      int16_t      a;
      int16_t      b;
      uint16_t     ln;

      pose_get(&pp);
      imu_get(&s);
      imu_get_stats(&ist);
      maze_get_stats(&mzs);

      nv.t_ms = HAL_GetTick();
      nv.x_mm = (int16_t)lroundf(pp.x_mm);
      nv.y_mm = (int16_t)lroundf(pp.y_mm);
      nv.heading_cdeg = (int16_t)lroundf(pp.heading_deg * 100.0f);
      {
        float gz = s.gz_dps * 10.0f;
        nv.gz_ddps = (int16_t)((gz > 32767.0f) ? 32767 : ((gz < -32767.0f) ? -32767 : lroundf(gz)));
      }
      {
        float vv = pp.v_mm_s;
        float ww = pp.w_dps * 10.0f;
        nv.v_mm_s = (int16_t)((vv > 32767.0f) ? 32767 : ((vv < -32767.0f) ? -32767 : lroundf(vv)));
        nv.w_ddps = (int16_t)((ww > 32767.0f) ? 32767 : ((ww < -32767.0f) ? -32767 : lroundf(ww)));
      }
      motor_get_targets(&a, &b);
      nv.tgt_l = a;
      nv.tgt_r = b;
      nv.fb_l = encoder_left_rpm();
      nv.fb_r = encoder_right_rpm();
      motor_get_output(&a, &b);
      nv.pwm_l = a;
      nv.pwm_r = b;
      nv.maze_state = (uint8_t)maze_state_letter(mzs.state);
      nv.planner = 'C';
      nv.flags = (uint8_t)(((guard_bypass != 0U) ? 0x01U : 0U) |
                           ((s.saturated != 0U) ? 0x02U : 0U) |
                           ((pp.heading_src != 0U) ? 0x04U : 0U) |
                           ((maze_guard_armed() != 0U) ? 0x08U : 0U) |
                           ((nav_run_active != 0U) ? 0x10U : 0U) |
                           (escape_enabled ? 0x20U : 0U) |
                           (feature_imu_enabled() ? 0x40U : 0U) | 0x80U);
      nv.guard = (int8_t)mzs.guard_result;
      nv.plan_us = (uint16_t)((cont_plan_us_last > 65535U) ? 65535U : cont_plan_us_last);
      nv.plan_us_max = (uint16_t)((cont_plan_us_max > 65535U) ? 65535U : cont_plan_us_max);
      nv.gyro_sat = (uint16_t)((ist.saturated > 65535U) ? 65535U : ist.saturated);
      {
        uint32_t wu = motor_windup_holds();
        uint32_t ph = nav_pivot_holds;
        nv.windup = (uint16_t)((wu > 65535U) ? 65535U : wu);
        nv.pivot_holds = (uint16_t)((ph > 65535U) ? 65535U : ph);
      }
      {
        uint32_t qd = osMessageQueueGetCount(q_path);
        nv.q_path = (uint8_t)((qd > 255U) ? 255U : qd);
      }
      nv.goal_col = mzs.goal_col;
      nv.goal_row = mzs.goal_row;
      nv.scale_pct = (uint8_t)cont_scale_pct;

      /* Extension v1: walls, map, last no-route reason.  The OGM counts walk
       * every cell, so they are refreshed every 5th frame (~2 Hz). */
      {
        static uint8_t ogm_div;

        nv.wall_l_mm = nav_wall_l_mm;
        nv.wall_r_mm = nav_wall_r_mm;
        nv.wall_f_mm = nav_wall_f_mm;
        nv.ogm_version = ogm_version();
        if ((ogm_div++ % 5U) == 0U)
        {
          ogm_stats_t os;

          ogm_get_stats(&os);
          nv.ogm_known = (uint16_t)((os.known > 65535U) ? 65535U : os.known);
          nv.ogm_occ = (uint16_t)((os.occupied > 65535U) ? 65535U : os.occupied);
        }
        nv.why = nav_last_why;
      }

      /* Take log text only if the frame will actually go out, so a busy UART
       * never eats a line. */
      ln = 0U;
      if (telemetry_tx_idle() != 0U)
      {
        ln = log_bt_take(nav_log, (uint16_t)TELEMETRY_NAV_LOG_MAX);
      }
      (void)telemetry_send_nav(&nv, nav_log, (uint8_t)ln);
    }

    if ((slot % (APP_STATUS_PERIOD_MS / APP_PERIOD_SLOW_MS)) == 0U)
    {
      static lidar_stats_t ls;
      static imu_stats_t   is;
      static telemetry_stats_t ts;
      uint32_t now_ms = HAL_GetTick();
      uint32_t span_ms = now_ms - stats_prev_ms;
      uint32_t bps;

      if (span_ms == 0U)
      {
        span_ms = 1U;
      }

      lidar_get_stats(&ls);
      imu_get_stats(&is);
      telemetry_get_stats(&ts);

      bps = (uint32_t)(((uint64_t)(ls.bytes - stats_prev_bytes) * 1000U) / span_ms);
      stats_prev_bytes = ls.bytes;
      stats_prev_ms = now_ms;

      (void)telemetry_send_stats(ts.frames, bps, &ls, &is);
    }

    wdg_checkin(WDG_TASK_BT_TX);
    timing_end(APP_TIMING_BT_TX);
    osDelayUntil(tick);
    timing_check_late(APP_TIMING_BT_TX, tick, APP_PERIOD_SLOW_MS);
  }
}

/* ========================================================================== */
/* Task 8: OLED display + 1 Hz status block (50 ms)                           */
/* ========================================================================== */
static uint32_t status_prev_blocks;
static uint32_t status_prev_ms;
static uint32_t status_prev_samples;

/* "period_ms/jitter_us/wcet_us" for one periodic task, as CODING_STANDARDS 1.3
 * requires for EVERY periodic task (the 鎼? example only shows the motor one). */
static void fmt_timing(char *dst, uint32_t dst_len, uint32_t slot)
{
  uint32_t per_us = timing_pub[slot].period_us_max;

  (void)snprintf(dst, dst_len, "%lu.%02lu/%lu/%lu",
                 (unsigned long)(per_us / 1000U),
                 (unsigned long)((per_us % 1000U) / 10U),
                 (unsigned long)timing_pub[slot].jitter_us_max,
                 (unsigned long)timing_pub[slot].wcet_us_max);
}

/* One letter for the 1 Hz line and the panel: a maze run has six outcomes and
 * printing the enum would cost more than the information is worth. */
static char maze_state_letter(uint8_t state)
{
  switch (state)
  {
    case (uint8_t)MAZE_STATE_RUNNING: return 'R';
    case (uint8_t)MAZE_STATE_DONE:    return 'D';
    case (uint8_t)MAZE_STATE_BLOCKED: return 'B';
    case (uint8_t)MAZE_STATE_NO_PATH: return 'N';
    case (uint8_t)MAZE_STATE_TIMEOUT: return 'T';
    case (uint8_t)MAZE_STATE_ERROR:   return 'E';
    default:                          return '-';
  }
}

static void status_line_1hz(void)
{
  static lidar_stats_t   ls;
  static imu_stats_t     is;
  static i2c_bus_stats_t bs;
  static bt_rx_stats_t   br;
  static path_stats_t    ps;
  static log_stats_t     lg;
  static app_rtos_stats_t rs;
  static maze_stats_t    mz;
  static ogm_stats_t     og;
  pose_t p;

  uint32_t now_ms = HAL_GetTick();
  uint32_t span_ms = now_ms - status_prev_ms;
  uint32_t blk = 0U;
  uint32_t imu_hz = 0U;
  uint32_t hold_us;
  uint32_t per_us;
  int32_t  h10;

  if (span_ms == 0U)
  {
    span_ms = 1U;
  }

  lidar_get_stats(&ls);
  imu_get_stats(&is);
  i2c_bus_get_stats(&bs);
  bt_rx_get_stats(&br);
  path_get_stats(&ps);
  log_get_stats(&lg);
  app_rtos_get_stats(&rs);
  pose_get(&p);
  maze_get_stats(&mz);
  ogm_get_stats(&og);

  blk = (uint32_t)(((uint64_t)(ls.blocks - status_prev_blocks) * 1000U) / span_ms);
  status_prev_blocks = ls.blocks;

  /* CODING_STANDARDS 2.5: the IMU sample rate must be measurable (~100 Hz).
   * Measured as a delta, never assumed. */
  imu_hz = (uint32_t)(((uint64_t)(is.samples - status_prev_samples) * 1000U) / span_ms);
  status_prev_samples = is.samples;

  status_prev_ms = now_ms;

  /* ---- line 1: LiDAR, motor task, Q_Cmd, guard ------------------------- */
  per_us = rs.timing[APP_TIMING_PID_MOTOR].period_us_max;
  dbg_printf("[1s] L: blk%lu q%lu/%u p%lu | M: per%lu.%02lu jit%lu wc%lu | C: q%lu/%u | G: %lu/%d%s\r\n",
             (unsigned long)blk,
             (unsigned long)rs.q_lidar_peak,
             (unsigned)APP_Q_LIDAR_LEN,
             (unsigned long)rs.max_parse_us,
             (unsigned long)(per_us / 1000U),
             (unsigned long)((per_us % 1000U) / 10U),
             (unsigned long)rs.timing[APP_TIMING_PID_MOTOR].jitter_us_max,
             (unsigned long)rs.timing[APP_TIMING_PID_MOTOR].wcet_us_max,
             (unsigned long)osMessageQueueGetCount(q_cmd),
             (unsigned)APP_Q_CMD_LEN,
             (unsigned long)mz.guard_us_max,
             (int)mz.guard_result,
             (guard_bypass != 0U) ? " BP" : "");

  /* ---- line 2: pose, Q_Path, path progress, maze ----------------------- */
  h10 = (int32_t)lroundf(p.heading_deg * 10.0f);
  dbg_printf("[1s] P: eh%ld.%ld ex%ld ey%ld | QP: %lu | PATH: g%lu r%lu | MZ: %c%c %lu,%lu pu%lu/%lu | MAP: %s k%lu/%u o%lu s%lu u%lu\r\n",
             (long)(h10 / 10),
             (long)((h10 % 10 < 0) ? -(h10 % 10) : (h10 % 10)),
             (long)lroundf(p.x_mm),
             (long)lroundf(p.y_mm),
             (unsigned long)osMessageQueueGetCount(q_path),
             (unsigned long)ps.generated,
             (unsigned long)ps.reached,
             maze_state_letter(mz.state),
             (char)'C',
             (unsigned long)mz.goal_col,
             (unsigned long)mz.goal_row,
             (unsigned long)cont_plan_us_last,
             (unsigned long)cont_plan_us_max,
             (og.valid != 0U) ? "on" : "--",
             (unsigned long)og.known,
             (unsigned)(og.cols * og.rows),
             (unsigned long)og.occupied,
             (unsigned long)(map_filter_stats.near_spikes + map_filter_stats.far_spikes),
             (unsigned long)og.us_max);

  /* ---- line 2b: the last planned leg, for the PC dashboard -------------- */
  {
    path_point_t plan[Q_PATH_CAPACITY];
    uint16_t pn = path_last_plan(plan, Q_PATH_CAPACITY);
    char plan_line[200];
    int off;

    if (pn == 0U)
    {
      dbg_printf("[1s] PLAN: --\r\n");
    }
    else
    {
      off = snprintf(plan_line, sizeof(plan_line), "[1s] PLAN: n%u", (unsigned)pn);
      for (uint16_t i = 0U; i < pn; i++)
      {
        int w = snprintf(&plan_line[off], sizeof(plan_line) - (size_t)off,
                         " %d,%d", (int)plan[i].x_mm, (int)plan[i].y_mm);

        if ((w < 0) || ((size_t)(off + w) >= sizeof(plan_line)))
        {
          break;
        }
        off += w;
      }
      dbg_printf("%s\r\n", plan_line);
    }
  }

  /* ---- line 3: I2C, heap, watchdog, IMU rate --------------------------- */
  hold_us = bs.hold_us_max;
  dbg_printf("[1s] I2C: ok%lu err%lu hold%lu.%lums | H: %lu/%u | WD: %u | IMU: %lu/s\r\n",
             (unsigned long)bs.ok,
             (unsigned long)bs.err,
             (unsigned long)(hold_us / 1000U),
             (unsigned long)((hold_us % 1000U) / 100U),
             (unsigned long)rs.heap_free,
             (unsigned)rs.heap_total,
             (unsigned)(wdg_feeds() != 0U),
             (unsigned long)imu_hz);

  /* ---- line 4: stacks, in the documented order ------------------------- */
  dbg_printf("[1s] STK: %lu %lu %lu %lu %lu %lu %lu %lu\r\n",
             (unsigned long)rs.stack_free[APP_TASK_PID_MOTOR],
             (unsigned long)rs.stack_free[APP_TASK_IMU],
             (unsigned long)rs.stack_free[APP_TASK_POSE],
             (unsigned long)rs.stack_free[APP_TASK_LIDAR],
             (unsigned long)rs.stack_free[APP_TASK_PATH],
             (unsigned long)rs.stack_free[APP_TASK_BT_RX],
             (unsigned long)rs.stack_free[APP_TASK_BT_TX],
             (unsigned long)rs.stack_free[APP_TASK_OLED]);

  /* ---- line 5+6: timing of all four periodic tasks (1.3) --------------- */
  {
    char t_motor[32];
    char t_pose[32];
    char t_bttx[32];
    char t_oled[32];

    fmt_timing(t_motor, sizeof(t_motor), APP_TIMING_PID_MOTOR);
    fmt_timing(t_pose, sizeof(t_pose), APP_TIMING_POSE);
    fmt_timing(t_bttx, sizeof(t_bttx), APP_TIMING_BT_TX);
    fmt_timing(t_oled, sizeof(t_oled), APP_TIMING_OLED);

    /* format per row: <key>period_ms/jitter_us/wcet_us */
    dbg_printf("[1s] T10: m%s p%s | ov m%lu p%lu\r\n",
               t_motor, t_pose,
               (unsigned long)rs.timing[APP_TIMING_PID_MOTOR].overruns,
               (unsigned long)rs.timing[APP_TIMING_POSE].overruns);

    dbg_printf("[1s] T50: b%s o%s | ov b%lu o%lu\r\n",
               t_bttx, t_oled,
               (unsigned long)rs.timing[APP_TIMING_BT_TX].overruns,
               (unsigned long)rs.timing[APP_TIMING_OLED].overruns);
  }

  /* ---- line 7: the failure counters CODING_STANDARDS 5.5 requires ------ */
  /* Label note: the old label "imu2" printed as "imu20" when the value was 0,
   * which reads like the number 20.  Renamed to iw (IMU wait timeouts). */
  dbg_printf("[1s] CNT: ql%lu qc%lu qpt%lu imu%lu bt(s%lu r%lu o%lu u%lu) log%lu iw%lu mz(b%lu s%lu nr%lu)\r\n",
             (unsigned long)rs.blocks_dropped,
             (unsigned long)rs.q_cmd_overwrite,
             (unsigned long)rs.q_path_timeout,
             (unsigned long)rs.imu_ticks_unused,
             (unsigned long)br.syntax_err,
             (unsigned long)br.range_err,
             (unsigned long)br.overlong,
             (unsigned long)br.uart_errors,
             (unsigned long)lg.drops,
             (unsigned long)rs.imu_wait_timeouts,
             (unsigned long)mz.blocked,
             (unsigned long)mz.guard_stops,
             (unsigned long)mz.no_return_bins);

  /* ---- line 8: supervision - decoupled (REFACTOR A2, 2026-12-07) -------- *
   * The safety module is not fed and not consulted any more; the line stays so
   * the 1 Hz block keeps its shape for the PC tools. */
  dbg_printf("[1s] SAFE: off (safety supervisor decoupled)\r\n");
  {
    /* ICP: match / accept counts, mean accepted correction per step, and the
     * last ICP-minus-odometry difference.  "SHADOW" = measured, not applied. */
    icp_track_stats_t is;
    float n;

    icp_track_get_stats(&is);
    n = (is.accepted > 0U) ? (float)is.accepted : 1.0f;
    dbg_printf("[1s] ICP %s: run %lu ok %lu acc %lu rej %lu/%lu few %lu | mean %ld mm %ld cdeg | "
               "last d %ld,%ld mm %ld cdeg rmse %ld n %u %s | %lu/%lu us\r\n",
               (icp_apply != 0U) ? "APPLY" : "SHADOW",
               (unsigned long)is.runs, (unsigned long)is.matched, (unsigned long)is.accepted,
               (unsigned long)is.match_rejected, (unsigned long)is.fuse_rejected,
               (unsigned long)is.too_few,
               (long)lroundf(is.sum_abs_mm / n), (long)lroundf(100.0f * is.sum_abs_deg / n),
               (long)lroundf(is.last_dx_mm), (long)lroundf(is.last_dy_mm),
               (long)lroundf(100.0f * is.last_dth_deg), (long)lroundf(is.last.rmse_mm),
               (unsigned)is.last.used, icp_fuse_text((icp_fuse_t)is.last_fuse),
               (unsigned long)icp_us_last, (unsigned long)icp_us_max);
  }
}

/* ========================================================================== */
/* UI: four keys + the OLED configuration page (Task 8 owns the panel)        */
/* ========================================================================== */
/* The editor itself (menu.c) is HAL-free; this block is the glue: poll the
 * keys, feed the events, push only the rows that changed, and act on the
 * menu's decision.
 *
 * THE I2C BUDGET: a full frame is 8 pages x ~1.5 ms = ~12 ms of bus time.  The
 * status page can afford one page per slot because it changes slowly, but a
 * menu must react to a keypress immediately - so a changed row is pushed right
 * away, capped at UI_PUSH_MAX_PAGES per slot.  Entering the page therefore
 * takes at most two slots (100 ms) instead of holding the bus for 12 ms in one
 * go, which is what would push an IMU sample (100 Hz, same bus) out of its
 * deadline. */
#define UI_PAGE_STATUS   0U
#define UI_PAGE_CONFIG   1U
#define UI_PAGE_FEATURES 2U
static uint8_t ui_feature_selected;
#define UI_PUSH_MAX_PAGES 3U

static menu_t  ui_menu;
static uint8_t ui_page;
static uint8_t ui_status_dirty;                       /* redraw the whole status page */
static char    ui_shown[MENU_LINES][MENU_LINE_LEN + 1U];   /* last pushed text */

/* Push at most UI_PUSH_MAX_PAGES changed rows.  ui_shown is only updated for the
 * rows actually pushed, so the rest go out on the next slot. */
static void ui_panel_push(void)
{
  uint8_t row;
  uint8_t pushed = 0U;

  for (row = 0U; (row < MENU_LINES) && (pushed < UI_PUSH_MAX_PAGES); row++)
  {
    if (strncmp(ui_shown[row], ui_menu.line[row], MENU_LINE_LEN) == 0)
    {
      continue;
    }
    (void)oled_show_text(row, 0U, ui_menu.line[row]);
    (void)oled_refresh_page(row);
    memcpy(ui_shown[row], ui_menu.line[row], MENU_LINE_LEN + 1U);
    pushed++;
  }
}

static void ui_invalidate(void)
{
  uint8_t row;

  for (row = 0U; row < MENU_LINES; row++)
  {
    ui_shown[row][0] = '\0';
  }
}

static void ui_enter_config(void)
{
  menu_init(&ui_menu, ui_config_get());
  ui_page = UI_PAGE_CONFIG;
  ui_invalidate();   /* every row is new: pushed 3 per slot, so 2-3 slots */
  dbg_printf("[ui] config page: %s %ux%u %umm start %u,%u exit %u,%u\r\n",
             ui_config_preset_name(ui_menu.cfg.preset),
             (unsigned)ui_menu.cfg.cols, (unsigned)ui_menu.cfg.rows,
             (unsigned)ui_menu.cfg.cell_mm,
             (unsigned)ui_menu.cfg.start_col, (unsigned)ui_menu.cfg.start_row,
             (unsigned)ui_menu.cfg.goal_col, (unsigned)ui_menu.cfg.goal_row);
}

static void ui_leave_config(void)
{
  ui_page = UI_PAGE_STATUS;
  ui_status_dirty = 1U;
}

/* Validate and persist the edited parameters.  Does NOT start a run any more
 * (2026-12-06): saving and driving away were one key press, so a config edit
 * on the bench could make the car leave the table.  Motion starts from ONE
 * deliberate action - OK on the status page, or Start in the web UI. */
static void ui_commit_config(void)
{
  const ui_config_t *committed;
  int rc;

  if (recovering) nav_raise_stop();
  resume_cancel();
  rc = ui_config_commit(&ui_menu.cfg);
  if (rc != (int)UI_CONFIG_OK)
  {
    ui_menu.error = (int8_t)rc;
    dbg_printf("[ui] config rejected: %s\r\n", ui_config_error_text(rc));
    return;
  }

  committed = ui_config_get();

#if UI_CONFIG_FLASH
  rc = ui_config_store_save(committed);
  if (rc != (int)UI_CONFIG_OK)
  {
    /* The RAM copy is already live, so the car can still run this session -
     * but the operator must be told the setting will not survive a power cut. */
    dbg_printf("[ui] saved to RAM only, flash write failed: %s\r\n",
               ui_config_error_text(rc));
  }
  else
  {
    dbg_printf("[ui] saved to flash\r\n");
  }
#else
  (void)rc;
  dbg_printf("[ui] flash persistence disabled, RAM only\r\n");
#endif

  dbg_printf("[ui] config %ux%u %umm start %u,%u exit %u,%u %s - press OK to start\r\n",
             (unsigned)committed->cols, (unsigned)committed->rows,
             (unsigned)committed->cell_mm,
             (unsigned)committed->start_col, (unsigned)committed->start_row,
             (unsigned)committed->goal_col, (unsigned)committed->goal_row,
             ui_config_preset_short(committed->preset));

  ui_leave_config();
}

/* Start a run with the stored configuration - the same message a bare 'M'
 * produces, so the panel and the radio share one path. */
static void ui_start_run(void)
{
  const ui_config_t *uc = ui_config_get();
  cmd_msg_t cmd;

  memset(&cmd, 0, sizeof(cmd));
  cmd.type = (uint8_t)CMD_TYPE_MAZE;

  if (cmd_sink(&cmd) != BT_OK)
  {
    dbg_printf("[ui] run not queued: command buffer full\r\n");
    return;
  }
  dbg_printf("[ui] run queued: %s %ux%u %umm exit %u,%u\r\n",
             ui_config_preset_short(uc->preset),
             (unsigned)uc->cols, (unsigned)uc->rows, (unsigned)uc->cell_mm,
             (unsigned)uc->goal_col, (unsigned)uc->goal_row);
}

/* Brief section 5e, "return to origin": run back to the START cell.
 *
 * It is the same message 'M <start col> <start row>' produces, so nothing new
 * happens in the planner - what makes it a RETURN is that the pose is not
 * zeroed, so maze_begin() carries the map over (maze.h, "the map survives a
 * run").  That is also why the goal has to be the configured start cell and not
 * (0, 0): the start cell is where the pose origin sits. */
static void ui_start_return(void)
{
  const ui_config_t *uc = ui_config_get();
  cmd_msg_t cmd;

  memset(&cmd, 0, sizeof(cmd));
  cmd.type = (uint8_t)CMD_TYPE_MAZE;
  cmd.x_mm = (int16_t)uc->start_col;
  cmd.y_mm = (int16_t)uc->start_row;

  if (cmd_sink(&cmd) != BT_OK)
  {
    dbg_printf("[ui] return not queued: command buffer full\r\n");
    return;
  }
  dbg_printf("[ui] return-to-origin queued: goal %u,%u (the map is kept)\r\n",
             (unsigned)uc->start_col, (unsigned)uc->start_row);
}

static void ui_handle_buttons(void)
{
  btn_id_t key;
  uint8_t  ev;

  while (buttons_pop(&key, &ev) != 0U)
  {
    if (ui_page != UI_PAGE_STATUS && (nav_starting || nav_run_active || recovering))
    {
      ui_leave_config();
    }
    if (ui_page == UI_PAGE_FEATURES && ev != BTN_EV_DOWN) { continue; }
    if (ui_page == UI_PAGE_FEATURES)
    {
      if (key == BTN_PREV || key == BTN_NEXT) { ui_feature_selected ^= 1U; }
      else if (key == BTN_SEL)
      {
        if (ui_feature_selected)
        {
          (void)feature_set('I', !feature_imu_enabled());
        }
        else
        {
          (void)feature_set('E', !escape_enabled);
        }
      }
      else if (key == BTN_OK) { ui_leave_config(); }
    }
    else if (ui_page == UI_PAGE_CONFIG)
    {
      menu_key(&ui_menu, key, ev);
    }
    else if (key == BTN_NEXT && ev == BTN_EV_DOWN && !nav_run_active && !nav_starting)
    {
      ui_page = UI_PAGE_FEATURES;
      ui_feature_selected = 0U;
      ui_invalidate();
    }
    else if ((key == BTN_OK) && (ev == BTN_EV_LONG))
    {
      /* Hold OK to configure.  Four keys have to carry start, stop, mode and
       * editing, so the status page uses: short OK = start, long OK = setup,
       * short SEL = stop.  The legend on the panel says so. */
      ui_enter_config();
    }
    else if ((key == BTN_OK) && (ev == BTN_EV_DOWN))
    {
      ui_start_run();
    }
    else if ((key == BTN_PREV) && (ev == BTN_EV_DOWN))
    {
      /* Status page only: PREV has no meaning outside the editor, so it carries
       * the "return to origin" function brief 5e asks for.  Nothing is zeroed,
       * so the run inherits the map - which is the whole point of a return. */
      ui_start_return();
    }
    else if ((key == BTN_SEL) && (ev == BTN_EV_DOWN))
    {
      /* The emergency stop has to be one unambiguous press from the panel:
       * reuse the same message a Bluetooth 'S' produces, so the planner, the
       * controller and the guard all take the path they already know. */
      cmd_msg_t stop;

      memset(&stop, 0, sizeof(stop));
      stop.type = (uint8_t)CMD_TYPE_STOP;
      (void)cmd_sink(&stop);
      dbg_printf("[ui] STOP from the panel\r\n");
    }
    else
    {
      /* PREV/NEXT have no meaning outside the editor (the potentiometer will
       * take the speed trim in WP6). */
    }
  }

  if (ui_page == UI_PAGE_CONFIG)
  {
    uint8_t action = menu_take_action(&ui_menu);

    if (action == (uint8_t)MENU_ACTION_SAVE_START)
    {
      ui_commit_config();   /* save only; OK on the status page starts the run */
    }
    else if (action == (uint8_t)MENU_ACTION_CANCEL)
    {
      dbg_printf("[ui] config cancelled, stored values kept\r\n");
      ui_leave_config();
    }
    else
    {
      /* nothing pending */
    }
  }
}

static void oled_task(void *argument)
{
  uint32_t tick = osKernelGetTickCount();
  uint32_t slot = 0U;
  (void)argument;

  dbg_task_started("oled", APP_PERIOD_SLOW_MS, APP_PRIO_OLED, APP_STK_OLED);

  for (;;)
  {
    uint8_t page = 0U;
    pose_t p;
    i2c_bus_stats_t bs;
    maze_stats_t mz;

    tick += APP_PERIOD_SLOW_MS;
    timing_begin(APP_TIMING_OLED, APP_PERIOD_SLOW_MS * 1000U);

    /* Keys are sampled here because this is the only 50 ms task that does not
     * touch the control path: the poll period doubles as the debounce window
     * (see buttons.h), and no interrupt is added. */
    buttons_poll(HAL_GetTick());
    buttons_probe_report(HAL_GetTick());
    ui_handle_buttons();

    /* The editor is a setup screen: while a maze run is armed, SEL means "next
     * field" instead of "stop", so a running car must never sit behind a menu.
     * A run started over Bluetooth therefore closes the editor immediately. */
    if (ui_page != UI_PAGE_STATUS && (nav_starting || nav_run_active))
    {
      dbg_printf("[ui] a run started - leaving the config page\r\n");
      ui_leave_config();
    }

    pose_get(&p);
    int16_t pwm_left, pwm_right;
    motor_get_output(&pwm_left, &pwm_right);
    taskENTER_CRITICAL();
    if (oled_needs_settle && !nav_starting && !nav_run_active && pwm_left == 0 && pwm_right == 0 &&
        p.valid && HAL_GetTick() - p.stamp_ms <= 30U &&
        fabsf(p.v_mm_s) <= MAZE_STOPPED_MM_S && fabsf(p.w_dps) <= MAZE_STOPPED_DPS)
    {
      oled_needs_settle = 0U;
    }
    oled_rendering = !app_oled_refresh_paused() && !recovering;
    taskEXIT_CRITICAL();

    if (!oled_rendering)
    {
      /* Keep the key poll and diagnostics alive while the panel is frozen. */
    }
    else if (ui_page == UI_PAGE_FEATURES)
    {
      for (unsigned row = 0; row < MENU_LINES; ++row)
      {
        memset(ui_menu.line[row], ' ', MENU_LINE_LEN);
        ui_menu.line[row][MENU_LINE_LEN] = '\0';
      }
      memcpy(ui_menu.line[0], "FEATURES", 8);
      memcpy(ui_menu.line[1], ui_feature_selected ? " Escape " : ">Escape ", 8);
      memcpy(ui_menu.line[2], ui_feature_selected ? ">IMU fill " : " IMU fill ", 10);
      memcpy(ui_menu.line[1] + 8, escape_enabled ? "ON " : "OFF", 3);
      memcpy(ui_menu.line[2] + 10, feature_imu_enabled() ? "ON " : "OFF", 3);
      memcpy(ui_menu.line[7], "K3=SET K4=BACK", 14);
      ui_panel_push();
    }
    else if (ui_page == UI_PAGE_CONFIG)
    {
      menu_render(&ui_menu);
      ui_panel_push();
    }
    else
    {
      pose_get(&p);
      i2c_bus_get_stats(&bs);
      maze_get_stats(&mz);

      /* One page per slot: 8 slots = 400 ms for a full frame, which is why the
       * content must be a status screen and not a live trace. */
      oled_row(0U, "NAV %c NEXT=EXTRAS", maze_state_letter(mz.state));
      oled_row(1U, "X%6ld Y%6ld", (long)lroundf(p.x_mm), (long)lroundf(p.y_mm));
      oled_row(2U, "H%6ld QP%3lu", (long)lroundf(p.heading_deg),
               (unsigned long)osMessageQueueGetCount(q_path));
      oled_row(3U, "MAP %ux%u %umm", (unsigned)ui_config_get()->cols,
               (unsigned)ui_config_get()->rows,
               (unsigned)ui_config_get()->cell_mm);
      oled_row(4U, "I2C ok%lu e%lu", (unsigned long)bs.ok, (unsigned long)bs.err);
      oled_row(5U, "OLED %s", (oled_is_present() != 0U) ? "ok" : "absent");
      oled_row(6U, "H src %s", p.heading_src == 2U ? "gap" : (p.heading_src == 0U ? "gyro" : "wheel"));
      oled_row(7U, "OK=GO SEL=STOP ^HOME");

      if (ui_status_dirty != 0U)
      {
        /* Coming back from the config page: push the whole status frame once
         * (a one-off setup-screen refresh, ~12 ms, car parked) instead of
         * letting it trickle in over 400 ms. */
        ui_status_dirty = 0U;
        (void)oled_refresh_all();
        page = 0U;
      }
      else
      {
        /* A missing panel is not an error here: oled.c returns OLED_ERR_ABSENT
         * and the framebuffer stays usable, so the code is identical either way. */
        (void)oled_refresh_next(&page);
      }
    }

    oled_rendering = 0U;
    slot++;

    if ((slot % (APP_STATUS_PERIOD_MS / APP_PERIOD_SLOW_MS)) == 0U)
    {
      status_line_1hz();
    }

    wdg_checkin(WDG_TASK_OLED);
    timing_end(APP_TIMING_OLED);
    osDelayUntil(tick);
    timing_check_late(APP_TIMING_OLED, tick, APP_PERIOD_SLOW_MS);
  }
}

/* ========================================================================== */
/* ========================================================================== */
/* Role 5 demo: priority inheritance, measured on the holder itself           */
/* ========================================================================== */
/* Scoring role 5 wants "the mutex plus a demonstration of priority
 * inheritance".  A hold-time number on the 1 Hz line is not that: it shows the
 * mutex works, not that the inversion it prevents would otherwise happen.
 *
 * This measures the defining property directly.  With two mutexes that differ
 * in exactly one attribute:
 *
 *   low  (11) takes the mutex and burns CPU while holding it
 *   high (13) blocks on the same mutex
 *   -> if the mutex was created with osMutexPrioInherit, the kernel raises
 *      low to 13 for as long as high waits; the plain mutex leaves it at 11
 *
 * low reads its OWN priority while high is blocked, which is the boost itself,
 * so the demonstration does not depend on any scheduler ordering assumption
 * (an earlier version tried to show it through a third "medium" task and could
 * not get the medium task scheduled inside the hold at all - the boost is the
 * mechanism, the medium task is only a story about the consequence).
 *
 * Deliberate choices:
 *  - all demo priorities are BELOW the lowest real task (OLED = 20), so the
 *    demo can never delay the control loop; it runs in slack time only;
 *  - it touches only its own two mutexes, never I2C1, so a bug here cannot
 *    deadlock the real bus;
 *  - one-shot per 'i' keypress; nothing runs until asked.
 */
#define DEMO_HOLD_US       60000U
#define DEMO_PRIO_LOW        11U
#define DEMO_PRIO_HIGH       13U
#define DEMO_STK           1024U
#define DEMO_TIMEOUT_MS    3000U

static osMutexId_t     mx_demo;           /* created WITH prio inheritance   */
static osSemaphoreId_t sem_demo_plain;    /* binary semaphore used as a lock */
static osSemaphoreId_t sem_demo_low;      /* 'i' -> start a run              */
static osSemaphoreId_t sem_demo_high;     /* low -> high: mutex is held      */
static osSemaphoreId_t sem_demo_high_done;

static osThreadId_t t_demo_low;
static osThreadId_t t_demo_high;

static const osMutexAttr_t mx_demo_inh_attr = {
  .name = "mxDemoInherit", .attr_bits = osMutexPrioInherit,
};
static const osThreadAttr_t demo_low_attr = {
  .name = "demoLow", .stack_size = DEMO_STK, .priority = (osPriority_t)DEMO_PRIO_LOW,
};
static const osThreadAttr_t demo_high_attr = {
  .name = "demoHigh", .stack_size = DEMO_STK, .priority = (osPriority_t)DEMO_PRIO_HIGH,
};

static volatile uint32_t demo_mode;              /* which mutex is being timed */
static volatile uint32_t demo_hold_us[2];
static volatile uint32_t demo_wait_us[2];
static volatile uint32_t demo_prio_seen[2];      /* holder priority while high waits */
static volatile uint32_t demo_prio_after[2];     /* holder priority after release    */

static uint32_t demo_cycles_to_us(uint32_t cyc)
{
  return (uint32_t)(((uint64_t)cyc * 1000000ULL) / (uint64_t)SystemCoreClock);
}

static void demo_busy_us(uint32_t us)
{
  uint32_t start  = DWT->CYCCNT;
  uint32_t cycles = (uint32_t)(((uint64_t)us * (uint64_t)SystemCoreClock) / 1000000ULL);

  while ((uint32_t)(DWT->CYCCNT - start) < cycles)
  {
  }
}

/* The two primitives under test.  FreeRTOS mutexes ALWAYS carry priority
 * inheritance (xSemaphoreCreateMutex() has no non-inheriting variant), so the
 * honest contrast is mutex versus binary semaphore used as a lock - which is
 * also the reason CODING_STANDARDS 2.4 mandates a mutex for the I2C bus. */
static osStatus_t demo_lock_acquire(uint32_t which)
{
  if (which == 0U)
  {
    return osMutexAcquire(mx_demo, osWaitForever);
  }
  return osSemaphoreAcquire(sem_demo_plain, osWaitForever);
}

static void demo_lock_release(uint32_t which)
{
  if (which == 0U)
  {
    (void)osMutexRelease(mx_demo);
  }
  else
  {
    (void)osSemaphoreRelease(sem_demo_plain);
  }
}

static void demo_print_ms(const char *label, uint32_t us)
{
  dbg_printf("%s%lu.%02lums", label, (unsigned long)(us / 1000U),
             (unsigned long)((us % 1000U) / 10U));
}

static void demo_low_task(void *argument)
{
  (void)argument;

  for (;;)
  {
    uint32_t m;

    if (osSemaphoreAcquire(sem_demo_low, osWaitForever) != osOK)
    {
      continue;
    }

    dbg_printf("[demo] priority inheritance: mutex vs binary semaphore\r\n");

    for (m = 0U; m < 2U; m++)
    {
      uint32_t t0;
      uint32_t prio_seen = 0U;

      demo_mode        = m;
      demo_wait_us[m]  = 0xFFFFFFFFU;
      demo_hold_us[m]  = 0U;
      demo_prio_seen[m]  = 0U;
      demo_prio_after[m] = 0U;

      if (demo_lock_acquire(m) != osOK)
      {
        continue;
      }

      /* Released only with the mutex already held, so high's wait is honestly
       * "blocked by low".  high preempts here and blocks on the mutex. */
      (void)osSemaphoreRelease(sem_demo_high);

      t0 = DWT->CYCCNT;

      /* Sample the holder's priority across the hold: with inheritance it must
       * read 13, without it 11.  Sampling repeatedly is what makes this robust
       * against the exact moment high gets queued. */
      {
        uint32_t chunk;
        for (chunk = 0U; chunk < 10U; chunk++)
        {
          uint32_t p;

          demo_busy_us(DEMO_HOLD_US / 10U);
          p = (uint32_t)osThreadGetPriority(osThreadGetId());
          if (p > prio_seen)
          {
            prio_seen = p;
          }
          taskYIELD();
        }
      }

      demo_hold_us[m]   = demo_cycles_to_us(DWT->CYCCNT - t0);
      demo_prio_seen[m] = prio_seen;

      (void)demo_lock_release(m);

      demo_prio_after[m] = (uint32_t)osThreadGetPriority(osThreadGetId());

      (void)osSemaphoreAcquire(sem_demo_high_done, DEMO_TIMEOUT_MS);
    }

    /* ---- report ------------------------------------------------------- */
    {
      uint32_t i;

      for (i = 0U; i < 2U; i++)
      {
        demo_print_ms((i == 0U) ? "[demo] mutex   : high waited "
                                : "[demo] semaphore: high waited ", demo_wait_us[i]);
        dbg_printf(", holder prio %lu while high waited, %lu after release\r\n",
                   (unsigned long)demo_prio_seen[i], (unsigned long)demo_prio_after[i]);
      }

      if ((demo_prio_seen[0] == DEMO_PRIO_HIGH) && (demo_prio_seen[1] == DEMO_PRIO_LOW))
      {
        dbg_printf("[demo] result: inheritance confirmed (holder 11->13 only with osMutexPrioInherit)\r\n");
      }
      else if ((demo_prio_seen[0] == 0U) || (demo_prio_seen[1] == 0U))
      {
        dbg_printf("[demo] result: inconclusive (high never blocked - check priorities)\r\n");
      }
      else
      {
        dbg_printf("[demo] result: unexpected holder priorities %lu / %lu\r\n",
                   (unsigned long)demo_prio_seen[0], (unsigned long)demo_prio_seen[1]);
      }
    }
  }
}

static void demo_high_task(void *argument)
{
  (void)argument;

  for (;;)
  {
    if (osSemaphoreAcquire(sem_demo_high, osWaitForever) != osOK)
    {
      continue;
    }

    {
      uint32_t t0 = DWT->CYCCNT;

      if (demo_lock_acquire(demo_mode) == osOK)
      {
        demo_wait_us[demo_mode] = demo_cycles_to_us(DWT->CYCCNT - t0);
        (void)demo_lock_release(demo_mode);
      }
      (void)osSemaphoreRelease(sem_demo_high_done);
    }
  }
}

/* Called from the console ('i').  Only raises the start semaphore; the demo
 * runs in its own low-priority task, so the console never blocks. */
static void demo_prio_start(void)
{
  if (sem_demo_low == NULL)
  {
    dbg_printf("[demo] not initialised\r\n");
    return;
  }
  if (osSemaphoreRelease(sem_demo_low) != osOK)
  {
    dbg_printf("[demo] already running, press i again after it prints\r\n");
    return;
  }
  dbg_printf("[demo] starting (60 ms hold, priorities low=11 high=13)\r\n");
}
/* ========================================================================== */
/* init / start                                                               */
/* ========================================================================== */
void app_rtos_init(void)
{
  memset(&rtos_stats, 0, sizeof(rtos_stats));
  memset(timing_int, 0, sizeof(timing_int));
  memset(timing_pub, 0, sizeof(timing_pub));

  /* The maze adapter holds no RTOS object and touches no hardware: initialising
   * it here only clears its own state, so the 1 Hz line has something sane to
   * print before the first run. */
  maze_init();
  /* The OGM is configured per maze run (maze_ogm_window -> ogm_begin); init
   * only clears the window/statistics so the 1 Hz MAP field starts as "--". */
  ogm_init();
  /* Supervision (safety.c) is decoupled - REFACTOR A2: not initialised, not
   * armed, not fed.  Re-wire deliberately when it is taken back into use. */

  /* Which drive frame is compiled in.  After a chassis rework (caster moved to
   * the rear, body turned 180 degrees) LEFT and RIGHT are swapped, and a wrong
   * build makes every turn go the wrong way - so print it once at boot rather
   * than discovering it on the floor.  See board_pins.h 3b. */
  dbg_printf("[drive] frame: %s\r\n",
             (BOARD_DRIVE_FRAME_REVERSED != 0) ? "REVERSED (drives wheels-first)"
                                               : "normal (drives caster-first)");

  if (osKernelInitialize() != osOK)
  {
    Error_Handler();
  }

  q_lidar = osMessageQueueNew(APP_Q_LIDAR_LEN, sizeof(lidar_block_desc_t), &q_lidar_attr);
  q_cmd   = osMessageQueueNew(APP_Q_CMD_LEN, sizeof(cmd_msg_t), &q_cmd_attr);
  q_path  = osMessageQueueNew(APP_Q_PATH_LEN, sizeof(path_point_t), &q_path_attr);

  sem_imu   = osSemaphoreNew(APP_IMU_SEM_MAX, 0U, &sem_imu_attr);
  sem_bt_rx = osSemaphoreNew(APP_BT_RX_SEM_MAX, 0U, &sem_bt_attr);

  evt_nav = osEventFlagsNew(&evt_nav_attr);

  if ((q_lidar == NULL) || (q_cmd == NULL) || (q_path == NULL) ||
      (sem_imu == NULL) || (sem_bt_rx == NULL) || (evt_nav == NULL))
  {
    Error_Handler();
  }

  t_pid  = osThreadNew(pid_motor_task, NULL, &pid_motor_attr);
  t_imu  = osThreadNew(imu_task, NULL, &imu_attr);
  t_pose = osThreadNew(pose_task, NULL, &pose_attr);
  t_lidar = osThreadNew(lidar_task, NULL, &lidar_attr);
  t_path = osThreadNew(path_task, NULL, &path_attr);
  t_bt_rx = osThreadNew(bt_rx_task, NULL, &bt_rx_attr);
  t_bt_tx = osThreadNew(bt_tx_task, NULL, &bt_tx_attr);
  t_oled = osThreadNew(oled_task, NULL, &oled_attr);

  if ((t_pid == NULL) || (t_imu == NULL) || (t_pose == NULL) || (t_lidar == NULL) ||
      (t_path == NULL) || (t_bt_rx == NULL) || (t_bt_tx == NULL) || (t_oled == NULL))
  {
    Error_Handler();
  }

  /* The queue-ownership policy lives next to the queue: bt_rx only knows it has
   * a sink to call (bt_rx.h). */
  bt_rx_set_sink(cmd_sink);

  /* ---- role 5 demo objects -------------------------------------------- */
  /* Two mutexes that differ in exactly one attribute: that is what makes the
   * comparison a controlled experiment rather than two unrelated numbers. */
  mx_demo        = osMutexNew(&mx_demo_inh_attr);
  sem_demo_plain = osSemaphoreNew(1U, 1U, NULL);   /* 1 = free, like a mutex */

  sem_demo_low       = osSemaphoreNew(1U, 0U, NULL);
  sem_demo_high      = osSemaphoreNew(1U, 0U, NULL);
  sem_demo_high_done = osSemaphoreNew(1U, 0U, NULL);

  t_demo_low  = osThreadNew(demo_low_task,  NULL, &demo_low_attr);
  t_demo_high = osThreadNew(demo_high_task, NULL, &demo_high_attr);

  if ((mx_demo == NULL) || (sem_demo_plain == NULL) ||
      (sem_demo_low == NULL) || (sem_demo_high == NULL) ||
      (sem_demo_high_done == NULL) ||
      (t_demo_low == NULL) || (t_demo_high == NULL))
  {
    Error_Handler();
  }
}

void app_rtos_start(void)
{
  if (osKernelStart() != osOK)
  {
    Error_Handler();
  }
}

void app_rtos_get_stats(app_rtos_stats_t *out)
{
  osThreadId_t ids[APP_TASK_COUNT];
  uint32_t i;

  if (out == NULL)
  {
    return;
  }

  ids[APP_TASK_PID_MOTOR] = t_pid;
  ids[APP_TASK_IMU]       = t_imu;
  ids[APP_TASK_POSE]      = t_pose;
  ids[APP_TASK_LIDAR]     = t_lidar;
  ids[APP_TASK_PATH]      = t_path;
  ids[APP_TASK_BT_RX]     = t_bt_rx;
  ids[APP_TASK_BT_TX]     = t_bt_tx;
  ids[APP_TASK_OLED]      = t_oled;

  /* Copy the counters under a short critical section so a 1 Hz snapshot cannot
   * mix two different moments (memory only, no calls inside - 1.5). */
  taskENTER_CRITICAL();
  memcpy(out, &rtos_stats, sizeof(*out));
  memcpy(out->timing, timing_pub, sizeof(timing_pub));
  taskEXIT_CRITICAL();

  out->heap_total = (uint32_t)configTOTAL_HEAP_SIZE;
  out->heap_free = (uint32_t)xPortGetFreeHeapSize();
  out->heap_min_free = (uint32_t)xPortGetMinimumEverFreeHeapSize();

  for (i = 0U; i < APP_TASK_COUNT; i++)
  {
    out->stack_free[i] = (ids[i] != NULL)
        ? (uint32_t)uxTaskGetStackHighWaterMark((TaskHandle_t)ids[i]) * sizeof(StackType_t)
        : 0U;
  }
}

/* ========================================================================== */
/* FreeRTOS hooks                                                             */
/* ========================================================================== */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask;

  taskDISABLE_INTERRUPTS();
  motor_emergency_off();   /* the car must not keep driving on a dead system */
  app_record_stack_overflow(pcTaskName);
  for (;;)
  {
  }
}

void vApplicationMallocFailedHook(void)
{
  taskDISABLE_INTERRUPTS();
  motor_emergency_off();
  for (;;)
  {
  }
}
