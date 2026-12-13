#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdint.h>
#include "imu.h"
#include "lidar.h"

#define TELEMETRY_SYNC0  0xAAU
#define TELEMETRY_SYNC1  0x55U
#define TELEMETRY_DATA   0x01U
#define TELEMETRY_STATS  0x02U
#define TELEMETRY_NAV    0x03U

/* NAV frame (2026-12-06): the numbers needed to diagnose a field run without
 * the USB cable, plus a chunk of mirrored log text.  ~10 Hz on the free BT TX
 * slots.  Payload, little-endian, in this order (NAV_FIXED = 46 bytes):
 *   u32 t_ms
 *   i16 x_mm, y_mm, heading_cdeg (pose, centi-deg), gz_ddps (raw gyro, deci-deg/s)
 *   i16 v_mm_s, w_ddps (pose yaw rate, deci-deg/s)
 *   i16 tgt_l, tgt_r (ramped wheel targets, rpm), fb_l, fb_r (encoder rpm)
 *   i16 pwm_l, pwm_r (signed CCR, full scale 840)
 *   u8  maze_state ('I','R','D','B','N','T','E'), planner ('F','A','C')
 *   u8  flags: b0 bypass, b1 gyro clipped now, b2 heading from wheels,
 *              b3 guard armed, b4 run active, b5 escape enabled,
 *              b6 IMU gap fill enabled, b7 feature settings supported
 *   i8  guard result (lidar_guard_result_t)
 *   u16 plan_us, plan_us_max, gyro_sat (count), windup (count), pivot_holds
 *   u8  q_path depth, goal_col, goal_row, speed_scale_pct
 *   u8  log_len, then log_len bytes of ASCII (whole lines, '\n' separated)
 *   -- extension v1 (2026-12-08), AFTER the log text so older decoders, which
 *      slice exactly log_len bytes, ignore it (TELEMETRY_NAV_EXT_LEN bytes):
 *   u8  ext version (1)
 *   u16 wall_l_mm, wall_r_mm, wall_f_mm (nearest echo left/right/front, 0 = none)
 *   u32 ogm_version (OGM integrations so far; 0 = empty map)
 *   u16 ogm_known, ogm_occ (cells; refreshed ~2 Hz)
 *   u8  no-route reason of the last plan (maze_why_t, 0 = ok) */
typedef struct
{
  uint32_t t_ms;
  int16_t  x_mm;
  int16_t  y_mm;
  int16_t  heading_cdeg;
  int16_t  gz_ddps;
  int16_t  v_mm_s;
  int16_t  w_ddps;
  int16_t  tgt_l;
  int16_t  tgt_r;
  int16_t  fb_l;
  int16_t  fb_r;
  int16_t  pwm_l;
  int16_t  pwm_r;
  uint8_t  maze_state;
  uint8_t  planner;
  uint8_t  flags;
  int8_t   guard;
  uint16_t plan_us;
  uint16_t plan_us_max;
  uint16_t gyro_sat;
  uint16_t windup;
  uint16_t pivot_holds;
  uint8_t  q_path;
  uint8_t  goal_col;
  uint8_t  goal_row;
  uint8_t  scale_pct;
  /* extension v1 */
  uint16_t wall_l_mm;
  uint16_t wall_r_mm;
  uint16_t wall_f_mm;
  uint32_t ogm_version;
  uint16_t ogm_known;
  uint16_t ogm_occ;
  uint8_t  why;
} telemetry_nav_t;

#define TELEMETRY_NAV_FIXED   46U
#define TELEMETRY_NAV_LOG_MAX 200U
#define TELEMETRY_NAV_EXT_VER 1U
#define TELEMETRY_NAV_EXT_LEN 16U

int telemetry_send_nav(const telemetry_nav_t *n, const char *log, uint8_t log_len);

/* 1 when no UART5 transfer is in flight (the next send will be accepted). */
uint8_t telemetry_tx_idle(void);

typedef struct
{
  uint32_t frames;
  uint32_t bytes;
  uint32_t drops;    /* frames refused because the channel was busy        */
  uint32_t errors;   /* UART5 errors (mostly RX) + DMA start failures       */
  uint32_t heals;    /* stuck/lost TX completions repaired by the self-heal */
} telemetry_stats_t;

void telemetry_init(void);
uint32_t telemetry_bt_baud(void);
/* DATA frame: heading, gz, ax, ay, point count, distances, and the pose in
 * millimetres APPENDED at the end.  The pose was added so the drive console can
 * draw the path in real time.  It is appended rather than inserted so that any
 * reader which stops after the distances (pc_app/main.py does exactly that)
 * keeps working unchanged. */
int telemetry_send_data(const imu_sample_t *s, const uint16_t *dist,
                        int16_t x_mm, int16_t y_mm, uint8_t flags);
int telemetry_send_stats(uint32_t frames_sent, uint32_t bytes_per_s,
                         const lidar_stats_t *ls, const imu_stats_t *is);
void telemetry_on_error(void);

/* UART5 TX-complete notification.  Called from HAL_UART_TxCpltCallback in app.c
 * (Phase C moved that callback there so USART2's log DMA and UART5's telemetry
 * DMA share one dispatcher instead of fighting over the weak symbol). */
void telemetry_on_tx_complete(void);

void telemetry_get_stats(telemetry_stats_t *out);

#endif
