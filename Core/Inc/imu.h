#ifndef IMU_H
#define IMU_H

#include <stdint.h>

typedef struct
{
  float heading_deg;
  float gz_dps;
  float ax_g;
  float ay_g;
  uint8_t valid;
  uint8_t saturated;   /* last gyro sample clipped (not integrated) */
} imu_sample_t;

typedef struct
{
  uint32_t ticks;
  uint32_t samples;
  uint32_t skipped;
  uint32_t errors;
  uint32_t first_sample_ms;
  uint32_t recoveries;
  uint32_t saturated;  /* gyro samples at full scale since boot */
} imu_stats_t;

typedef struct
{
  uint32_t age_ms;
  uint32_t ticks;
  uint32_t skipped;
  uint32_t read_errors;
  int last_i2c_rc;
} imu_outage_t;

/* Outage counters since the last successful read. Caller holds a critical section. */
void imu_get_outage(imu_outage_t *out);

#define IMU_STALE_MS 100U
#define IMU_READY_SAMPLES 3U

int imu_init(void);
int imu_recover(void (*wait_ms)(uint32_t));
uint8_t imu_stale(void);
/* Navigation may bridge brief IMU outages with wheel odometry. */
uint8_t imu_nav_stop_due(void);
uint8_t imu_ready(void);
extern uint32_t imu_diag_status;
extern uint32_t imu_diag_err;
extern uint32_t imu_diag_who;

/* Start the TIM6 10 ms cadence.  The ISR releases a semaphore; it does not
 * sample.  Call once, before osKernelStart(). */
void imu_start(void);

/* Perform ONE sample + heading integration in the calling task's context.
 * The IMU task calls this after osSemaphoreAcquire(), which is the whole point
 * of the Phase C change: no I2C traffic from interrupt context, and the shared
 * bus mutex is held across the transfer.
 *
 * Returns 0 on success, -1 if no IMU was detected at init, -2 on a bus error
 * (counted once here; persistent failures are handled by the IMU task). */
int imu_sample_once(void);

void imu_reset_heading(void);

void imu_get(imu_sample_t *out);
void imu_get_stats(imu_stats_t *out);

/* Wheels-still hint for the gyro's zero-velocity bias tracking
 * (sensor_filter.h, gyro_filter_step).  Written by the Pose task every 10 ms
 * (1 = both encoder deltas were zero), read by the IMU task.  One byte. */
void imu_set_wheels_still(uint8_t still);

/* Gyro filter diagnostics: current bias (deg/s), spikes removed, ZUPT samples. */
void imu_get_filter(float *bias_dps, uint32_t *spikes, uint32_t *zupt_samples);

#endif
