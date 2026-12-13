/* Shared host mock for the IMU gap-fill tests (test_imu_gap.c,
 * imu_gap_trace.c).  Same approach as test_imu_fault.c: only time, encoder
 * counts and the I2C register transport are simulated; imu.c, pose.c,
 * sensor_filter.c (and imu_gap.c) are the production sources.
 * Include from exactly one translation unit per test program. */
#ifndef IMU_GAP_MOCK_H
#define IMU_GAP_MOCK_H

#include <stdint.h>
#include <string.h>

#include "board_pins.h"
#include "encoder.h"
#include "i2c_bus.h"

enum { MOCK_WHO_AM_I = 0x75, MOCK_PWR_MGMT_1 = 0x6B, MOCK_SENSOR_DATA = 0x3B };

static uint32_t mock_tick;
static int16_t  mock_gyro;
static int16_t  mock_wheel_l;
static int16_t  mock_wheel_r;
static uint8_t  mock_data_fault;    /* sensor reads fail at once (no delay)  */
static uint8_t  mock_bus_stuck;     /* reads time out after `timeout` ms      */
static uint32_t mock_reads;         /* every i2c_bus_mem_read() call          */
static uint32_t mock_delay_ms;      /* every HAL_Delay() millisecond          */

host_dwt_t host_dwt;
uint32_t SystemCoreClock = 168000000U;
TIM_HandleTypeDef htim6;

uint32_t HAL_GetTick(void) { return mock_tick; }

/* Advance both clocks together, as on the board. */
static void mock_advance_ms(uint32_t ms)
{
  mock_tick += ms;
  host_dwt.CYCCNT += ms * (SystemCoreClock / 1000U);
}

void HAL_Delay(uint32_t ms)
{
  mock_delay_ms += ms;
  mock_advance_ms(ms);
}

int HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *timer) { return (timer == &htim6) ? 0 : -1; }
int app_rtos_imu_tick(void) { return 0; }
int i2c_bus_recover(void) { return mock_bus_stuck ? I2C_BUS_TIMEOUT : I2C_BUS_OK; }

int i2c_bus_mem_read(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len, uint32_t timeout)
{
  (void)addr;
  mock_reads++;
  if (mock_bus_stuck)
  {
    mock_advance_ms(timeout);
    return I2C_BUS_TIMEOUT;
  }
  if ((reg == MOCK_WHO_AM_I) && (len == 1U))
  {
    buf[0] = 0x70U;
    return I2C_BUS_OK;
  }
  if ((reg == MOCK_SENSOR_DATA) && (len == 14U) && !mock_data_fault)
  {
    memset(buf, 0, len);
    buf[12] = (uint8_t)((uint16_t)mock_gyro >> 8);
    buf[13] = (uint8_t)mock_gyro;
    return I2C_BUS_OK;
  }
  return I2C_BUS_ERR;
}

int i2c_bus_mem_write(uint8_t addr, uint8_t reg, const uint8_t *buf, uint16_t len, uint32_t timeout)
{
  (void)addr; (void)reg; (void)buf; (void)timeout;
  return (len == 1U && !mock_bus_stuck) ? I2C_BUS_OK : I2C_BUS_ERR;
}

void encoder_zero(void) { }
int encoder_sample(uint32_t period, int16_t *left, int16_t *right)
{
  (void)period;
  *left = mock_wheel_l;
  *right = mock_wheel_r;
  return 0;
}

#endif /* IMU_GAP_MOCK_H */
