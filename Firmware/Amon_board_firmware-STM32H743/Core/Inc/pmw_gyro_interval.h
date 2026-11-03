/*****************************************************************
 * File Name          : pmw_gyro_interval.h
 * Author             : Tinta T.
 * Version            : V1.0.0
 * Date               : 2026/09/15
 * Description        : Helper functions for integrating gyroscope data over time intervals
 * Sources            : https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/ekf2/EKF/aid_sources/optical_flow/optical_flow_control.cpp
*****************************************************************/

#ifndef INC_PMW_GYRO_INTERVAL_H_
#define INC_PMW_GYRO_INTERVAL_H_

#include <stddef.h>
#include <stdint.h>

typedef struct {
	float angle_rad[3];
	float omega_rad_s[3];
	float integration_dt_s;
	uint32_t last_cycles;
	uint8_t sample_initialized;
	uint8_t interval_initialized;
} pmw_gyro_interval_t;


static inline void pmw_gyro_reset(pmw_gyro_interval_t *interval)
{
	if (interval == NULL) return;

	interval->angle_rad[0] = 0.0f;
	interval->angle_rad[1] = 0.0f;
	interval->angle_rad[2] = 0.0f;
	interval->omega_rad_s[0] = 0.0f;
	interval->omega_rad_s[1] = 0.0f;
	interval->omega_rad_s[2] = 0.0f;
	interval->integration_dt_s = 0.0f;
	interval->last_cycles = 0U;
	interval->sample_initialized = 0U;
	interval->interval_initialized = 0U;
}


static inline void pmw_gyro_integrate_to(pmw_gyro_interval_t *interval, uint32_t now_cycles, uint32_t system_core_clock_hz)
{
	if (interval == NULL || !interval->sample_initialized || system_core_clock_hz == 0U) return;

	uint32_t elapsed_cycles = (uint32_t)(now_cycles - interval->last_cycles);
	float dt_s = (float)elapsed_cycles / (float)system_core_clock_hz;

	interval->angle_rad[0] += interval->omega_rad_s[0] * dt_s;
	interval->angle_rad[1] += interval->omega_rad_s[1] * dt_s;
	interval->angle_rad[2] += interval->omega_rad_s[2] * dt_s;
	interval->integration_dt_s += dt_s;
	interval->last_cycles = now_cycles;
}


static inline void pmw_gyro_push(pmw_gyro_interval_t *interval, uint32_t now_cycles, uint32_t system_core_clock_hz, float omega_body_x_rad_s, float omega_body_y_rad_s, float omega_body_z_rad_s)
{
	if (interval == NULL || system_core_clock_hz == 0U) return;

	if (!interval->sample_initialized)
	{
		interval->last_cycles = now_cycles;
		interval->sample_initialized = 1U;
	}
	else
	{
		pmw_gyro_integrate_to(interval, now_cycles, system_core_clock_hz);
	}

	interval->omega_rad_s[0] = omega_body_x_rad_s;
	interval->omega_rad_s[1] = omega_body_y_rad_s;
	interval->omega_rad_s[2] = omega_body_z_rad_s;
}


static inline uint8_t pmw_gyro_finish(pmw_gyro_interval_t *interval, uint32_t now_cycles, uint32_t system_core_clock_hz, float angle_rad[3], float *integration_dt_s)
{
	if (angle_rad != NULL)
	{
		angle_rad[0] = 0.0f;
		angle_rad[1] = 0.0f;
		angle_rad[2] = 0.0f;
	}
	if (integration_dt_s != NULL) *integration_dt_s = 0.0f;
	if (interval == NULL || angle_rad == NULL || integration_dt_s == NULL || !interval->sample_initialized || system_core_clock_hz == 0U) return 0U;

	pmw_gyro_integrate_to(interval, now_cycles, system_core_clock_hz);

	if (!interval->interval_initialized)
	{
		interval->angle_rad[0] = 0.0f;
		interval->angle_rad[1] = 0.0f;
		interval->angle_rad[2] = 0.0f;
		interval->integration_dt_s = 0.0f;
		interval->interval_initialized = 1U;
		return 0U;
	}

	angle_rad[0] = interval->angle_rad[0];
	angle_rad[1] = interval->angle_rad[1];
	angle_rad[2] = interval->angle_rad[2];
	*integration_dt_s = interval->integration_dt_s;

	interval->angle_rad[0] = 0.0f;
	interval->angle_rad[1] = 0.0f;
	interval->angle_rad[2] = 0.0f;
	interval->integration_dt_s = 0.0f;

	return (*integration_dt_s > 0.0f) ? 1U : 0U;
}

#endif /* INC_PMW_GYRO_INTERVAL_H_ */
