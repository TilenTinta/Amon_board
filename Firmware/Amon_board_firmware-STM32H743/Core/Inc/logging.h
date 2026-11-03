/*****************************************************************
 * File Name          : logging.h
 * Author             : Tinta T.
 * Version            : V1.0.0
 * Date               : 2026/02/26
 * Description        : Log data to flash / SD card
*****************************************************************/

#ifndef INC_LOGGING_H_
#define INC_LOGGING_H_

#include <stdint.h>
#include "flash_W25QXXX.h"
//#include "flash.h"
#include "../Drivers/littlefs/lfs.h"

#include "drone_data.h"
#include "PMW3901.h"

#if defined(LOG_LITTLEFS) && defined(LOG_RAW_FLASH)
#error "Select only one logging backend: LOG_LITTLEFS or LOG_RAW_FLASH"
#endif

/* IDEAS:
 * - Use multiple logs and delete the oldest:
 * 		- flight_0001.bin
 *		- flight_0002.bin
 *		- flight_0003.bin
 *
 *
 * */

/*###########################################################################################################################################################*/
/* Defines */
#define LOG_BUFFER_SIZE		50	// data size is aligned with frequency at which data is collected


/*###########################################################################################################################################################*/
/* Structs and enums */

typedef enum {
    ext_flash,
    int_flash,
    sd_card
} e_storage_target;


// Keep field order aligned with ground-control LOG_RECORD_STRUCT.
// Current log size and time: 288B * 50log/s = 14400B/s = 16777216 / 14400 = 1165sec = 19 min 25 s
typedef struct {
    uint32_t	timestamp;

    float 		servo_xp;                // Servo x+ [deg]
    float 		servo_xn;                // Servo x- [deg]
    float 		servo_yp;                // Servo y+ [deg]
    float 		servo_yn;                // Servo y- [deg]

    float 	    nmpc_solver_time;        // Raw NMPC solver time [us]
    float       nmpc_control_cycle_time; // Time between actuator command updates [us]
    int			nmpc_solve_status;       // NMPC solver status: 0 = success, 1 = max iterations reached, 2 = infeasible, 3 = other error
    int         nmpc_last_qp_iter;       // Last QP solver iteration count
    int         nmpc_last_qp_status;     // Last QP solver status: 0 = success, 1 = max iterations reached, 2 = infeasible, 3 = other error
    int         nmpc_acados_status;      // Raw acados NLP solver status
    float       nmpc_time_tot_ms;        // Total acados solve time [ms]
    float       nmpc_time_qp_ms;         // QP solver portion of acados time [ms]
    int         nmpc_sqp_iter;           // SQP/SQP_RTI iteration count

    float       nmpc_z_ref;              // NMPC height reference [m]
    float       nmpc_z_current;          // Current height passed to NMPC [m]
    float       nmpc_z_error;            // Height error: z_ref - z_current [m]
    float       nmpc_vz_ref_target;      // Vertical speed target before slew limiter [m/s]
    float       nmpc_vz_ref_slew;        // Vertical speed reference after slew limiter [m/s]
    float       nmpc_vz_current;         // Current vertical speed passed to NMPC [m/s]
    float       nmpc_u0_ref;             // Reference value of the first NMPC input
    float       nmpc_u0_opt;             // Optimized value of the first NMPC input
    float       nmpc_u0_lbu;             // Lower bound of the first NMPC input
    float       nmpc_u0_ubu;             // Upper bound of the first NMPC input

    float 		heading_deg;             // Current heading [deg]
    float 		Pitch;                   // Current pitch [deg]
    float 		Roll;                    // Current roll [deg]
    float 		Yaw;                     // Current yaw [deg]

    float 		accel_x;				 // Raw data - acceleration x
    float 		accel_y;				 // Raw data - acceleration y
    float		accel_z;				 // Raw data - acceleration z

    float 		gyro_x;					 // Raw data - gyro x
    float 		gyro_y;					 // Raw data - gyro y
    float 		gyro_z;					 // Raw data - gyro z

    float		quaternion[4];           // Current orientation quaternion [q0, q1, q2, q3]

    float 		height_TOF_m_filtered;   // Filtered height from TOF sensor [m]
    float       position_x;              // Current x position [m]
    float       position_y;              // Current y position [m]
    float       velocity_x;              // Current x velocity [m/s]
    float       velocity_y;              // Current y velocity [m/s]
    uint16_t 	gyroTemp;                // Gyro temperature [degC]
    uint16_t 	height_TOF_mm;           // Height from TOF sensor [mm]

    uint16_t 	height_baro_m;          // Height from barometer [m]

    uint16_t 	battery_main_voltage;	// Voltage of main board battery
    uint16_t 	battery_edf_voltage;	// Voltage of EDF fan battery

    uint16_t 	temperature;            // Temperature [degC]

    uint32_t 	pressure;               // Pressure [Pa]
    uint8_t 	humidity;               // Humidity [%]
    uint8_t 	edf_percent;			// Percents of power on EDF
	uint8_t     optical_flow_valid;     // Validity of optical flow data
	uint8_t     surface_valid;          // Validity of surface data
	int16_t     raw_delta_x;            // Raw delta x from optical flow
	int16_t     raw_delta_y;            // Raw delta y from optical flow
	float       motion_dt;              // Motion detection threshold
	float       flow_x;                 // Flow x component
	float       flow_y;                 // Flow y component 
	float       flow_x_corrected;       // Corrected flow x component
	float       flow_y_corrected;       // Corrected flow y component
	float       x_position_ref;         // X position reference
	float       y_position_ref;         // Y position reference
	float       vx_ref;                 // X velocity reference
	float       vy_ref;                 // Y velocity reference
	float       vx_filtered;            // Filtered x velocity
	float       vy_filtered;            // Filtered y velocity
	float       acceleration_trim_x;    // Acceleration trim x
	float       acceleration_trim_y;    // Acceleration trim y
	float       acceleration_ref_x;     // Acceleration reference x
	float       acceleration_ref_y;     // Acceleration reference y
	float       roll_ref;               // Roll reference
	float       pitch_ref;              // Pitch reference
	uint32_t    pmw_no_motion_counter;  // PMW frames without motion
	uint32_t    pmw_bad_surface_counter;// PMW frames with invalid surface
	uint32_t    pmw_outlier_counter;    // PMW rejected pixel outliers
	uint32_t    pmw_invalid_dt_counter; // PMW rejected sample intervals
	uint32_t    pmw_spi_error_counter;  // PMW SPI transfer errors
	uint8_t     outer_loop_active;      // Status of outer loop

} s_logging_buffer;

_Static_assert(sizeof(s_logging_buffer) == 288, "s_logging_buffer must match Ground Control log_schema.json");


/*###########################################################################################################################################################*/
/* Functions */

/* LITTLEFS */
int log_init(void);
void log_test_write(void);
void log_test_read(void);
int log_open_file(void);
int log_close_file(void);
void log_add_sample(s_position *pos, s_data *data, s_regulators *reg, s_actuators *actuators, s_PMW3901 *optical_flow);
int log_dump_uart(const char *path, UART_HandleTypeDef *huart);
void log_remove(void);


/* RAW FLASH */


#endif /* INC_LOGGING_H_ */
