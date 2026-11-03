
/*****************************************************************
 * File Name          : autopilot.c
 * Author             : Tinta T.
 * Version            : V1.0.0
 * Date               : 2026/04/05
   Description        : Path commander and planning for drone
*****************************************************************/

#include "autopilot.h"
#include "PWM.h"

s_xy_outer_loop_diagnostics xy_outer_loop_diagnostics = {0};

/*###########################################################################################################################################################*/
/* Info */

/*
 * ## NMPC state
 * Both following arrays have the same fields:
 * 	- x_current = measured/estimated current drone state
 * 	- x_ref     = desired/reference drone state for NMPC cost
 *
 * Common states for all model types:
 * 	x[0]  = px [m]
 * 	x[1]  = py [m]
 * 	x[2]  = pz [m]
 *
 * 	x[3]  = vx [m/s]
 * 	x[4]  = vy [m/s]
 * 	x[5]  = vz [m/s]
 *
 * 	x[6]  = qw [-]
 * 	x[7]  = qx [-]
 * 	x[8]  = qy [-]
 * 	x[9]  = qz [-]
 *
 * 	x[10] = wx [rad/s]
 * 	x[11] = wy [rad/s]
 * 	x[12] = wz [rad/s]
 *
 * Instant model:
 * 	NMPC_NX_SIZE = 13
 *
 * First order actuator model:
 * 	NMPC_NX_SIZE = 18
 * 	x[13] = T       [N]
 * 	x[14] = delta_1 [rad]
 * 	x[15] = delta_2 [rad]
 * 	x[16] = delta_3 [rad]
 * 	x[17] = delta_4 [rad]
 *
 * Second order actuator model:
 * 	NMPC_NX_SIZE = 23
 * 	x[13] = T           [N]
 * 	x[14] = T_dot       [N/s]
 * 	x[15] = delta_1     [rad]
 * 	x[16] = delta_2     [rad]
 * 	x[17] = delta_3     [rad]
 * 	x[18] = delta_4     [rad]
 * 	x[19] = delta_dot_1 [rad/s]
 * 	x[20] = delta_dot_2 [rad/s]
 * 	x[21] = delta_dot_3 [rad/s]
 * 	x[22] = delta_dot_4 [rad/s]
 *
 *
 *
 * NMPC input vector - size NMPC_NU = 5
 * Both following arrays has the same fields:
 * 	- u_ref = desired nominal input for NMPC cost, usually hover thrust and neutral trims.
 * 	- u     = optimized control output from NMPC.
 *
 * 	Fields:
 * 	u[0] = thrust / EDF command [%], range 0..100
 * 	u[1] = servo x+ command [deg], range -45..45
 * 	u[2] = servo x- command [deg], range -45..45
 * 	u[3] = servo y+ command [deg], range -45..45
 * 	u[4] = servo y- command [deg], range -45..45
 *
 */



/*###########################################################################################################################################################*/
/* Private functions */
static void ref_clear(double x_ref[NMPC_NX_SIZE]);
static void ref_upright(double x_ref[NMPC_NX_SIZE]);
static void apply_vertical_outer_loop(s_path *path_data, double z_current_m, double vz_min_m_s, double vz_slew_m_s2, double x_ref[NMPC_NX_SIZE]);
static void ref_attitude(double pitch_deg, double roll_deg, double yaw_rad, double x_ref[NMPC_NX_SIZE]);
static void limit_xy_norm(double *x, double *y, double maximum);

static void ref_take_off(s_data_takeoff *data, double x_ref[NMPC_NX_SIZE]);
static void ref_land(s_data_land *data, double x_ref[NMPC_NX_SIZE]);
static void ref_height(s_data_height *data, double x_ref[NMPC_NX_SIZE]);
static void ref_forward(s_data_forward *data, double x_ref[NMPC_NX_SIZE]);
static void ref_backward(s_data_backward *data, double x_ref[NMPC_NX_SIZE]);
static void ref_left(s_data_left *data, double x_ref[NMPC_NX_SIZE]);
static void ref_right(s_data_right *data, double x_ref[NMPC_NX_SIZE]);
static void ref_rotate_cw(s_data_rotate_cw *data, double x_ref[NMPC_NX_SIZE]);
static void ref_rotate_ccw(s_data_rotate_ccw *data, double x_ref[NMPC_NX_SIZE]);
static void ref_hover(s_data_hover *data, double x_ref[NMPC_NX_SIZE]);
static void ref_return_home(s_data_return_home *data, double x_ref[NMPC_NX_SIZE]);


/*###########################################################################################################################################################*/
/* Functions */

/*********************************************************************
 * @fn      execute_flight_command
 *
 * @param   path_data: pointer to flight path data structure
 * @param   x_ref: NMPC reference state vector
 * @param   z_current_m: current altitude [m]
 *
 * @brief   Execute the current flight command and update the NMPC reference state vector
 *
 * @return  0 if successful, 1 if an error occurred
 */
uint8_t execute_flight_command(s_path *path_data, double x_ref[NMPC_NX_SIZE], double z_current_m)
{
	s_flight_command current_command = path_data->flight_path[path_data->command_index]; // Extract current command
	double vz_min_m_s = VZ_REF_MIN_M_S;
	path_data->edf_min_percent = EDF_MIN_FLIGHT_PERCENT;
	path_data->edf_max_percent = EDF_MAX_PERCENT;

	switch (current_command.command)
	{
		// ============================================================
		// TAKE OFF
		// ============================================================
		case COMM_TAKE_OFF:
		{
			ref_take_off(&current_command.takeoff, x_ref);
			path_data->altitude_ref_m = x_ref[2];
			path_data->command_timeout_s = 0;
			break;
		}

		// ============================================================
		// HOVER
		// ============================================================
		case COMM_HOVER:
		{
			path_data->command_timeout_s = current_command.hover.time_s;
			ref_hover(&current_command.hover, x_ref);
			path_data->altitude_ref_m = x_ref[2];
			break;
		}

		// ============================================================
		// LAND
		// ============================================================
		case COMM_LAND:
		{
			//path_data->command_timeout_s = current_command.land.delay_s;
			path_data->command_timeout_s = 0;
			ref_land(&current_command.land, x_ref);
			path_data->altitude_ref_m = x_ref[2];
			vz_min_m_s = VZ_REF_LAND_MIN_M_S;
			path_data->edf_min_percent = EDF_MIN_LAND_PERCENT;
			
			if (z_current_m < LAND_NEAR_GROUND_ALT_M)
			{
				vz_min_m_s = VZ_REF_LAND_NEAR_GROUND_MIN_M_S;
				path_data->edf_max_percent = EDF_MAX_LAND_NEAR_GROUND_PERCENT;
			}
			break;
		}

		// ============================================================
		// CHANGE HEIGHT
		// ============================================================
		case COMM_HEIGHT:
		{
			ref_height(&current_command.height, x_ref);
			path_data->altitude_ref_m = x_ref[2];
			path_data->command_timeout_s = 0;
			break;
		}

		// ============================================================
		// FORWARD
		// ============================================================
		case COMM_FORWARD:
		{
			ref_forward(&current_command.forward, x_ref);
			path_data->command_timeout_s = 0;
			break;
		}

		// ============================================================
		// BACKWARD
		// ============================================================
		case COMM_BACKWARD:
		{
			ref_backward(&current_command.backward, x_ref);
			path_data->command_timeout_s = 0;
			break;
		}

		// ============================================================
		// LEFT
		// ============================================================
		case COMM_LEFT:
		{
			ref_left(&current_command.left, x_ref);
			path_data->command_timeout_s = 0;
			break;
		}

		// ============================================================
		// RIGHT
		// ============================================================
		case COMM_RIGHT:
		{
			ref_right(&current_command.right, x_ref);
			path_data->command_timeout_s = 0;
			break;
		}

		// ============================================================
		// ROTATE CW
		// ============================================================
		case COMM_ROTATE_CW:
		{
			ref_rotate_cw(&current_command.rotate_cw, x_ref);
			path_data->command_timeout_s = 0;
			break;
		}

		// ============================================================
		// ROTATE CCW
		// ============================================================
		case COMM_ROTATE_CCW:
		{
			ref_rotate_ccw(&current_command.rotate_ccw, x_ref);
			path_data->command_timeout_s = 0;
			break;
		}

		// ============================================================
		// WAIT
		// ============================================================
		case COMM_WAIT:
		{
			s_data_wait comm = current_command.wait;
			path_data->command_timeout_s = comm.time_s;

			// Hold current state
			break;
		}

		// ============================================================
		// FOLLOW
		// ============================================================
		case COMM_FOLLOW:
		{
			s_data_follow comm = current_command.follow;
			//path_data->command_timeout_s = comm.timeout_s;
			path_data->command_timeout_s = 0;

			// TODO:
			// GPS tracking
			// Line tracking
			// ArUco tracking

			break;
		}

		// ============================================================
		// ACTION
		// ============================================================
		case COMM_ACTION:
		{
			s_data_action comm = current_command.action;

			switch (comm.action_id)
			{
				case ACTION_TAKE_PHOTO:
					break;

				case ACTION_VIDEO_START:
					break;

				case ACTION_VIDEO_STOP:
					break;

				case ACTION_ACTUATOR:
					break;

				case ACTION_LED_ON:
					break;

				case ACTION_LED_OFF:
					break;

				default:
					return 1;
			}

			break;
		}

		// ============================================================
		// RETURN HOME
		// ============================================================
		case COMM_RETURN_HOME:
		{
			ref_return_home(&current_command.return_home, x_ref);
			path_data->altitude_ref_m = x_ref[2];
			path_data->command_timeout_s = 0;
			break;
		}

		default:
			// Command does not exist
			return 1; // Error
	}

	// Tune vertical speed to stabilize altitude
	x_ref[2] = path_data->altitude_ref_m;
	apply_vertical_outer_loop(path_data, z_current_m, vz_min_m_s, VZ_REF_SLEW_M_S2, x_ref);

	return 0; // OK
}



/*********************************************************************
 * @fn    reset_horizontal_outer_loop
 *
 * @brief  Reset the captured horizontal position and controller states.
 *
 * @return none
 */
static uint8_t horizontal_outer_loop_reset = 1;
static uint8_t land_now_position_captured = 0;
static double land_now_x_ref_m = 0.0;
static double land_now_y_ref_m = 0.0;

void reset_horizontal_outer_loop(void)
{
	horizontal_outer_loop_reset = 1;
	land_now_position_captured = 0;
	land_now_x_ref_m = 0.0;
	land_now_y_ref_m = 0.0;
	xy_outer_loop_diagnostics = (s_xy_outer_loop_diagnostics){0};
}



/*********************************************************************
 * @fn    limit_xy_norm
 *
 * @brief  Limit the length of an XY vector without changing its direction.
 *
 * @return none
 */
static void limit_xy_norm(double *x, double *y, double maximum)
{
	if (x == NULL || y == NULL || maximum < 0.0) return;
	double norm = hypot(*x, *y);

	if (norm > maximum && norm > 0.0)
	{
		double scale = maximum / norm;
		*x *= scale;
		*y *= scale;
	}
}



/*********************************************************************
 * @fn    apply_horizontal_outer_loop
 *
 * @param  x/y current: current world position and velocity
 * @param  yaw_current_rad: current body-to-world yaw angle [rad]
 * @param  x_ref: NMPC reference vector
 *
 * @brief  Convert world position error into slew-limited velocity and
 *         attitude references for the NMPC.
 * 		   Source: https://docs.px4.io/main/en/flight_stack/controller_diagrams
 * 				   https://github.com/PX4/PX4-Autopilot/blob/main/docs/en/flight_stack/controller_diagrams.md
 * 				   https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/mc_pos_control/PositionControl/PositionControl.cpp
 *
 * @return none
 */
void apply_horizontal_outer_loop(e_flight_command command, const double x_current[NMPC_NX_SIZE], double yaw_current_rad, uint8_t optical_flow_valid, double x_ref[NMPC_NX_SIZE])
{
#ifdef USE_XY_OUTER_LOOP
	static double x_position_ref_m = 0.0;
	static double y_position_ref_m = 0.0;
	static double vx_ref_m_s = 0.0;
	static double vy_ref_m_s = 0.0;
	static double vx_filtered_m_s = 0.0;
	static double vy_filtered_m_s = 0.0;
	static double acceleration_trim_x_m_s2 = 0.0;
	static double acceleration_trim_y_m_s2 = 0.0;
	static double ax_command_m_s2 = 0.0;
	static double ay_command_m_s2 = 0.0;
	static double roll_ref_deg = 0.0;
	static double pitch_ref_deg = 0.0;
	static double yaw_ref_rad = 0.0;
	static double yaw_rate_ref_rad_s = 0.0;
	static uint8_t outer_loop_active = 0;
	static uint8_t yaw_outer_loop_active = 0;

	if (x_current == NULL || x_ref == NULL) return;
	if (horizontal_outer_loop_reset)
	{
		x_position_ref_m = 0.0;
		y_position_ref_m = 0.0;
		vx_ref_m_s = 0.0;
		vy_ref_m_s = 0.0;
		vx_filtered_m_s = 0.0;
		vy_filtered_m_s = 0.0;
		acceleration_trim_x_m_s2 = 0.0;
		acceleration_trim_y_m_s2 = 0.0;
		ax_command_m_s2 = 0.0;
		ay_command_m_s2 = 0.0;
		roll_ref_deg = 0.0;
		pitch_ref_deg = 0.0;
		yaw_ref_rad = 0.0;
		yaw_rate_ref_rad_s = 0.0;
		outer_loop_active = 0;
		yaw_outer_loop_active = 0;
		horizontal_outer_loop_reset = 0;
	}

	const double x_current_m = x_current[0];
	const double y_current_m = x_current[1];
	const double z_current_m = x_current[2];
	const double vx_current_m_s = x_current[3];
	const double vy_current_m_s = x_current[4];

	const double dt = AUTOPILOT_UPDATE_DT_S;
	const uint8_t yaw_measurement_valid = isfinite(yaw_current_rad);
	const uint8_t xy_measurement_valid = optical_flow_valid && isfinite(x_current_m) && isfinite(y_current_m) && isfinite(vx_current_m_s) && isfinite(vy_current_m_s) && isfinite(z_current_m) && isfinite(yaw_current_rad) && isfinite(yaw_ref_rad) && (z_current_m >= XY_OUTER_MIN_ALT_M);

	if (yaw_measurement_valid && !yaw_outer_loop_active)
	{
		yaw_ref_rad = yaw_current_rad;
		yaw_rate_ref_rad_s = 0.0;
		yaw_outer_loop_active = 1;
	}

	if (yaw_outer_loop_active && yaw_measurement_valid)
	{
		const uint8_t yaw_rotation_command = (command == COMM_ROTATE_CW || command == COMM_ROTATE_CCW);

		// Outer loop yaw control
		if (yaw_rotation_command)
		{
			// During intentional rotation execute_flight_command() already sets x_ref[12]
			// The quaternion reference follows the current yaw and does not oppose the rotation.
			yaw_ref_rad = yaw_current_rad;
			yaw_rate_ref_rad_s = x_ref[12];
		}
		else
		{
			// Shortest angular error in the range [-pi, +pi].
			const double yaw_error_rad = atan2(sin(yaw_ref_rad - yaw_current_rad), cos(yaw_ref_rad - yaw_current_rad));
			double yaw_rate_target_rad_s = YAW_OUTER_KP * yaw_error_rad;
			yaw_rate_target_rad_s = fmax(-YAW_RATE_REF_MAX_RAD_S, fmin(YAW_RATE_REF_MAX_RAD_S, yaw_rate_target_rad_s));
			const double yaw_rate_step_max = YAW_RATE_REF_SLEW_RAD_S2 * dt;
			double yaw_rate_step = yaw_rate_target_rad_s - yaw_rate_ref_rad_s;
			yaw_rate_step = fmax(-yaw_rate_step_max, fmin(yaw_rate_step_max, yaw_rate_step));
			yaw_rate_ref_rad_s += yaw_rate_step;
			x_ref[12] = yaw_rate_ref_rad_s;
		}
	}

	if (xy_measurement_valid && !outer_loop_active)
	{
		// The PMW3901 origin is reset before flight, therefore the initial target remains 0,0
		x_position_ref_m = 0.0;
		y_position_ref_m = 0.0;
		vx_ref_m_s = 0.0;
		vy_ref_m_s = 0.0;
		vx_filtered_m_s = vx_current_m_s;
		vy_filtered_m_s = vy_current_m_s;
		acceleration_trim_x_m_s2 = 0.0;
		acceleration_trim_y_m_s2 = 0.0;
		ax_command_m_s2 = 0.0;
		ay_command_m_s2 = 0.0;
		roll_ref_deg = 0.0;
		pitch_ref_deg = 0.0;
		outer_loop_active = 1;
	}
	if (!outer_loop_active)
	{
		xy_outer_loop_diagnostics.outer_loop_active = 0;
		if (yaw_outer_loop_active)
		{
			ref_attitude(0.0, 0.0, yaw_ref_rad, x_ref);
			x_ref[10] = 0.0;
			x_ref[11] = 0.0;
		}
		return;
	}

	if (xy_measurement_valid)
	{
		// Horizontal path commands update only the axis they control.
		if (land_now_position_captured)
		{
			x_position_ref_m = land_now_x_ref_m;
			y_position_ref_m = land_now_y_ref_m;
		}
		else switch (command)
		{
			case COMM_FORWARD:
			case COMM_BACKWARD:
				y_position_ref_m = x_ref[1];
				break;

			case COMM_LEFT:
			case COMM_RIGHT:
				x_position_ref_m = x_ref[0];
				break;

			case COMM_RETURN_HOME:
				x_position_ref_m = x_ref[0];
				y_position_ref_m = x_ref[1];
				break;

			default:
				break;
		}
		// Calculate position error and convert it to velocity reference
		double error_x = x_position_ref_m - x_current_m;
		double error_y = y_position_ref_m - y_current_m;

		vx_ref_m_s = XY_OUTER_KP * error_x;
		vy_ref_m_s = XY_OUTER_KP * error_y;
		limit_xy_norm(&vx_ref_m_s, &vy_ref_m_s, VXY_REF_MAX_M_S); // limit the reference velocity 

		// Filter optical flow velocity before using it in the faster velocity loop
		const double velocity_filter_alpha = 1.0 - exp(-dt / (double)VXY_MEAS_LPF_TAU_S); // low-pass filter
		vx_filtered_m_s += velocity_filter_alpha * (vx_current_m_s - vx_filtered_m_s);
		vy_filtered_m_s += velocity_filter_alpha * (vy_current_m_s - vy_filtered_m_s);
	}
	else
	{
		vx_ref_m_s = 0.0;
		vy_ref_m_s = 0.0;
	}

	double ax_requested = 0.0;
	double ay_requested = 0.0;

	// Calculate the requested acceleration based on the velocity error and trim
	if (xy_measurement_valid)
	{
		double velocity_error_x = vx_ref_m_s - vx_filtered_m_s;
		double velocity_error_y = vy_ref_m_s - vy_filtered_m_s;
		ax_requested = VXY_OUTER_KP * velocity_error_x + acceleration_trim_x_m_s2;
		ay_requested = VXY_OUTER_KP * velocity_error_y + acceleration_trim_y_m_s2;
	}

	// Limit the requested acceleration vector and its change per controller step
	double acceleration_max = fmin(XY_ACCEL_REF_MAX_M_S2, XY_GRAVITY_M_S2 * tan(XY_TILT_REF_MAX_DEG * M_PI / 180.0));
	double ax_limited = ax_requested;
	double ay_limited = ay_requested;
	limit_xy_norm(&ax_limited, &ay_limited, acceleration_max);
	double dax = ax_limited - ax_command_m_s2;
	double day = ay_limited - ay_command_m_s2;
	limit_xy_norm(&dax, &day, XY_ACCEL_REF_SLEW_M_S3 * dt);
	ax_command_m_s2 += dax;
	ay_command_m_s2 += day;

	// Compensate constant body forces to balance the torque caused by EDF/CoM offset
#ifdef USE_XY_ACCEL_TRIM
	if (xy_measurement_valid)
	{
		double velocity_error_x = vx_ref_m_s - vx_filtered_m_s;
		double velocity_error_y = vy_ref_m_s - vy_filtered_m_s;
		double dix = VXY_OUTER_KI * velocity_error_x * dt;
		double diy = VXY_OUTER_KI * velocity_error_y * dt;
		double rx = ax_requested - ax_command_m_s2;
		double ry = ay_requested - ay_command_m_s2;
		double residual_norm2 = rx * rx + ry * ry;
		double projection = dix * rx + diy * ry;
		if (residual_norm2 > 1e-12 && projection > 0.0)
		{
			double scale = projection / residual_norm2;
			dix -= scale * rx;
			diy -= scale * ry;
		}
		acceleration_trim_x_m_s2 += dix;
		acceleration_trim_y_m_s2 += diy;
		limit_xy_norm(&acceleration_trim_x_m_s2, &acceleration_trim_y_m_s2, XY_TRIM_ACCEL_MAX_M_S2);
	}
#else
	acceleration_trim_x_m_s2 = 0.0;
	acceleration_trim_y_m_s2 = 0.0;
#endif

	// Rotate the world acceleration request using the desired yaw used by the reference quaternion
	const double yaw_xy_rad = yaw_ref_rad;
	double cos_yaw = cos(yaw_xy_rad);
	double sin_yaw = sin(yaw_xy_rad);
	double acceleration_heading_x = cos_yaw * ax_command_m_s2 + sin_yaw * ay_command_m_s2;
	double acceleration_heading_y = -sin_yaw * ax_command_m_s2 + cos_yaw * ay_command_m_s2;

	// XP/XN stabilizing pair creates a direct body y+ force
	// Add opposite tilt, because correction is in body coordinates, it rotates correctly together with yaw
	acceleration_heading_x += XY_BODY_X_ACCEL_FF_M_S2;
	acceleration_heading_y += XY_BODY_Y_ACCEL_FF_M_S2;

	// Final safety limit of the complete tilt request, including feedforward
	const double body_acceleration_max = XY_GRAVITY_M_S2 * tan(XY_TILT_REF_MAX_DEG * M_PI / 180.0);
	limit_xy_norm(&acceleration_heading_x, &acceleration_heading_y, body_acceleration_max);

	roll_ref_deg = atan2(acceleration_heading_x, XY_GRAVITY_M_S2) * 180.0 / M_PI;
	//pitch_ref_deg = atan2(-acceleration_heading_y, hypot(acceleration_heading_x, XY_GRAVITY_M_S2)) * 180.0 / M_PI; // tested - wrong direction
	pitch_ref_deg = atan2(acceleration_heading_y, hypot(acceleration_heading_x, XY_GRAVITY_M_S2)) * 180.0 / M_PI; // tested - right direction

	x_ref[0] = x_position_ref_m;
	x_ref[1] = y_position_ref_m;
	x_ref[3] = vx_ref_m_s;
	x_ref[4] = vy_ref_m_s;
	ref_attitude(pitch_ref_deg, roll_ref_deg, yaw_xy_rad, x_ref);
	//ref_attitude(-pitch_ref_deg, roll_ref_deg, yaw_xy_rad, x_ref);
	x_ref[10] = 0.0;
	x_ref[11] = 0.0;
	xy_outer_loop_diagnostics.x_position_ref = (float)x_position_ref_m;
	xy_outer_loop_diagnostics.y_position_ref = (float)y_position_ref_m;
	xy_outer_loop_diagnostics.vx_ref = (float)vx_ref_m_s;
	xy_outer_loop_diagnostics.vy_ref = (float)vy_ref_m_s;
	xy_outer_loop_diagnostics.vx_filtered = (float)vx_filtered_m_s;
	xy_outer_loop_diagnostics.vy_filtered = (float)vy_filtered_m_s;
	xy_outer_loop_diagnostics.acceleration_trim_x = (float)acceleration_trim_x_m_s2;
	xy_outer_loop_diagnostics.acceleration_trim_y = (float)acceleration_trim_y_m_s2;
	xy_outer_loop_diagnostics.acceleration_ref_x = (float)ax_command_m_s2;
	xy_outer_loop_diagnostics.acceleration_ref_y = (float)ay_command_m_s2;
	xy_outer_loop_diagnostics.roll_ref = (float)roll_ref_deg;
	xy_outer_loop_diagnostics.pitch_ref = (float)pitch_ref_deg;
	xy_outer_loop_diagnostics.outer_loop_active = outer_loop_active;
#else
	(void)command;
	(void)x_current;
	(void)yaw_current_rad;
	(void)optical_flow_valid;
	(void)x_ref;
	xy_outer_loop_diagnostics = (s_xy_outer_loop_diagnostics){0};
#endif
}



/*********************************************************************
 * @fn    apply_yaw_rate_outer_loop
 *
 * @param  x_current: current NMPC state vector
 * @param  x_ref: NMPC reference state vector
 * @param  nmpc_limiter_enable: normal flight thrust reached flag
 * @param  u: NMPC control vector
 *
 * @brief  Apply yaw-rate PI correction to the fin angles.
 *
 * @return none
 */
void apply_yaw_rate_outer_loop(const double x_current[NMPC_NX_SIZE], const double x_ref[NMPC_NX_SIZE], uint8_t nmpc_limiter_enable, double u[NMPC_NU])
{
	static double yaw_mix_integral_deg = 0.0;

	// Dedicated yaw-rate correction
	const double yaw_rate_error_rad_s = x_ref[NMPC_X_WZ] - x_current[NMPC_X_WZ];

	// Reset between flights, before normal flight thrust is reached
	if (!nmpc_limiter_enable)
	{
		yaw_mix_integral_deg = 0.0;
	}

	yaw_mix_integral_deg += YAW_RATE_KI * yaw_rate_error_rad_s * NMPC_DT_S;
	yaw_mix_integral_deg = fmax(-YAW_RATE_I_MAX_DEG, fmin(YAW_RATE_I_MAX_DEG, yaw_mix_integral_deg));
	double yaw_mix_deg = YAW_RATE_KP * yaw_rate_error_rad_s + yaw_mix_integral_deg;

	yaw_mix_deg = fmax(-YAW_RATE_MAX_DEG, fmin(YAW_RATE_MAX_DEG, yaw_mix_deg));

	// Modify fin angle for yaw correction
	u[1] -= yaw_mix_deg;   // XP
	u[2] -= yaw_mix_deg;   // XN
	u[3] += yaw_mix_deg;   // YP
	u[4] += yaw_mix_deg;   // YN
}



/*********************************************************************
 * @fn    ref_attitude
 * 
 * @param  pitch_deg: desired pitch angle [deg]
 * @param  roll_deg: desired roll angle [deg]
 * @param  yaw_rad: desired yaw angle [rad]
 * @param  x_ref: NMPC reference state vector
 *
 * @brief  Convert firmware pitch/X, roll/Y and yaw/Z references into
 *         the body-to-world quaternion convention used by NMPC.
 */
static void ref_attitude(double pitch_deg, double roll_deg, double yaw_rad, double x_ref[NMPC_NX_SIZE])
{
	double pitch_x_rad = pitch_deg * M_PI / 180.0;
	double roll_y_rad = roll_deg * M_PI / 180.0;
	double cx = cos(0.5 * pitch_x_rad);
	double sx = sin(0.5 * pitch_x_rad);
	double cy = cos(0.5 * roll_y_rad);
	double sy = sin(0.5 * roll_y_rad);
	double cz = cos(0.5 * yaw_rad);
	double sz = sin(0.5 * yaw_rad);

	x_ref[6] = cx * cy * cz + sx * sy * sz;
	x_ref[7] = sx * cy * cz - cx * sy * sz;
	x_ref[8] = cx * sy * cz + sx * cy * sz;
	x_ref[9] = cx * cy * sz - sx * sy * cz;
}


/*********************************************************************
 * @fn    apply_vertical_outer_loop
 *
 * @param  path_data: pointer to flight path data structure
 * @param  z_current_m: current altitude [m]
 * @param  vz_min_m_s: minimum vertical speed reference [m/s]
 * @param  vz_slew_m_s2: maximum vertical speed slew rate [m/s^2]
 * @param  x_ref: NMPC reference state vector
 *
 * @brief  Calculate the vertical speed reference based on the altitude 
 * 		   error and apply slew limiting to smooth transitions. Update the 
 * 		   NMPC reference state vector with the calculated vertical speed reference
 *
 * @return none
 */
static void apply_vertical_outer_loop(s_path *path_data, double z_current_m, double vz_min_m_s, double vz_slew_m_s2, double x_ref[NMPC_NX_SIZE])
{
	// Calculate speed and direction based on error/reference
	double z_err = x_ref[2] - z_current_m;
	double vz_ref_target;

	if (fabs(z_err) < Z_DEADBAND_M)
	{
		vz_ref_target = 0.0;
	}
	else
	{
		vz_ref_target = Z_OUTER_KP * z_err;
	}

    // Limits: use defined values based on direction (up/down)
    if (vz_ref_target > VZ_REF_MAX_M_S) vz_ref_target = VZ_REF_MAX_M_S;
    if (vz_ref_target < vz_min_m_s) vz_ref_target = vz_min_m_s; // Min value can be changed for landing

    path_data->vz_ref_target_m_s = vz_ref_target;

    float max_step = (float)(vz_slew_m_s2 * AUTOPILOT_UPDATE_DT_S);
    float vz_ref = SlewLimit((float)vz_ref_target, (float)path_data->vz_ref_m_s, max_step);

    path_data->vz_ref_m_s = vz_ref;
    x_ref[5] = vz_ref;
}



/*********************************************************************
 * @fn    update_hover_trim
 *
 * @param  path_data: pointer to flight path data structure
 * @param  x_ref: NMPC reference state vector
 * @param  z_current_m: current altitude [m]
 * @param  vz_current_m_s: current vertical speed [m/s]
 * @param  u0_opt_percent: optimized thrust command from NMPC [%]
 * @param  thrust_vertical_factor: factor to adjust vertical thrust
 *
 * @brief  Update the hover trim value based on the current altitude and 
 * 		   vertical speed errors, as well as the optimized thrust command 
 * 		   from NMPC. The hover trim is adjusted to maintain stable hover and 
 * 		   compensate for any biases in the system.
 *
 * @return none
 */
void update_hover_trim(s_path *path_data, const double x_ref[NMPC_NX_SIZE], double z_current_m, double vz_current_m_s, double u0_opt_percent, double thrust_vertical_factor)
{
    if (path_data == NULL || x_ref == NULL) return;

    // Recover a valid nominal value if the path structure was not initialized
    if (path_data->u_hover_trim_percent < U_HOVER_TRIM_MIN_PERCENT || path_data->u_hover_trim_percent > U_HOVER_TRIM_MAX_PERCENT)
    {
        path_data->u_hover_trim_percent = U_HOVER_TRIM_INITIAL_PERCENT;
    }

    // Do not learn or integrate hover trim during landing or other low-altitude references
    if (x_ref[2] <= U_HOVER_ADAPT_Z_REF_MIN_M)
    {
        return;
    }

    double z_err = x_ref[2] - z_current_m;
    double vz_err = x_ref[5] - vz_current_m_s;


    // 1) Hover trim estimator - Learn from u0_opt only very close to stable hover
    if (fabs(z_err) < U_HOVER_ADAPT_Z_ERR_MAX_M &&
        fabs(vz_current_m_s) < U_HOVER_ADAPT_VZ_MAX_M_S &&
        u0_opt_percent > U_HOVER_ADAPT_U0_MIN_PERCENT &&
        u0_opt_percent < U_HOVER_ADAPT_U0_MAX_PERCENT &&
        thrust_vertical_factor >= U_HOVER_ADAPT_VERTICAL_FACTOR_MIN &&
        thrust_vertical_factor <= 1.0)
    {
        double vertical_u0_percent = u0_opt_percent * thrust_vertical_factor;
        path_data->u_hover_trim_percent = (1.0 - U_HOVER_TRIM_ALPHA) * path_data->u_hover_trim_percent + U_HOVER_TRIM_ALPHA * vertical_u0_percent;
    }


    // 2) Altitude and vertical-speed bias integrator, active above the minimum reference height
    // z_err = z_ref - z_current:
    // 	- too high -> negative error -> lower trim
    //  - too low  -> positive error -> raise trim
    path_data->u_hover_trim_percent += (U_HOVER_TRIM_KI_Z * z_err + U_HOVER_TRIM_KI_VZ * vz_err) * AUTOPILOT_UPDATE_DT_S; // old - learn from takeoff
	if (path_data->u_hover_trim_percent > U_HOVER_TRIM_MAX_PERCENT) path_data->u_hover_trim_percent = U_HOVER_TRIM_MAX_PERCENT;
    if (path_data->u_hover_trim_percent < U_HOVER_TRIM_MIN_PERCENT) path_data->u_hover_trim_percent = U_HOVER_TRIM_MIN_PERCENT;
}



/*********************************************************************
 * @fn    	ref_clear
 *
 * @param 	*x_ref: nmpc reference array
 *
 * @brief   Clear complete reference array
 *
 * @return  none
 */
static void ref_clear(double x_ref[NMPC_NX_SIZE])
{
    for (uint8_t i = 0; i < NMPC_NX_SIZE; i++)
    {
        x_ref[i] = 0.0;
    }

}



/*********************************************************************
 * @fn    	ref_upright
 *
 * @param 	*x_ref: nmpc reference array
 *
 * @brief   Fill reference value for quaternion to keep
 * 			drone upright oriented
 *
 * @return  none
 */
static void ref_upright(double x_ref[NMPC_NX_SIZE])
{
    x_ref[6] = 1.0;   // qw
    x_ref[7] = 0.0;   // qx
    x_ref[8] = 0.0;   // qy
    x_ref[9] = 0.0;   // qz

}



/*********************************************************************
 * @fn    	ref_take_off
 *
 * @param 	*data: pointer to all command data
 * @param 	*x_ref: nmpc reference array
 *
 * @brief   Fill reference value for current command
 *
 * @return  none
 */
static void ref_take_off(s_data_takeoff *data, double x_ref[NMPC_NX_SIZE])
{
	ref_clear(x_ref);						// Set everything to zero
	ref_upright(x_ref);						// Set quaternion at 1,0,0,0 to keep drone upright

	// Position
	x_ref[0] = 0.0;                          // hold X
	x_ref[1] = 0.0;                          // hold Y
	x_ref[2] = data->height_cm / 100.0;      // target altitude

	// Velocity
	x_ref[3] = 0.0;
	x_ref[4] = 0.0;
	x_ref[5] = 0.0; // If value is fixed drone overshoots and never reaches the target - maybe use scaling based on height

}



/*********************************************************************
 * @fn    	ref_land
 *
 * @param 	*data: pointer to all command data
 * @param 	*x_ref: nmpc reference array
 *
 * @brief   Fill reference value for current command
 *
 * @return  none
 */
static void ref_land(s_data_land *data, double x_ref[NMPC_NX_SIZE])
{
    ref_clear(x_ref);
    ref_upright(x_ref);

    x_ref[2] = 0.0;
    x_ref[5] = 0.0;      // landing speed, hardcoded for first test

}



/*********************************************************************
 * @fn    	ref_height
 *
 * @param 	*data: pointer to all command data
 * @param 	*x_ref: nmpc reference array
 *
 * @brief   Fill reference value for current command
 *
 * @return  none
 */
static void ref_height(s_data_height *data, double x_ref[NMPC_NX_SIZE])
{
    ref_clear(x_ref);
    ref_upright(x_ref);

    x_ref[2] = data->height_cm / 100.0;
    x_ref[5] = data->speed_cm_s / 100.0;

}



/*********************************************************************
 * @fn    	ref_forward
 *
 * @param 	*data: pointer to all command data
 * @param 	*x_ref: nmpc reference array
 *
 * @brief   Fill reference value for current command
 *
 * @return  none
 */
static void ref_forward(s_data_forward *data, double x_ref[NMPC_NX_SIZE])
{
    ref_clear(x_ref);
    ref_upright(x_ref);

    x_ref[1] = data->target_distance_cm / 100.0;
    x_ref[4] = data->speed_cm_s / 100.0;

}



/*********************************************************************
 * @fn    	ref_backward
 *
 * @param 	*data: pointer to all command data
 * @param 	*x_ref: nmpc reference array
 *
 * @brief   Fill reference value for current command
 *
 * @return  none
 */
static void ref_backward(s_data_backward *data, double x_ref[NMPC_NX_SIZE])
{
    ref_clear(x_ref);
    ref_upright(x_ref);

    x_ref[1] = -(data->target_distance_cm / 100.0);
    x_ref[4] = -(data->speed_cm_s / 100.0);

}



/*********************************************************************
 * @fn    	ref_left
 *
 * @param 	*data: pointer to all command data
 * @param 	*x_ref: nmpc reference array
 *
 * @brief   Fill reference value for current command
 *
 * @return  none
 */
static void ref_left(s_data_left *data, double x_ref[NMPC_NX_SIZE])
{
    ref_clear(x_ref);
    ref_upright(x_ref);

    x_ref[0] = -(data->target_distance_cm / 100.0);
    x_ref[3] = -(data->speed_cm_s / 100.0);

}



/*********************************************************************
 * @fn    	ref_right
 *
 * @param 	*data: pointer to all command data
 * @param 	*x_ref: nmpc reference array
 *
 * @brief   Fill reference value for current command
 *
 * @return  none
 */
static void ref_right(s_data_right *data, double x_ref[NMPC_NX_SIZE])
{
    ref_clear(x_ref);
    ref_upright(x_ref);

    x_ref[0] = data->target_distance_cm / 100.0;
    x_ref[3] = data->speed_cm_s / 100.0;

}



/*********************************************************************
 * @fn    	ref_rotate_cw
 *
 * @param 	*data: pointer to all command data
 * @param 	*x_ref: nmpc reference array
 *
 * @brief   Fill reference value for current command
 *
 * @return  none
 */
static void ref_rotate_cw(s_data_rotate_cw *data, double x_ref[NMPC_NX_SIZE])
{
    ref_clear(x_ref);
    ref_upright(x_ref);

    x_ref[12] = -(data->speed_deg_s * M_PI / 180.0);

}



/*********************************************************************
 * @fn    	ref_rotate_ccw
 *
 * @param 	*data: pointer to all command data
 * @param 	*x_ref: nmpc reference array
 *
 * @brief   Fill reference value for current command
 *
 * @return  none
 */
static void ref_rotate_ccw(s_data_rotate_ccw *data, double x_ref[NMPC_NX_SIZE])
{
    ref_clear(x_ref);
    ref_upright(x_ref);

    x_ref[12] = data->speed_deg_s * M_PI / 180.0;

}



/*********************************************************************
 * @fn    	ref_hover
 *
 * @param 	*data: pointer to all command data
 * @param 	*x_ref: nmpc reference array
 *
 * @brief   Fill reference value for current command
 *
 * @return  none
 */
static void ref_hover(s_data_hover *data, double x_ref[NMPC_NX_SIZE])
{
    ref_clear(x_ref);
    ref_upright(x_ref);

    x_ref[0] = 0.0;
    x_ref[1] = 0.0;
    x_ref[2] = data->height_cm / 100.0;

    x_ref[3] = 0.0;
    x_ref[4] = 0.0;
    x_ref[5] = 0.0;

}



/*********************************************************************
 * @fn    	ref_return_home
 *
 * @param 	*data: pointer to all command data
 * @param 	*x_ref: nmpc reference array
 *
 * @brief   Fill reference value for current command
 *
 * @return  none
 */
static void ref_return_home(s_data_return_home *data, double x_ref[NMPC_NX_SIZE])
{
    ref_clear(x_ref);
    ref_upright(x_ref);

    x_ref[0] = 0.0;
    x_ref[1] = 0.0;
    x_ref[2] = data->height_cm / 100.0;

    x_ref[3] = 0.0;
    x_ref[4] = 0.0;
    x_ref[5] = data->speed_cm_s / 100.0;

}



/*********************************************************************
 * @fn    	land_now
 *
 * @param 	pos_x: data for x position
 * @param 	pos_y: data for y position
 *
 * @brief   Fill reference value for current command - land now
 *
 * @return  none
 */
void land_now(s_path *path_data, double x_ref[NMPC_NX_SIZE],
		double current_x_m, double current_y_m, double z_current_m)
{
	// Capture the horizontal landing point only once when land_now is requested
	if (!land_now_position_captured)
	{
		land_now_x_ref_m = current_x_m;
		land_now_y_ref_m = current_y_m;
		land_now_position_captured = 1;
	}

    if (path_data != NULL)
    {
        path_data->command_cnt = 0;
        path_data->command_index = 0;
        path_data->command_time_s = 0.0f;
        path_data->command_timeout_s = 0;
        path_data->altitude_ref_m = 0.0;
        path_data->edf_min_percent = EDF_MIN_LAND_PERCENT;
        path_data->edf_max_percent = EDF_MAX_PERCENT;
        if (z_current_m < LAND_NEAR_GROUND_ALT_M)
        {
            path_data->edf_max_percent = EDF_MAX_LAND_NEAR_GROUND_PERCENT;
        }
    }

    ref_clear(x_ref);
    ref_upright(x_ref);

    // Hold horizontal position where land_now was requested
    x_ref[0] = land_now_x_ref_m;
    x_ref[1] = land_now_y_ref_m;

    // Land target
    x_ref[2] = 0.0;             // ground height
    x_ref[3] = 0.0;             // no X velocity
    x_ref[4] = 0.0;             // no Y velocity
    double vz_min_m_s = (z_current_m < LAND_NEAR_GROUND_ALT_M) ? VZ_REF_LAND_NEAR_GROUND_MIN_M_S : VZ_REF_LAND_MIN_M_S;
    apply_vertical_outer_loop(path_data, z_current_m, vz_min_m_s, VZ_REF_LAND_NOW_SLEW_M_S2, x_ref);

    x_ref[10] = 0.0;
    x_ref[11] = 0.0;
    x_ref[12] = 0.0;
}



/*********************************************************************
 * @fn    	command_position_reached
 *
 * @param 	*cmd: pointer to current command data
 * @param 	*x_current: nmpc current drone state array
 * @param 	*x_ref: nmpc reference array
 *
 * @brief   Compare if drone reached required position
 *
 * @return  none
 */
uint8_t command_position_reached(s_flight_command *cmd, double x_current[NMPC_NX_SIZE], double x_ref[NMPC_NX_SIZE])
{
    double dx = x_current[0] - x_ref[0];
    double dy = x_current[1] - x_ref[1];
    double dz = x_current[2] - x_ref[2];

    // fabs() - floating point absolute value

    // Commands with similar goals use the same limits
    switch (cmd->command)
    {
        case COMM_TAKE_OFF:
        case COMM_HEIGHT:
        //case COMM_HOVER:
            return fabs(dz) < ALT_TOL_M;	// Check if position in z-axis is reached

        case COMM_FORWARD:
        case COMM_BACKWARD:
            return fabs(dx) < POS_TOL_M;	// Check if position in x-axis is reached

        case COMM_LEFT:
        case COMM_RIGHT:
            return fabs(dy) < POS_TOL_M;	// Check if position in y-axis is reached

        case COMM_RETURN_HOME:
            return sqrt((dx * dx) + (dy * dy) + (dz * dz)) < POS_TOL_M;	// Check if diagonal distance is reached (test)

        case COMM_LAND:
            return x_current[2] < ALT_TOL_M; // Check if position in z-axis is reached

        default:
            return 0;
    }
}
