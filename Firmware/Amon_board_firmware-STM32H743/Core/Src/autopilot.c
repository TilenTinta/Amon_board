
/*****************************************************************
 * File Name          : autopilot.c
 * Author             : Tinta T.
 * Version            : V1.0.0
 * Date               : 2026/04/05
   Description        : Path commander and planning for drone
*****************************************************************/

#include "autopilot.h"
#include "PWM.h"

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
static void apply_vertical_outer_loop(s_path *path_data, double z_current_m,
		double vz_min_m_s, double vz_slew_m_s2,
		double x_ref[NMPC_NX_SIZE]);
static void ref_attitude(double pitch_deg, double roll_deg, double yaw_rad,
		double x_ref[NMPC_NX_SIZE]);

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
 * @fn    apply_horizontal_outer_loop
 *
 * @param  x/y current: current world position and velocity
 * @param  yaw_current_rad: current body-to-world yaw angle [rad]
 * @param  x_ref: NMPC reference vector
 *
 * @brief  Convert world position error into slew-limited velocity and
 *         attitude references for the NMPC.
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
	static double roll_ref_deg = 0.0;
	static double pitch_ref_deg = 0.0;
	static uint8_t outer_loop_active = 0;

	if (x_current == NULL || x_ref == NULL) return;

	const double x_current_m = x_current[0];
	const double y_current_m = x_current[1];
	const double z_current_m = x_current[2];
	const double vx_current_m_s = x_current[3];
	const double vy_current_m_s = x_current[4];

	const double roll_hover_trim_deg = atan2(XY_THRUST_OFFSET_X_M, XY_ROLL_FIN_LEVER_M) * 180.0 / M_PI;
	const double pitch_hover_trim_deg = -atan2(XY_THRUST_OFFSET_Y_M, XY_PITCH_FIN_LEVER_M) * 180.0 / M_PI;
	const uint8_t measurement_valid = optical_flow_valid && isfinite(x_current_m) && isfinite(y_current_m) && isfinite(vx_current_m_s) && isfinite(vy_current_m_s) && isfinite(z_current_m) && (z_current_m >= XY_OUTER_MIN_ALT_M);

	if (measurement_valid && !outer_loop_active)
	{
		// Capture the current position when position hold becomes available.
		x_position_ref_m = x_current_m;
		y_position_ref_m = y_current_m;
		vx_ref_m_s = 0.0;
		vy_ref_m_s = 0.0;
		roll_ref_deg = 0.0;
		pitch_ref_deg = 0.0;
		outer_loop_active = 1;
	}

	if (measurement_valid)
	{
		// Horizontal path commands update only the axis they control.
		switch (command)
		{
			case COMM_FORWARD:
			case COMM_BACKWARD:
				x_position_ref_m = x_ref[0];
				break;

			case COMM_LEFT:
			case COMM_RIGHT:
				y_position_ref_m = x_ref[1];
				break;

			case COMM_RETURN_HOME:
				x_position_ref_m = x_ref[0];
				y_position_ref_m = x_ref[1];
				break;

			default:
				break;
		}

		double error_x = x_position_ref_m - x_current_m;
		double error_y = y_position_ref_m - y_current_m;

		double vx_ref_target_m_s = (fabs(error_x) < XY_DEADBAND_M) ? 0.0 : XY_OUTER_KP * error_x;
		double vy_ref_target_m_s = (fabs(error_y) < XY_DEADBAND_M) ? 0.0 : XY_OUTER_KP * error_y;

		if (vx_ref_target_m_s > VXY_REF_MAX_M_S) vx_ref_target_m_s = VXY_REF_MAX_M_S;
		if (vx_ref_target_m_s < -VXY_REF_MAX_M_S) vx_ref_target_m_s = -VXY_REF_MAX_M_S;
		if (vy_ref_target_m_s > VXY_REF_MAX_M_S) vy_ref_target_m_s = VXY_REF_MAX_M_S;
		if (vy_ref_target_m_s < -VXY_REF_MAX_M_S) vy_ref_target_m_s = -VXY_REF_MAX_M_S;

		const float velocity_max_step = VXY_REF_SLEW_M_S2 * AUTOPILOT_UPDATE_DT_S;
		vx_ref_m_s = SlewLimit((float)vx_ref_target_m_s, (float)vx_ref_m_s, velocity_max_step);
		vy_ref_m_s = SlewLimit((float)vy_ref_target_m_s, (float)vy_ref_m_s, velocity_max_step);
	}
	else
	{
		outer_loop_active = 0;
		const float velocity_max_step = VXY_REF_SLEW_M_S2 * AUTOPILOT_UPDATE_DT_S;
		vx_ref_m_s = SlewLimit(0.0f, (float)vx_ref_m_s, velocity_max_step);
		vy_ref_m_s = SlewLimit(0.0f, (float)vy_ref_m_s, velocity_max_step);
	}

	double roll_correction_deg = 0.0;
	double pitch_correction_deg = 0.0;

	if (measurement_valid)
	{
		double acceleration_ref_x = VXY_OUTER_KP * (vx_ref_m_s - vx_current_m_s);
		double acceleration_ref_y = VXY_OUTER_KP * (vy_ref_m_s - vy_current_m_s);

		if (acceleration_ref_x > XY_ACCEL_REF_MAX_M_S2) acceleration_ref_x = XY_ACCEL_REF_MAX_M_S2;
		if (acceleration_ref_x < -XY_ACCEL_REF_MAX_M_S2) acceleration_ref_x = -XY_ACCEL_REF_MAX_M_S2;
		if (acceleration_ref_y > XY_ACCEL_REF_MAX_M_S2) acceleration_ref_y = XY_ACCEL_REF_MAX_M_S2;
		if (acceleration_ref_y < -XY_ACCEL_REF_MAX_M_S2) acceleration_ref_y = -XY_ACCEL_REF_MAX_M_S2;

		// Rotate the world acceleration request into the current drone body frame.
		double cos_yaw = cos(yaw_current_rad);
		double sin_yaw = sin(yaw_current_rad);
		double acceleration_body_x = cos_yaw * acceleration_ref_x + sin_yaw * acceleration_ref_y;
		double acceleration_body_y = -sin_yaw * acceleration_ref_x + cos_yaw * acceleration_ref_y;

		roll_correction_deg = atan2(acceleration_body_x, XY_GRAVITY_M_S2) * 180.0 / M_PI;
		pitch_correction_deg = -atan2(acceleration_body_y, XY_GRAVITY_M_S2) * 180.0 / M_PI;

		if (roll_correction_deg > XY_TILT_REF_MAX_DEG) roll_correction_deg = XY_TILT_REF_MAX_DEG;
		if (roll_correction_deg < -XY_TILT_REF_MAX_DEG) roll_correction_deg = -XY_TILT_REF_MAX_DEG;
		if (pitch_correction_deg > XY_TILT_REF_MAX_DEG) pitch_correction_deg = XY_TILT_REF_MAX_DEG;
		if (pitch_correction_deg < -XY_TILT_REF_MAX_DEG) pitch_correction_deg = -XY_TILT_REF_MAX_DEG;
	}

	double roll_ref_target_deg = roll_hover_trim_deg + roll_correction_deg;
	double pitch_ref_target_deg = pitch_hover_trim_deg + pitch_correction_deg;

	if (roll_ref_target_deg > XY_TILT_REF_ABS_MAX_DEG) roll_ref_target_deg = XY_TILT_REF_ABS_MAX_DEG;
	if (roll_ref_target_deg < -XY_TILT_REF_ABS_MAX_DEG) roll_ref_target_deg = -XY_TILT_REF_ABS_MAX_DEG;
	if (pitch_ref_target_deg > XY_TILT_REF_ABS_MAX_DEG) pitch_ref_target_deg = XY_TILT_REF_ABS_MAX_DEG;
	if (pitch_ref_target_deg < -XY_TILT_REF_ABS_MAX_DEG) pitch_ref_target_deg = -XY_TILT_REF_ABS_MAX_DEG;

	const float tilt_max_step = XY_TILT_REF_SLEW_DEG_S * AUTOPILOT_UPDATE_DT_S;
	roll_ref_deg = SlewLimit((float)roll_ref_target_deg, (float)roll_ref_deg, tilt_max_step);
	pitch_ref_deg = SlewLimit((float)pitch_ref_target_deg, (float)pitch_ref_deg, tilt_max_step);

	x_ref[0] = x_position_ref_m;
	x_ref[1] = y_position_ref_m;
	x_ref[3] = vx_ref_m_s;
	x_ref[4] = vy_ref_m_s;
	ref_attitude(pitch_ref_deg, roll_ref_deg, 0.0, x_ref);
	x_ref[10] = 0.0;
	x_ref[11] = 0.0;
#else
	(void)command;
	(void)x_current;
	(void)yaw_current_rad;
	(void)optical_flow_valid;
	(void)x_ref;
#endif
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
    path_data->u_hover_trim_percent +=
            (U_HOVER_TRIM_KI_Z * z_err + U_HOVER_TRIM_KI_VZ * vz_err) * AUTOPILOT_UPDATE_DT_S;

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

    x_ref[0] = data->target_distance_cm / 100.0;
    x_ref[3] = data->speed_cm_s / 100.0;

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

    x_ref[0] = -(data->target_distance_cm / 100.0);
    x_ref[3] = -(data->speed_cm_s / 100.0);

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

    x_ref[1] = -(data->target_distance_cm / 100.0);
    x_ref[4] = -(data->speed_cm_s / 100.0);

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

    x_ref[1] = data->target_distance_cm / 100.0;
    x_ref[4] = data->speed_cm_s / 100.0;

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
    x_ref[0] = current_x_m;
    x_ref[1] = current_y_m;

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
