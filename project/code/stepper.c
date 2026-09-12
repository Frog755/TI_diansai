#include "stepper.h"
#include "pid.h"
#include "vision_uart.h"
#include "longitudinal_accel.h"

static volatile uint32 step_pulse_count = 0U;
static volatile uint8 step_pulse_level = 0U;
static volatile int32 step_position = 0;
static volatile int8 step_position_delta = 1;
static float filtered_vision_error = 0.0f;
static float last_filtered_vision_error = 0.0f;
static float filtered_error_velocity = 0.0f;
static int32 static_error_target_bias = 0;
static uint8 vision_error_history_valid = 0U;
static uint8 vision_error_startup_samples = 0U;
static float longitudinal_accel_g = 0.0f;
static float lateral_accel_g = 0.0f;
static float gyro_z_dps = 0.0f;
static int32 accel_feedforward_position = 0;

static void stepper_crtl(uint32 state, void *ptr)
{
    (void)state;
    (void)ptr;

    if(0U == step_pulse_count)
    {
        pit_disable(STEP_PIT);
        gpio_low(STEP_PUL);
        step_pulse_level = 0U;
        return;
    }

    step_pulse_level = !step_pulse_level;
    gpio_set_level(STEP_PUL, step_pulse_level);

    if(!step_pulse_level)
    {
        step_pulse_count--;
        step_position += step_position_delta;
        if(0U == step_pulse_count)
        {
            pit_disable(STEP_PIT);
        }
    }
}

void step_init(void)
{
    gpio_init(STEP_DIR, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    gpio_init(STEP_PUL, GPO, GPIO_LOW, GPO_PUSH_PULL);
    gpio_init(STEP_EN, GPO, GPIO_HIGH, GPO_PUSH_PULL);

    pit_us_init(STEP_PIT, STEPPER_CTRL_PULSE_US, stepper_crtl, NULL);
    pit_disable(STEP_PIT);

    angle_pid.Kp = STEPPER_CTRL_KP;
    angle_pid.Kd = STEPPER_CTRL_KD;
    PID_reset_runtime(&angle_pid);
    filtered_vision_error = 0.0f;
    last_filtered_vision_error = 0.0f;
    filtered_error_velocity = 0.0f;
    static_error_target_bias = 0;
    vision_error_history_valid = 0U;
    vision_error_startup_samples = 0U;
    longitudinal_accel_g = 0.0f;
    lateral_accel_g = 0.0f;
    gyro_z_dps = 0.0f;
    accel_feedforward_position = 0;
}

void step_enable(void)
{
    gpio_high(STEP_EN);
}

void step_disable(void)
{
    step_stop();
    gpio_low(STEP_EN);
}

void step_set_dir(STEP_DIR_E dir)
{
    if(STEP_FORWARD == dir)
    {
        gpio_low(STEP_DIR);
    }
    else
    {
        gpio_high(STEP_DIR);
    }
}

void step_stop(void)
{
    pit_disable(STEP_PIT);

    if(step_pulse_level && (step_pulse_count > 0U))
    {
        step_position += step_position_delta;
    }

    step_pulse_count = 0U;
    gpio_low(STEP_PUL);
    step_pulse_level = 0U;
}

uint8 step_is_running(void)
{
    return (step_pulse_count > 0U);
}

#if 0
void stepper_interpolation_reset(void)
{
    step_interpolation_pulse = 0;
}

int32 stepper_interpolation(int32 target_pulse)
{
    // 限制相邻控制帧的脉冲变化，避免速度和方向突变。
    if(target_pulse > step_interpolation_pulse + STEPPER_INTERP_STEP)
    {
        step_interpolation_pulse += STEPPER_INTERP_STEP;
    }
    else if(target_pulse < step_interpolation_pulse - STEPPER_INTERP_STEP)
    {
        step_interpolation_pulse -= STEPPER_INTERP_STEP;
    }
    else
    {
        step_interpolation_pulse = target_pulse;
    }

    return step_interpolation_pulse;
}

#endif

int32 step_get_position(void)
{
    return step_position;
}

void step_set_position(int32 position)
{
    if(position < STEPPER_MIN_POSITION)
    {
        step_position = STEPPER_MIN_POSITION;
    }
    else if(position > STEPPER_MAX_POSITION)
    {
        step_position = STEPPER_MAX_POSITION;
    }
    else
    {
        step_position = position;
    }

    static_error_target_bias = 0;
}

void stepper_set_inertial_feedback(float longitudinal_g, float lateral_g, float gyro_z)
{
    longitudinal_accel_g = longitudinal_g;
    lateral_accel_g = lateral_g;
    gyro_z_dps = gyro_z;
}

void step_move(int32 pulse, uint16 us)
{
    uint32 pulse_count;

    step_stop();
    if((0 == pulse) || (0U == us))
    {
        return;
    }

    if(pulse > 0)
    {
        step_set_dir(STEP_FORWARD);
        pulse_count = (uint32)pulse;
        step_position_delta = 1;
    }
    else
    {
        step_set_dir(STEP_BACKWARD);
        pulse_count = (uint32)(-(pulse + 1)) + 1U;
        step_position_delta = -1;
    }

    // 目标位置超出范围时，只走到机械边界
    if(step_position_delta > 0)
    {
        if(step_position >= STEPPER_MAX_POSITION)
        {
            return;
        }
        if((int32)pulse_count > STEPPER_MAX_POSITION - step_position)
        {
            pulse_count = (uint32)(STEPPER_MAX_POSITION - step_position);
        }
    }
    else
    {
        if(step_position <= STEPPER_MIN_POSITION)
        {
            return;
        }
        if((int32)pulse_count > step_position - STEPPER_MIN_POSITION)
        {
            pulse_count = (uint32)(step_position - STEPPER_MIN_POSITION);
        }
    }

    step_pulse_count = pulse_count;
    pit_us_init(STEP_PIT, us, stepper_crtl, NULL);
}

void stepper_position_control(void)
{
    int32 target_position;
    int32 position_error;
    int32 predicted_error;
    int16 current_error;
    float error_delta;
    float prediction_gain;
    float control_output;
    float velocity_magnitude;
    float velocity_feedback_gain;
    float turn_rate;
    float turn_ratio;
    int32 accel_feedforward;
    int32 lateral_feedforward;
    int32 correction_nudge;

    if(!vision_error_updated)
    {
        return;
    }

    vision_error_updated = 0U;

    current_error = vision_error;
    if(vision_target_changed)
    {
        vision_target_changed = 0U;
        filtered_vision_error = (float)current_error;
        last_filtered_vision_error = filtered_vision_error;
        filtered_error_velocity = 0.0f;
        PID_reset_runtime(&angle_pid);
        angle_pid.Last_Err = filtered_vision_error;
        angle_pid.Previous_Err = filtered_vision_error;
        static_error_target_bias = 0;
        vision_error_history_valid = 1U;
        vision_error_startup_samples = STEPPER_STARTUP_SETTLE_SAMPLES;
    }
    else if(!vision_error_history_valid)
    {
        filtered_vision_error = (float)current_error;
        last_filtered_vision_error = filtered_vision_error;
        filtered_error_velocity = 0.0f;
        angle_pid.Last_Err = filtered_vision_error;
        angle_pid.Previous_Err = filtered_vision_error;
        vision_error_history_valid = 1U;
        vision_error_startup_samples = STEPPER_STARTUP_SETTLE_SAMPLES;
    }
    else
    {
        if(((current_error > STEPPER_DEADBAND) && (filtered_vision_error < 0.0f)) ||
           ((current_error < -STEPPER_DEADBAND) && (filtered_vision_error > 0.0f)))
        {
            filtered_vision_error = (float)current_error;
        }
        else
        {
            filtered_vision_error += STEPPER_FILTER_ALPHA *
                                     ((float)current_error - filtered_vision_error);
        }
    }

    error_delta = filtered_vision_error - last_filtered_vision_error;
    filtered_error_velocity += STEPPER_VELOCITY_FILTER_ALPHA *
                               (error_delta - filtered_error_velocity);

    if(Abs((int)filtered_vision_error) > Abs((int)last_filtered_vision_error))
    {
        prediction_gain = STEPPER_PREDICTION_OUTWARD_GAIN;
    }
    else
    {
        prediction_gain = STEPPER_PREDICTION_INWARD_GAIN;
    }

    predicted_error = (int32)(filtered_vision_error +
                              prediction_gain *
                              (filtered_vision_error - last_filtered_vision_error));

    if((current_error >= STEPPER_DEADBAND) && (predicted_error < 0))
    {
        predicted_error = current_error;
    }
    else if((current_error <= -STEPPER_DEADBAND) && (predicted_error > 0))
    {
        predicted_error = current_error;
    }

    last_filtered_vision_error = filtered_vision_error;

    if(predicted_error > STEPPER_ERROR_MAX)
    {
        predicted_error = STEPPER_ERROR_MAX;
    }
    else if(predicted_error < STEPPER_ERROR_MIN)
    {
        predicted_error = STEPPER_ERROR_MIN;
    }

    if(vision_error_startup_samples > 0U)
    {
        predicted_error = (int32)filtered_vision_error;
        filtered_error_velocity = 0.0f;
        angle_pid.Last_Err = (float)predicted_error;
        angle_pid.Previous_Err = (float)predicted_error;
        vision_error_startup_samples--;
    }

    velocity_magnitude = (filtered_error_velocity >= 0.0f) ?
                         filtered_error_velocity : -filtered_error_velocity;

    if(((current_error > STEPPER_DEADBAND) && (static_error_target_bias < 0)) ||
       ((current_error < -STEPPER_DEADBAND) && (static_error_target_bias > 0)))
    {
        static_error_target_bias = 0;
    }

    if((predicted_error > -STEPPER_DEADBAND) &&
       (predicted_error < STEPPER_DEADBAND) &&
       (velocity_magnitude < STEPPER_VELOCITY_DEADBAND))
    {
        angle_pid.Last_Err = (float)predicted_error;
        static_error_target_bias = 0;
        target_position = 0;
    }
    else
    {
        control_output = angle_PID(&angle_pid, (float)predicted_error);
        if(current_error > 0)
        {
            control_output *= STEPPER_POSITIVE_ERROR_OUTPUT_SCALE;
        }
        else
        {
            control_output *= STEPPER_NEGATIVE_ERROR_OUTPUT_SCALE;
        }

        velocity_feedback_gain = (filtered_error_velocity < 0.0f) ?
                                 STEPPER_UPWARD_VELOCITY_FEEDBACK_GAIN :
                                 STEPPER_DOWNWARD_VELOCITY_FEEDBACK_GAIN;
        control_output += velocity_feedback_gain * filtered_error_velocity;

        if((Abs((int)predicted_error) >= STEPPER_MIN_DRIVE_ERROR) &&
           (((predicted_error > 0) && (control_output > 0.0f) &&
             (control_output < (float)STEPPER_MIN_DRIVE_POSITION)) ||
            ((predicted_error < 0) && (control_output < 0.0f) &&
             (control_output > -(float)STEPPER_MIN_DRIVE_POSITION))))
        {
            control_output = (predicted_error > 0) ?
                             (float)STEPPER_MIN_DRIVE_POSITION :
                             -(float)STEPPER_MIN_DRIVE_POSITION;
        }

        if(control_output > (float)STEPPER_UPWARD_BALANCE_MAX_POSITION)
        {
            control_output = (float)STEPPER_UPWARD_BALANCE_MAX_POSITION;
        }
        else if(control_output < -(float)STEPPER_DOWNWARD_BALANCE_MAX_POSITION)
        {
            control_output = -(float)STEPPER_DOWNWARD_BALANCE_MAX_POSITION;
        }

        target_position = STEPPER_ERROR_DIRECTION * (int32)control_output +
                          static_error_target_bias;
    }

    if((Abs((int)current_error) >= STEPPER_EDGE_ERROR_THRESHOLD) &&
       (velocity_magnitude < STEPPER_EDGE_STILL_VELOCITY))
    {
        target_position = (current_error > 0) ?
                          STEPPER_ERROR_DIRECTION * STEPPER_EDGE_TARGET_POSITION :
                          -STEPPER_ERROR_DIRECTION * STEPPER_EDGE_TARGET_POSITION;
    }

    /* X 轴补偿直线加减速；Y 轴仅按角速度比例参与弯道补偿。 */
    accel_feedforward = longitudinal_accel_to_stepper_offset(
                         longitudinal_accel_g,
                         STEPPER_LONGITUDINAL_ACCEL_DIRECTION,
                         STEPPER_LONGITUDINAL_ACCEL_GAIN,
                         STEPPER_LONGITUDINAL_ACCEL_MAX_POSITION);
    turn_rate = (gyro_z_dps >= 0.0f) ? gyro_z_dps : -gyro_z_dps;
    if(turn_rate <= STEPPER_TURN_GYRO_START_DPS)
    {
        turn_ratio = 0.0f;
    }
    else if(turn_rate >= STEPPER_TURN_GYRO_FULL_DPS)
    {
        turn_ratio = 1.0f;
    }
    else
    {
        turn_ratio = (turn_rate - STEPPER_TURN_GYRO_START_DPS) /
                     (STEPPER_TURN_GYRO_FULL_DPS - STEPPER_TURN_GYRO_START_DPS);
    }

    lateral_feedforward = longitudinal_accel_to_stepper_offset(
                           lateral_accel_g,
                           STEPPER_LATERAL_ACCEL_DIRECTION,
                           STEPPER_LATERAL_ACCEL_GAIN,
                           STEPPER_LATERAL_ACCEL_MAX_POSITION);
    accel_feedforward += (int32)(turn_ratio * (float)lateral_feedforward);

    /* 前馈目标限速，避免 IMU 和视觉帧不同步时一次跳变过大。 */
    if(accel_feedforward > accel_feedforward_position + STEPPER_ACCEL_FEEDFORWARD_STEP_PER_FRAME)
    {
        accel_feedforward_position += STEPPER_ACCEL_FEEDFORWARD_STEP_PER_FRAME;
    }
    else if(accel_feedforward < accel_feedforward_position - STEPPER_ACCEL_FEEDFORWARD_STEP_PER_FRAME)
    {
        accel_feedforward_position -= STEPPER_ACCEL_FEEDFORWARD_STEP_PER_FRAME;
    }
    else
    {
        accel_feedforward_position = accel_feedforward;
    }
    target_position += accel_feedforward_position;

    if(target_position > STEPPER_MAX_POSITION)
    {
        target_position = STEPPER_MAX_POSITION;
    }
    else if(target_position < STEPPER_MIN_POSITION)
    {
        target_position = STEPPER_MIN_POSITION;
    }

    position_error = target_position - step_get_position();

    // 小球基本静止但误差仍存在时，逐帧增加很小的摆杆偏置来克服静摩擦。
    // 不再要求 position_error 恰好为 0，避免整数取整后补偿偶发失效。
    if((Abs((int)current_error) >= STEPPER_MIN_DRIVE_ERROR) &&
       (velocity_magnitude < STEPPER_STATIC_NUDGE_VELOCITY))
    {
        correction_nudge = (current_error > 0) ?
                           STEPPER_ERROR_DIRECTION * STEPPER_STATIC_ERROR_NUDGE :
                           -STEPPER_ERROR_DIRECTION * STEPPER_STATIC_ERROR_NUDGE;

        if(((static_error_target_bias + correction_nudge) <= STEPPER_STATIC_BIAS_MAX) &&
           ((static_error_target_bias + correction_nudge) >= -STEPPER_STATIC_BIAS_MAX) &&
           ((target_position + correction_nudge) <= STEPPER_MAX_POSITION) &&
           ((target_position + correction_nudge) >= STEPPER_MIN_POSITION))
        {
            static_error_target_bias += correction_nudge;
            target_position += correction_nudge;
            position_error = target_position - step_get_position();
        }
    }

		if(position_error == 0 && vision_error != 0)
		{
				position_error = vision_error;
		}
		
		if(0 != position_error)
		{
        step_move(position_error, STEPPER_CTRL_PULSE_US);
		}
//				else if(position_error == 0 && vision_error != 0)
//    {
//        step_move(vision_error, STEPPER_CTRL_PULSE_US);
//    }
		else
		{
				step_stop();
		}
}
