#include "Copter.h"

#if MODE_LOITERSLOW_ENABLED

/*
 * Init and run calls for loiter slow flight mode
 * This mode is the same as loiter mode but with reduced speed
 */

// loiter_slow_init - initialise loiter slow controller
bool ModeLoiterSlow::init(bool ignore_checks)
{
    if (!copter.failsafe.radio) {
        float target_roll, target_pitch;
        // apply SIMPLE mode transform to pilot inputs
        update_simple_mode();

        // convert pilot input to lean angles
        get_pilot_desired_lean_angles(target_roll, target_pitch, loiter_nav->get_angle_max_cd(), attitude_control->get_althold_lean_angle_max_cd());

        // process pilot's roll and pitch input
        loiter_nav->set_pilot_desired_acceleration(target_roll, target_pitch);
    } else {
        // clear out pilot desired acceleration in case radio failsafe event occurs and we do not switch to RTL for some reason
        loiter_nav->clear_pilot_desired_acceleration();
    }
    loiter_nav->init_target();

    // initialise the vertical position controller
    if (!pos_control->is_active_z()) {
        pos_control->init_z_controller();
    }

    // set vertical speed and acceleration limits - reduced speeds for loiter slow
    float slow_pilot_speed_dn = get_pilot_speed_dn() * 0.5f;  // 50% of normal speed
    float slow_pilot_speed_up = g.pilot_speed_up * 0.5f;      // 50% of normal speed
    float slow_pilot_accel_z = g.pilot_accel_z * 0.5f;        // 50% of normal acceleration
    
    pos_control->set_max_speed_accel_z(-slow_pilot_speed_dn, slow_pilot_speed_up, slow_pilot_accel_z);
    pos_control->set_correction_speed_accel_z(-slow_pilot_speed_dn, slow_pilot_speed_up, slow_pilot_accel_z);

    // set horizontal velocity limit from parameter (default 1 m/s = 100 cm/s)
    // clamp parameter to valid range: 0.1 to 5 m/s
    const float loitslow_spd_clamped = constrain_float(g2.spd_pilgrim, 0.1f, 5.0f);
    const float loitslow_acc_clamped = constrain_float(g2.acc_pilgrim, 0.1f, 10.0f);
    const float loiterslow_speed_cms = loitslow_spd_clamped * 100.0f;     // convert m/s to cm/s
    const float loiterslow_accel_cmss = loitslow_acc_clamped * 100.0f;    // convert m/s/s to cm/s/s
    pos_control->set_max_speed_accel_xy(loiterslow_speed_cms, loiterslow_accel_cmss);

    return true;
}

// loiter_slow_run - runs the loiter slow controller
// should be called at 100hz or more
void ModeLoiterSlow::run()
{
    float target_roll, target_pitch;
    float target_yaw_rate = 0.0f;
    float target_climb_rate = 0.0f;

    // set vertical speed and acceleration limits - reduced speeds for loiter slow
    float slow_pilot_speed_dn = get_pilot_speed_dn() * 0.5f;  // 50% of normal speed
    float slow_pilot_speed_up = g.pilot_speed_up * 0.5f;      // 50% of normal speed
    float slow_pilot_accel_z = g.pilot_accel_z * 0.5f;        // 50% of normal acceleration
    
    pos_control->set_max_speed_accel_z(-slow_pilot_speed_dn, slow_pilot_speed_up, slow_pilot_accel_z);

    // set horizontal velocity limit from parameter (default 1 m/s = 100 cm/s)
    // clamp parameter to valid range: 0.1 to 5 m/s
    const float loitslow_spd_clamped = constrain_float(g2.spd_pilgrim, 0.1f, 5.0f);
    const float loitslow_acc_clamped = constrain_float(g2.acc_pilgrim, 0.1f, 10.0f);
    const float loiterslow_speed_cms = loitslow_spd_clamped * 100.0f;     // convert m/s to cm/s
    const float loiterslow_accel_cmss = loitslow_acc_clamped * 100.0f;    // convert m/s/s to cm/s/s
    pos_control->set_max_speed_accel_xy(loiterslow_speed_cms, loiterslow_accel_cmss);

    // process pilot inputs unless we are in radio failsafe
    if (!copter.failsafe.radio) {
        // apply SIMPLE mode transform to pilot inputs
        update_simple_mode();

        // scale angle based on desired speed: 0.1 m/s = 2%, 5.0 m/s = 100%
        float angle_reduction_ratio = loitslow_spd_clamped / 5.0f;  // 0.02 to 1.0 ratio
        float reduced_angle_max = loiter_nav->get_angle_max_cd() * angle_reduction_ratio;
        
        // convert pilot input to lean angles - scaled by speed parameter
        get_pilot_desired_lean_angles(target_roll, target_pitch, reduced_angle_max, attitude_control->get_althold_lean_angle_max_cd());

        // process pilot's roll and pitch input
        loiter_nav->set_pilot_desired_acceleration(target_roll, target_pitch);

        // get pilot's desired yaw rate
        target_yaw_rate = get_pilot_desired_yaw_rate();

        // get pilot desired climb rate - reduced climb rate for slower response
        target_climb_rate = get_pilot_desired_climb_rate(channel_throttle->get_control_in());
        target_climb_rate = target_climb_rate * 0.5f;  // 50% of normal climb rate
        target_climb_rate = constrain_float(target_climb_rate, -slow_pilot_speed_dn, slow_pilot_speed_up);
    } else {
        // clear out pilot desired acceleration in case radio failsafe event occurs and we do not switch to RTL for some reason
        loiter_nav->clear_pilot_desired_acceleration();
    }

    // relax loiter target if we might be landed
    if (copter.ap.land_complete_maybe) {
        loiter_nav->soften_for_landing();
    }

    // Loiter State Machine Determination
    AltHoldModeState loiter_state = get_alt_hold_state(target_climb_rate);

    // Loiter State Machine
    switch (loiter_state) {

    case AltHoldModeState::MotorStopped:
        attitude_control->reset_rate_controller_I_terms();
        attitude_control->reset_yaw_target_and_rate();
        pos_control->relax_z_controller(0.0f);   // forces throttle output to decay to zero
        loiter_nav->init_target();
        attitude_control->input_thrust_vector_rate_heading(loiter_nav->get_thrust_vector(), target_yaw_rate, false);
        break;

    case AltHoldModeState::Landed_Ground_Idle:
        attitude_control->reset_yaw_target_and_rate();
        FALLTHROUGH;

    case AltHoldModeState::Landed_Pre_Takeoff:
        attitude_control->reset_rate_controller_I_terms_smoothly();
        loiter_nav->init_target();
        attitude_control->input_thrust_vector_rate_heading(loiter_nav->get_thrust_vector(), target_yaw_rate, false);
        pos_control->relax_z_controller(0.0f);   // forces throttle output to decay to zero
        break;

    case AltHoldModeState::Takeoff:
        // initiate take-off
        if (!takeoff.running()) {
            takeoff.start(constrain_float(g.pilot_takeoff_alt,0.0f,1000.0f));
        }

        // get avoidance adjusted climb rate
        target_climb_rate = get_avoidance_adjusted_climbrate(target_climb_rate);

        // set position controller targets adjusted for pilot input
        takeoff.do_pilot_takeoff(target_climb_rate);

        // run loiter controller
        loiter_nav->update();

        // call attitude controller
        attitude_control->input_thrust_vector_rate_heading(loiter_nav->get_thrust_vector(), target_yaw_rate, false);
        break;

    case AltHoldModeState::Flying:
        // set motors to full range
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

        // run loiter controller
        loiter_nav->update();

        // call attitude controller
        attitude_control->input_thrust_vector_rate_heading(loiter_nav->get_thrust_vector(), target_yaw_rate, false);

        // get avoidance adjusted climb rate
        target_climb_rate = get_avoidance_adjusted_climbrate(target_climb_rate);

#if AP_RANGEFINDER_ENABLED
        // update the vertical offset based on the surface measurement
        copter.surface_tracking.update_surface_offset();
#endif

        // Send the commanded climb rate to the position controller
        pos_control->set_pos_target_z_from_climb_rate_cm(target_climb_rate);
        break;
    }

    // run the vertical position controller and set output throttle
    pos_control->update_z_controller();
}

uint32_t ModeLoiterSlow::wp_distance() const
{
    return loiter_nav->get_distance_to_target();
}

int32_t ModeLoiterSlow::wp_bearing() const
{
    return loiter_nav->get_bearing_to_target();
}

#endif
