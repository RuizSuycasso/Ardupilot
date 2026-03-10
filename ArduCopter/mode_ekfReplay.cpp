#include "Copter.h"

enum ReplayState {
    REPLAY_IDLE,
    REPLAY_TAKEOFF,
    REPLAY_SEND_TARGET,
    REPLAY_FLYING,
    REPLAY_FINISHED
};

static ReplayState replay_state = REPLAY_IDLE;
static uint16_t replay_index = 0;

struct TargetPoint {
    float posN;
    float posE;
    float posD;
};

static const TargetPoint trajectory[] = {
    {1,0,-10}, {2,0,-10}, {3,0,-10}, {4,0,-10}, {5,0,-10},
    {6,0,-10}, {7,0,-10}, {8,0,-10}, {9,0,-10}, {10,0,-10},
    {11,0,-10}, {12,0,-10}, {13,0,-10}, {14,0,-10}, {15,0,-10},
    {16,0,-10}, {17,0,-10}, {18,0,-10}, {19,0,-10}, {20,0,-10}
};

static const uint16_t trajectory_size =
    sizeof(trajectory) / sizeof(TargetPoint);


bool ModeEKFReplay::init(bool ignore_checks)
{
    replay_index = 0;
    replay_state = REPLAY_TAKEOFF;

    // Cho phép motor spool khi mode auto
    copter.set_auto_armed(true);

    gcs().send_text(MAV_SEVERITY_INFO, "EKF Replay Start");

    // Reset position controller
    copter.pos_control->NE_init_controller_stopping_point();
    copter.pos_control->D_init_controller_stopping_point();

    // [SỬA LỖI 3] Gán target cất cánh ngay từ đầu (1 lần duy nhất)
    Vector3p target(0, 0, -2);
    copter.pos_control->input_pos_NED_m(target, 0, 0);

    return true;
}


bool ModeEKFReplay::reached_target(const Vector3p &target)
{
    Vector3p pos;

    if (!copter.ahrs.get_relative_position_NED_origin(pos)) {
        return false;
    }

    float dx = pos.x - target.x;
    float dy = pos.y - target.y;
    float dz = pos.z - target.z;

    float dist = sqrtf(dx*dx + dy*dy + dz*dz);

    return dist < 0.5f;
}


void ModeEKFReplay::run()
{
    if (!copter.motors->armed()) {
        return;
    }

    copter.motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    Vector3p target;

    switch (replay_state) {

    case REPLAY_TAKEOFF:
    {
        // [QUAN TRỌNG NHẤT] Mở khóa Land Detector để PosControl được phép tăng ga
        if (copter.ap.land_complete) {
            copter.set_land_complete(false);
        }

        target = Vector3p(0, 0, -2);
        
        // Gọi liên tục để cập nhật quỹ đạo bay lên
        copter.pos_control->input_pos_NED_m(target, 0, 0);

        if (reached_target(target)) {
            replay_state = REPLAY_SEND_TARGET;
            gcs().send_text(MAV_SEVERITY_INFO, "Takeoff complete");
        }
        break;
    }

    case REPLAY_SEND_TARGET:
    {
        if (replay_index >= trajectory_size) {
            replay_state = REPLAY_FINISHED;
            gcs().send_text(MAV_SEVERITY_INFO, "Replay finished");
            break;
        }

        replay_state = REPLAY_FLYING;
        gcs().send_text(MAV_SEVERITY_INFO, "Fly to wp %d", replay_index);
        break;
    }

    case REPLAY_FLYING:
    {
        const TargetPoint &p = trajectory[replay_index];
        target = Vector3p(p.posN, p.posE, p.posD);

        // Gọi liên tục để UAV bay theo quỹ đạo điểm mới
        copter.pos_control->input_pos_NED_m(target, 0, 0);

        if (reached_target(target)) {
            replay_index++;
            replay_state = REPLAY_SEND_TARGET; 
        }
        break;
    }

    case REPLAY_FINISHED:
    {
        // Giữ vị trí tại điểm cuối cùng
        const TargetPoint &p = trajectory[trajectory_size-1];
        target = Vector3p(p.posN, p.posE, p.posD);
        copter.pos_control->input_pos_NED_m(target, 0, 0);
        break;
    }

    default:
        break;
    }

    // --- CASCADE CONTROL ---
    copter.pos_control->NE_update_controller();
    copter.pos_control->D_update_controller();

    float target_roll_rad = radians(copter.pos_control->get_roll_cd() * 0.01f);
    float target_pitch_rad = radians(copter.pos_control->get_pitch_cd() * 0.01f);
    
    copter.attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_rad(
        target_roll_rad, 
        target_pitch_rad, 
        0.0f
    );

    copter.attitude_control->rate_controller_run();
}