/**
 * @file rt_rc_interface.h
 *
 */
#ifndef _RT_RC_INTERFACE
#define _RT_RC_INTERFACE
#include <chrono>
#include "RLControllerSelection.h"

// Captured with the same lock/snapshot as the RC velocity used by the controller.
struct rc_input_diagnostics {
    bool joystick_valid = false;
    int lx = 0, ly = 0, rx = 0, rb = 0, rt = 0;
    uint64_t event_sequence = 0;
    double event_age_ms = -1.;
    int last_gait = -1, confirmations = 0;
    uint64_t auto_selection_sequence = 0;
    double nav_received_s = -1., nav_vx = 0., nav_wz = 0., cooldown_ms = 0.;
    int navigation_state = 0; // NavigationCommand::State
};

class rc_control_settings {
  public:
    double     mode;
    double     p_des[2]; // (x, y) -1 ~ 1
    double     height_variation; // -1 ~ 1
    double     v_des[3]; // -1 ~ 1 * (scale 0.5 ~ 1.5)
    double     rpy_des[3]; // -1 ~ 1
    double     omega_des[3]; // -1 ~ 1
    double     variable[3];
    double     step_height;
    uint64_t rl_selection_sequence = 0;
    rc_input_diagnostics input_diagnostics;
};

// Thread-safe navigation input; only accepted after RB arms RL navigation.
void set_cmd_vel_command(double vx, double wz);

enum class NavigationGaitResult {
    Invalid, NotInRL, NavigationInactive, AlreadyRequested, PrintOnly, Requested,
    Confirming, CoolingDown, Switching
};
struct NavigationGaitDiagnostics {
    int confirmations = 0;
    double cooldown_remaining = 0.;
    bool switching = false;
};
// Thread-safe, uses the same navigation ownership and RC lock as velocity input.
// gait: 0=flat, 1/2=stairs. Does not arm navigation or enter RL from stand/OFF.
NavigationGaitResult set_navigation_gait_command(
    int gait, NavigationGaitDiagnostics* diagnostics = nullptr);
// Called by the FSM on phase changes. Only actual blend completion starts cooldown.
void update_navigation_handover(bool switching, bool completed = false);
NavigationGaitDiagnostics get_navigation_gait_diagnostics();


namespace RC_mode{
  constexpr int OFF = 0;
  constexpr int QP_STAND = 3;
  constexpr int BACKFLIP_PRE = 4;
  constexpr int BACKFLIP = 5;
  constexpr int VISION = 6;
  constexpr int LOCOMOTION = 11;
  constexpr int RECOVERY_STAND = 12;
  constexpr int RL_STAIRS = 53;
  constexpr int RL_JOINT_PD = RL_STAIRS;
  constexpr int RL_FLAT = 54;
  constexpr double kStairsMaxForwardSpeed = 0.6; // m/s, symmetric forward/reverse
  inline double forwardSpeedLimit(double mode) {
    return mode == RL_STAIRS ? kStairsMaxForwardSpeed : 1.0;
  }
  inline bool isRL(double mode) { return mode == RL_STAIRS || mode == RL_FLAT; }

  // Experiment Mode
  constexpr int TWO_LEG_STANCE_PRE = 20;
  constexpr int TWO_LEG_STANCE = 21;
};

void sbus_packet_complete();


//rlh 2023.6.10
void js_complete(int port);
int init_js();
void auto_speed();

void keyboard_ing();


void get_rc_control_settings(void* settings);
// Same OFF request as the remote; normal operator mode selection can recover.
void request_rc_off();
//void get_rc_channels(void* settings);

void* v_memcpy(void* dest, volatile void* src, size_t n);

float deadband(float command, float deadbandRegion, float minVal, float maxVal);

#endif
