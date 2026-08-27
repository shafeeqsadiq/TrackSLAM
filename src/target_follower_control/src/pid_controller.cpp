#include "target_follower_control/pid_controller.hpp"

// Header-only structure implemented in pid_controller.hpp;
// This translation unit provides compile verification for the header.
namespace target_follower_control
{
  // Explicit instantiation check
  static void __dummy_instantiation() {
    PIDController pid;
    pid.calculate(0.0, 0.02);
  }
}
