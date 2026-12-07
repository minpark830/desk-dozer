/* Robot geometry and motion tuning. The app copies the start pose and LOCATION_TOLERANCE_CM, so keep them in sync. */
#ifndef ROBOT_CONSTANTS_H
#define ROBOT_CONSTANTS_H

// Start pose of the robot center in cm and rad
#define ROBOT_CENTROID_START_X 30.f
#define ROBOT_CENTROID_START_Y 32.f
#define ROBOT_START_HEADING    0.f

// Wheel geometry
#define WHEEL_DIAMETER_CM       6.5
#define WHEEL_RADIUS_CM         (WHEEL_DIAMETER_CM / 2.0)
#define WHEEL_CENTER_SPACING_CM 20.0
#define WHEEL_TOP_SPEED_CM_S    20   // approximate loaded speed at full PWM, cm/s

// Arrival tolerances and minimum wheel speed
#define LOCATION_TOLERANCE_CM     0.5
#define HEADING_TOLERANCE_RADS    0.1
#define SEEK_MIN_WHEEL_SPEED_CM_S 2.0

// Alignment, steering and seek controller limits. Verify minimum reliable speed on the robot.
#define ALIGN_ENTER_RAD          0.26
#define STEERING_DEADBAND_RAD    0.035   // 2 degrees
#define STEERING_MAX_OMEGA_RAD_S 0.08
#define STEERING_SPEED_FRACTION  0.35   // steering may change each wheel by at most this fraction of the forward speed
#define SEEK_Kp                  0.4
#define HEADING_KP               0.8
#define SEEK_MAX_SPEED_CM_S      4.0
#define SEEK_NAV_TOLERANCE_CM    1.0
// A waypoint aborts when it takes longer than SEEK_TIMEOUT_CS, or when the encoders count fewer than
// SEEK_STALL_MIN_TICKS (left and right magnitudes summed) in any SEEK_STALL_WINDOW_CS window.
#define SEEK_TIMEOUT_CS      4500U   // 45 s
#define SEEK_STALL_WINDOW_CS 150U    // 1.5 s
#define SEEK_STALL_MIN_TICKS 20U

// Push controller
#define PUSH_Kp                  0.5
#define PUSH_MAX_SPEED_CM_S      7.0
#define PUSH_MAX_TURN_SPEED_CM_S 3.0
#define PUSH_MIN_OMEGA_RAD_S     (2.0 * SEEK_MIN_WHEEL_SPEED_CM_S / WHEEL_CENTER_SPACING_CM)
#define PUSH_MAX_OMEGA_RAD_S     (2.0 * PUSH_MAX_TURN_SPEED_CM_S / WHEEL_CENTER_SPACING_CM)

// Push abort limits reuse the seek values.
// Timeout: push_to_target() drives straight no slower than seek_to_target() at the same distance
// (2.8 to 7 cm/s against 2.8 to 4 cm/s). Its slowest turn in place is 0.2 rad/s, so even a half turn
// takes under 16 s. The longest straight leg on the 120 x 100 cm table is about 156 cm, about 25 s at
// 7 cm/s including the slowdown near the target, so 45 s covers a turn plus a full table crossing.
// These are commanded speeds. The wheel PWM is open loop, so a load that slows the wheels uses up margin.
// Stall window: one wheel turn is 1220 counts over pi * 6.5 = 20.4 cm, about 60 counts per cm.
// The slowest push motion is the turn in place at PUSH_MIN_OMEGA_RAD_S = 0.2 rad/s, which is 2.0 cm/s
// per wheel, so 1.5 s gives about 2 * 2.0 * 1.5 * 60 = 360 counts. Straight pushing never commands less
// than 2.8 cm/s center speed (the 2.0 cm/s wheel floor plus steering headroom), so 1.5 s gives about
// 2 * 2.8 * 1.5 * 60 = 500 counts. Seeking is faster: at least 2.8 cm/s per wheel when turning in place
// and 2.8 cm/s center speed when driving.
// The 20 count threshold is under 6 percent of the slowest case, so it trips only when the wheels have nearly stopped.
#define PUSH_TIMEOUT_CS      SEEK_TIMEOUT_CS
#define PUSH_STALL_WINDOW_CS SEEK_STALL_WINDOW_CS
#define PUSH_STALL_MIN_TICKS SEEK_STALL_MIN_TICKS

#endif
