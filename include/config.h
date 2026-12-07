/*
 * config.h - pins and tunable parameters
 *
 * Everything that depends on YOUR robot / maze lives here. Values marked
 * TUNE must be calibrated on the real hardware (see docs/maze-solver.md).
 */
#ifndef CONFIG_H
#define CONFIG_H

// ------------------------------------------------------------------ pins
// Motor driver (4-channel PWM)
#define ENABLE_PIN 16
#define IN1_PIN 2
#define IN2_PIN 14
#define IN3_PIN 12
#define IN4_PIN 13

// Ultrasonic sensors (HC-SR04) and turret servo
#define TRIG_PIN  15   // front sonar (mounted on the servo turret)
#define ECHO_PIN  5
#define SERVO_PIN 4
#define TRIG2_PIN 0    // rear sonar (fixed)
#define ECHO2_PIN 3    // WARNING: this is the RX pin -> Serial is NOT used in this firmware

// ---------------------------------------------------------- drive tuning
const int   MOTOR_SPEED        = 600;    // manual driving PWM (0..1023)
const int   AUTO_SPEED_FORWARD = 200;    // autonomous driving PWM
const int   AUTO_SPEED_TURN    = 180;    // autonomous turning PWM
const int   MAX_DIST_CM        = 200;    // sonar max range
const float CORRECTION_FACTOR  = 1.0f;   // extra raw-distance scale factor

// Reactive ("Stop & Look") mode thresholds
const float REACTIVE_FRONT_STOP_CM = 21.0f;
const float REACTIVE_SIDE_BLOCK_CM = 15.0f;

// ---------------------------------------------------------- maze solver
// Grid of the physical maze. Cells are assumed square.
#define MAZE_COLS 4                      // TUNE: number of cells along X
#define MAZE_ROWS 4                      // TUNE: number of cells along Y
const float CELL_CM = 30.0f;             // TUNE: cell pitch (wall centre to wall centre)

// Start pose: cell (x, y), heading 0=North 1=East 2=South 3=West.
// x grows to the East, y grows to the North (so the maze is read like a map).
#define MAZE_START_X       0
#define MAZE_START_Y       0
#define MAZE_START_HEADING 0

// Exit: an opening in the OUTER wall. Leave unknown to let the robot find it.
#define MAZE_EXIT_KNOWN    false
#define MAZE_EXIT_X        3             // used only when MAZE_EXIT_KNOWN is true
#define MAZE_EXIT_Y        3
#define MAZE_EXIT_DIR      0             // side of that cell that opens outside

// true : search -> refine -> return to start -> fastest speed run
// false: search, then simply drive out as soon as the exit is reached
#define MAZE_FULL_RUN      true

// Wall detection (robot centred in a cell, sonar at 0/90/180 degrees)
const float WALL_DETECT_CM = CELL_CM * 0.75f;   // reading below this = wall
const float FRONT_WALL_TARGET_CM = 12.0f;       // TUNE: sonar reading when centred with a wall ahead
const float ALIGN_TOLERANCE_CM = 1.5f;          // do not nudge for smaller errors
const int   ALIGN_MAX_NUDGE_MS = 400;           // safety cap for one alignment nudge

// Open-loop motion model (no encoders!). TUNE all of these with the
// calibration buttons of the web UI until one command moves exactly one cell
// / turns exactly 90 / 180 degrees on your floor and battery level.
const int TIME_CELL_MS     = 1000;       // drive time for one cell at AUTO_SPEED_FORWARD
const int TIME_TURN_90_MS  = 300;        // turn time for 90 degrees at AUTO_SPEED_TURN
const int TIME_TURN_180_MS = 600;        // turn time for 180 degrees
const int SETTLE_MS        = 120;        // pause after each motion so the chassis stops rocking
const int SERVO_SETTLE_MS  = 300;        // time for the turret to reach a new angle

// ------------------------------------------------------------ AI / MQTT
const unsigned long COMMAND_TIMEOUT = 15000;   // ms to wait for an AI command

#endif  // CONFIG_H
