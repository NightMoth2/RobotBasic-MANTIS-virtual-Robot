/* 
Robot Car Ver.20.1 (2027-01-02)
1) Added BangBang custom motor programm
2) FSM changes: NN_UPD_ESTIMATION_FOR_MPSEL moved after NN_UPD_INPUT_DATA_ACTUAL_MWT:  
   - now logged NN prediction for actual motor working time. not for selected (learning curves will be correct)
   - estimation for "Moving forward" command with actual motor working time also will be logged.
   Problem, not sure which way is better: 
   - Before (Ver. 20) this change, NN prediction was based on proposed motor working time, but NN training was based on actual motor working time.
   - Now (Ver. 20.1) NN prediction and training both based on actual motor working time, but estimation of motor program selector is not logged.
   - NN trained using actual motor working time as input, the same as before 

Robot Car Ver.20 (2026-12-02)
Main update: trying to predict one binary target "Escaped" (did the robot escape an obstacle or not)
instead of trying to predict the next sensor readings
1) KB_RBrain.h ver. 5 used;
2) Only one target to predict: "Escaped" (Yes/No);
3) Labels RBS_LBL_CLE_EST and _RES (Class "Escaped") added to comm protocol;
4) transmitNnPredictions() updated;
5) Functions to define custom logic for encoding/decoding/evaluating features and targets
  - double udef_calcEncodedMotorSpeed(byte motor_idx, int motor_speed)
  - double udef_calcEncodedMotorsWorkingTime(byte mwt_idx, int mwt_val)
  - void udef_encMotProg(byte src_arr, byte tgt_arr, byte mps)
  - void udef_encSensors(byte src_arr, byte tgt_arr)
  - void udef_encTargets(byte src_arr, byte tgt_arr)
  - void udef_decOutputs(byte tgt_arr, byte tgt_col)
  - double udef_evalPredictions()
  - double udef_evalSensors(byte src_arr)
6) function to define custom motor program
  - void udef_generateCustomMotorProgram()
7) Corresponding FSM states updated
8) void transmitResultClass() added
9) rbt_maneuver() for the virtual robot waits for the motor program to finish
10) Added FSM states SELECT_MOTPROG_RANDOM, SELECT_MOTPROG_CUSTOM
13) Save to EEPROM checks data before saving
14) Three context neurons


Robot Car Ver. 19 (2026-07-12)
1) FSM state update/rename
2) Transmit to LOG predictions for MPSEL, not predictions stored in output layer after learning process)
3) Transmit context neuron values to the log.

Robot Car Ver. 18 (2026-07-10)
1) FSM state update/rename
2) Logic bug fix: INIT_MOVE_FW updates X[] with "Move Forward" motor program

Robot Car Ver. 17 (2026-07-05)
1) FSM state added: PROPOSE_NOTPROG_BRUTE

Robot Car Ver. 16 (2026-06-25)
1) Obstacle-free timer readings are not predicted by the NN.
2) Obstacle-free timer result readings are NN input data (the actual motor working time for the "Move Forward" motor program).
3) IR bumper sensor data changed to a bitmap again
4) NN layers, "S" table and scoring changed accordingly

Robot Car Ver. 15.2 (2026-06-21)
1) Bumper sensors: 
 - binary instead of bitmap: only 0 and 1 (0 - clear, 1 - any of bumpers activated) - updates in rbt_fullScan() and in table S
 - predictions: double instead of int (sigmoid between 0 and 1)
3) NN training speed changed to 0.01 (to reduce overfitting; in some cases, time predictions were negative).

Robot Car Ver. 15 (2026-06-20)
1) Move forward is the continuation of evade maneuver

Robot Car Ver. 14 (2026-05-28)
1) Connected to virtual robot's body in RobotBasic environment via "RBSerial_02.h" serial communication protocol
2) FSM changes: FULL_SCAN state after RESTING state
3) re-evaluation of sensors "weights" to calculate outcome rating:
   Target:
   - any sensor's readings, but obstacle free timer readings > 1000mS (robot moved at least one sec before next obstacle)
   OR
   - free bumpers and free forward direction 
4) FSM changes: the "Move Forward" motor program is saved as NN input data only if it is the second
   "Move Forward" initialization in a row (FSM state INIT_MOVE_FW).
   During the first "Move Forward" initialization, the previous "Evade Maneuver" motor program is saved as NN input data
   (to retain information about the "Evade Maneuver" program that allowed the robot to evade the last obstacle and move forward).
   Corresponding changes are in "INIT_MOVE_FW", "RESTING", "STOP_OBST" FSM states. bool rbt_is_moving_forward added.
5) "obstacle-free" timer is off during evade maneuver. During evade maneuver "obstacle-free" time is zero.
6) Related to (5): FULL_SCAN FSM state output "guards" updated (rbt_just_powered_on flag checked instead of obstacle free timer)
7) SAVE_INIT_COND output guards check the bumper and forward sensor instead of the outcome rating (function bool rbt_isFwPathFree()).

Robot Car Ver. 13 (2026-04-29) with Neural Network for Arduino Nano
Features:
 - Finite state machine implementation;
 - Class NN - Neural network for Arduino;
 - Neural Network, can be saved to EEPROM and loaded from EEPROM on power-on;
 - "Context"/"Memory" neurons (a kind of recurrent neural network implementation);
 - Class RBrain - "Interface" between robot sensors, motor drivers and Neural Network;
 - RBrain v4 manages arbitrary numbers and types of sensors, motor program parameters, motor program steps, and context neurons;
 - Class Timer_R - timer to measure obstacle-free run time robot moves between obstacles;
 - display_freeram() function to check Arduino RAM usage;

========================================================================

Robot:
 - Two DC motors chassis;
 - Ultrasonic sonar mounted on servo - scans distance in three sectors (Forward, Left and Right);
 - Array of four IR bumper sensors 
 - Timer to measure how long robot moves forward before encounters an obstacle (obstacle-free time)

Soft:
 - 

Simplified Algorithm:
  Repeat{
    Move forward; 
    If(Obstacle){
      Repeat until forward path is free{
        Collect sensors readings (initial);
        Generate list of motor programs (random and/or by other method);
        Use NN to predict best motor program to evade the obstacle;
        Try to evade the obstacle using the proposed motor program;
        Collect sensors readings (result) after evasion attempt;
        Train the NN (inputs: initial sensor readings and motor program; targets: resulting sensor readings);
      }
    }
  } 

Refs:
[1] J. Tani, “Model-based learning for mobile robot navigation from the dynamical systems perspective,” 
    IEEE Trans. Syst., Man, Cybern. B, vol. 26, no. 3, pp. 421–436, Jun. 1996, doi: 10.1109/3477.499793.
[2] D. Janglová, “Neural Networks in Mobile Robot Motion,” International Journal of Advanced Robotic Systems, 
    vol. 1, no. 1, p. 2, Mar. 2004, doi: 10.5772/5615.
[3] J. L. Elman, “Finding Structure in Time,” Cognitive Science, vol. 14, no. 2, pp. 179–211, Mar. 1990, doi: 10.1207/s15516709cog1402_1.
    Accessed: April 03, 2026. [Online].
    Available: https://onlinelibrary.wiley.com/doi/10.1207/s15516709cog1402_1
[4] Arduino Docs, “PROGMEM,” Arduino Docs. Accessed: Apr. 20, 2026. [Online]. 
    Available: https://docs.arduino.cc/language-reference/en/variables/utilities/PROGMEM/#the-f-macro     
[5] H. Talk, “Save SRAM with the F() macro,” Tech Explorations. Accessed: Apr. 20, 2026. [Online]. 
    Available: https://techexplorations.com/guides/arduino/programming/f-macro/     
[6] M. Girish, “What are the traditional ways to optimize program memory usage?,” Arduino Stack Exchange. Accessed: Apr. 20, 2026. [Online]. 
    Available: https://arduino.stackexchange.com/questions/76619/what-are-the-traditional-ways-to-optimize-program-memory-usage     
[7] Arduino, J. Bagur, and T. Chung, “Arduino Memory Guide,” Arduino Docs. Accessed: Apr. 20, 2026. [Online]. 
    Available: https://docs.arduino.cc/learn/programming/memory-guide/
[8] Arduino Learning, “State Machines in Arduino Projects Explained (With Examples),” Arduino Learning. Accessed: Apr. 20, 2026. [Online]. 
    Available: https://www.arduinolearning.com/learning/state-machines-in-arduino-projects-explained-with-examples.php
[9] K.-S. (KC) Chang and D. Zhu, “Finite State Machine (FSM) Concept and Implementation,” Standford University. Accessed: Apr. 20, 2026. [Online]. 
    Available: https://web.stanford.edu/class/cs123/
[10] C. Terman, “Finite State Machines,” Computation Structures. Accessed: Apr. 20, 2026. [Online]. 
     Available: https://computationstructures.org/lectures/fsm/fsm.html
[11] Arduino, “A guide to EEPROM,” Arduino Docs. Accessed: Apr. 24, 2026. [Online]. 
     Available: https://docs.arduino.cc/learn/programming/eeprom-guide/
[12] A. Haber, “Clear and Detailed Explanation of Kinematics, Equations, and Geometry of Motion of Differential Wheeled Robot 
     (Differential Drive Robot),” Aleksandar Haber. Accessed: May 24, 2026. [Online]. Available: 
     https://aleksandarhaber.com/clear-and-detailed-explanation-of-kinematics-equations-and-geometry-of-motion-of-differential-wheeled-robot-differential-drive-robot/
*/

#include <EEPROM.h>           // To save NN
#include "Mantis_NN.h"          // !!! Set NN params here
#include "KB_RBrain.h"        // !!! Set NN and robot interface parameters here.
#include "KB_Timer_R.h"       // timer with pause
#include "RBSerial_02.h"      // Serial protocol

// --------------------
// Define working modes
// --------------------
#define VIRTUAL_ROBOT         // Real or virtual robot
// --------------------
#define RBT_NN_MOTPROG           // Select a motor program using the NN
//#define RBT_RND_MOTPROG          // Select a random motor program
//#define RBT_CUST_MOTPROG         // Select a custom motor program
//#define RBT_BRUTE_MOTPROG         // Select a motor program by brute force (check all combinations)
// --------------------
#define RBT_TRAIN_NN          // Train NN
// --------------------
#define MIN_REPORT_MODE       // write only minimal info Serial
//#define REPORT_MODE           // write more info to Serial for debugging purposes
// --------------------
#define USE_RESTING           // allows robot to rest periodically (in order to cool down power supply module)
//#define RND_AFTER_REST      // Robot to turn in random directions on waking-up after resting
// --------------------
#define SAVE_NN_TO_EEPROM     // save NN and related data to EEPROM
#define LOAD_NN_FROM_EEPROM   // load NN and related data from EEPROM at power up
#define NOT_LOAD_CONTEXT_NEURONES // Do not load context neurons from EEPROM

// Copilot comment: This sketch is configured for the virtual RobotBasic simulator; the real-robot branches below are not active with VIRTUAL_ROBOT defined.
// Copilot comment: The NN estimates a binary escape outcome, while the FSM selects motor programs, sends them over the serial ARQ protocol, then records and trains on the result.

// [VIRTUAL ROBOT]
// SERIAL PROTOCOL - Specifications for messages to be sent/received
#define RBS_LBL_LMS  'A'          // Label for Left motor speed
#define RBS_LBL_RMS  'B'          // Label for Right motor speed
#define RBS_LBL_MWT  'C'          // Label for Motor working time
#define RBS_LBL_IRB  'D'          // Label for Infrared Bumpers
#define RBS_LBL_USF  'E'          // Label for Ultrasonic sensor forward sector
#define RBS_LBL_USL  'F'          // Label for Ultrasonic sensor left sector
#define RBS_LBL_USR  'G'          // Label for Ultrasonic sensor right sector
#define RBS_LBL_OFT  'H'          // Label for obstacle-free time
#define RBS_LBL_ALS  'I'          // Label for "all sensors"
#define RBS_LBL_RBT  'J'          // Label for "robot"
#define RBS_LBL_MSG  'K'          // Label "message"
#define RBS_LBL_OBS  'L'          // Label for obstacles counter
#define RBS_LBL_NNL  'M'          // Label for nn learnings counter
#define RBS_LBL_LOG  'N'          // Label for commands related to logging
#define RBS_LBL_CN1  'O'          // Label for context neuron 1.
#define RBS_LBL_CN2  'P'          // Label for context neuron 2.
#define RBS_LBL_CLE_EST  'Q'      // Label for Class "Escaped" estimation
#define RBS_LBL_CLE_RES  'R'      // Label for Class "Escaped" result
#define RBS_LBL_CN3  'S'          // Label for context neuron 3.

#define RBS_ARG_EXE  'A'          // Argument for virtual robot command - execute motor program
#define RBS_ARG_FWD  'B'          // Argument for virtual robot command - go forward
#define RBS_ARG_STP  'C'          // Argument for virtual robot command - stop
#define RBS_ARG_RGO  'D'          // Argument for virtual robot command - robot GO!
#define RBS_ARG_INI_S 'E'         // Argument for logging command: save initial sensor data to the log table
#define RBS_ARG_INI_M 'F'         // Argument for logging command: save the initial motor program to the log table
#define RBS_ARG_LST_M 'G'         // Argument for logging command: save the last/previous motor program to the log table
#define RBS_ARG_RES_S 'H'         // Argument for Logging command: save result sensors data to log table
#define RBS_ARG_FWD_M 'I'         // Argument for Logging command: save "Move forward" motor program to log table
#define RBS_ARG_MWT_U 'J'         // Argument for Logging command: Update motor working time in log table
#define RBS_ARG_NXT 'K'           // Argument for Logging command: start next row in log table

// --------------
// Neural network
// -------------- 
// Input, 10 items:
// - IR bumper sensors array (4 sensors). Bitmap value (0...15)
// - Ultrasonic sensor, forward sector distance, cm
// - Ultrasonic sensor, left sector distance, cm
// - Ultrasonic sensor, right sector distance, cm
// - Left motor speed, PWM (-250...250)
// - Right motor speed, PWM (-250...250)
// - Motors worktime, mS
// - Context neuron #1 activation
// - Context neuron #2 activation
// - Context neuron #3 activation
// Output, 1 item:
// - "Escaped" - binary class

const byte rbt_nn_layers_cnt = 3;                   // number of NN layers 
const byte rbt_nn_input_layer_nodes_cnt = 10;        // number of nodes in input layer
const byte rbt_nn_hidden_layer1_nodes_cnt = 11;      // number of nodes in hidden layer
//const byte rbt_nn_hidden_layer2_nodes_cnt = 6;      // number of nodes in hidden layer
const byte rbt_nn_output_layer_nodes_cnt = 1;       // number of nodes in output layer

// -------
// Sensors
// -------
const byte rbt_sensors_cnt = 4;         // number of sensors inputs: 3 for sonar (F, L and R), 1 for bitmap array of IR bumpers
const byte s_row_irb = 0;         // row idx in table S[][] for IR bumper sensor data (in table S[][], not in NN's in/out data arrays)
const byte s_row_usf = 1;         // row idx in table S[][] for US forward distance readings (in table S[][], not in NN's in/out data arrays)
const byte s_row_usl = 2;         // row idx in table S[][] for US left distance readings (in table S[][], not in NN's in/out data arrays)
const byte s_row_usr = 3;         // row idx in table S[][] for US right distance readings (in table S[][], not in NN's in/out data arrays)

// Table S[][]:
// Sensors data and metadata
// Columns descriptions:
// [][0] indexes of sensors in NN's i/o arrays
// [][1] min values detectable by sensor (inclusive);
// [][2] max values detectable by sensor (inclusive);
// [][3] holds lower bounds of acceptable range (inclusive);
// [][4] holds upper bounds of acceptable range (inclusive);
// [][5] holds "importance score" of "weight" of a sensor - this value will be added to outcome score if the readings of this sensor is in acceptable range;
// [][6] actual sensors readings;
// [][7] Temporary/virtual sensor readings.
// +------------------------------------------------------------------------------------------------+
// | NN I/O | min val | max val | lower bound | upper bound | weight | actual val | temp/virt val | 
// +------------------------------------------------------------------------------------------------+
double S[rbt_sensors_cnt][BRN_S_COL_CNT] = 
/*row 0*/{{0,   0.0,       15.0,  -10000.0,       0.4,    50.0,   0.0,    0.0},      // IR bumpers array - encoded binary value (one bit for each of four sensors, DEC 0...15)
/*row 1*/ {1,   0.0,       40.0,      15.0,   10000.0,    50.0,   0.0,    0.0},      // ultrasonic sensor - readings in forward direction, cm
/*row 2*/ {2,   0.0,       40.0,      15.0,   10000.0,     0.0,   0.0,    0.0},      // ultrasonic sensor - readings in left direction, cm
/*row 3*/ {3,   0.0,       40.0,      15.0,   10000.0,     0.0,   0.0,    0.0}};     // ultrasonic sensor - readings in right direction, cm 

// Score thresholds
const double rbt_eval_score_thr_min = 100;   // !!! Outcome threshold for accepting a generated motor program as a candidate (see sensor weights in Table S).
const double rbt_eval_score_thr_max = 100;   // !!! Outcome threshold for accepting a motor program (see sensor weights in Table S).

// ---------------------------------
// Motor program generator/selector
// ---------------------------------
const byte rbt_mpparam_cnt = 3;     // Number of motor program parameters (left and right motor speeds, and motor working time)
const byte rbt_mpsteps_cnt = 1;     // Number of motor program steps
const int rbt_mpgenatt_cnt = 432;   // Number of motor program generation attempts (total combinations = (BRN_MPP_INTERVALS_CNT + 1)^rbt_mpparam_cnt)
// Copilot comment: With five intervals there are six points per parameter, so three parameters produce 6^3 = 216 combinations; this configured attempt count is 432.
const byte m_row_lms = 0;           // idx of left motor speed parameter in tables M[][], MPGEN[][], MPSEl[][](!! not in NN's in/out data arrays)
const byte m_row_rms = 1;           // idx of right motor speed parameter in tables M[][], MPGEN[][], MPSEl[][](!! not in NN's in/out data arrays)
const byte m_row_mwt = 2;           // idx of motor working time parameter in tables M[][], MPGEN[][], MPSEl[][](!! not in NN's in/out data arrays)

// Table M[][] - motor program metadata
// columns description:
// [][0] indexes of motor program parameters in NN i/o arrays
// [][1] min value of a parameter to be generated
// [][2] max value of a parameter to be generated
// +----------------------------+
// | NN I/O | min val | max val |
// +----------------------------+
int M[rbt_mpparam_cnt][BRN_M_COL_CNT] = 
/*row 0*/ {{4, -250,  250},           // Left motor program
/*row 1*/  {5, -250,  250},           // Right motor program
/*row 2*/  {6,  100, 1000}};          // Motor working-time program (1000 ms is enough for 0-360 degree turns on this robot; see kinematics calculations [12])
// SIMULATION RESULTS:
// 1) To make half circle with minimal diameter:
//    - one motor's PWM = 250, another motor's PWM = 0, MWT = 1000mS


// ----------------
// Context neurons
// ----------------
const byte rbt_c_cnt = 3;       // Number of context neurons.
const double c_init_val = 0.5;  // Initial value for each context neuron

// Table C[][] context neurons metadata:
// [][0] idx of context neurons in NN i/o channels
// [][1] Index of the NN layer containing the context neuron.
// [][2] Index of the context neuron within that layer.
// +------------------------+
// | NN I/O | NN L# | NN N# |
// +------------------------+                
byte C[rbt_c_cnt][BRN_C_COL_CNT] = 
/*row 0*/ {{7, 1, 0},           // context neuron #0 indexes
/*row 1*/  {8, 1, 1},           // context neuron #1 indexes
           {9, 1, 2}};          // context neuron #2 indexes

// ---------------------------------------------
// Variables and timers to control state machine
// and robot behavior
// ---------------------------------------------

const unsigned long rbt_max_working_time = 15000;   // mS, max motors working time before pause (in order to cool-down motors and power supply)
const int rbt_rest_time = 4000;                     // mS, robot resting time (in order to cool-down motors and power supply)
const int rbt_idle_time = 1000;                     // mS, robot startup idle time
const byte rbt_trainings_per_event = 1;             // Number of NN training runs per event.

//bool rbt_candidate_mpg_found = false;               // Flag indicating whether the generator/selector found a candidate motor program.
double rbt_actual_mwt = 0;                          // mS, to store actual motors working time (before robot finds an obstacle)
double eval_score = 0;                          // stores rating score for sensors readings
byte rbt_motprogstep_idx = 0;                       // Stores the current motor program step.
bool rbt_motprog_accomplished = false;              // Indicates whether the robot completed all motor program steps.
bool rbt_is_moving_forward = false;                 // Indicates whether the robot is currently running the "Move Forward" motor program.
//bool rbt_just_powered_on = true;                  // Indicates whether this is the first FSM cycle.

unsigned long tmr_wt = 0;     // Timer for robot work/rest periods; tracks working time between rests.

#ifdef VIRTUAL_ROBOT
  // Virtual timer used
#else
  Timer_R tmr_oft;        // Timer with pause to measure "obstacle free" time robot moves between obstacles
#endif

// --------
// Counters
// --------
// statistics
unsigned int cnt_obstacle_alerts = 0;    // counts encountered obstacles
unsigned int cnt_learnings_total = 0;    // increments each time after NN training


// --------------
// EEPROM related
// --------------
const byte eepromControl1 = 1;
const byte eepromControl2 = 2;
const byte eepromControl3 = 3;
const byte eepromControl4 = 4;
bool isNNLoadedFromEEPROM = false;  // Flag indicating whether the NN was loaded from EEPROM


// ------------
// Sonar object
// ------------
// (Not used for virtual robot)
//SNR Robo_Sonar(A0, A1, 9);


// ---------------------------
// NN (Neural Network) Object and RBrain (Robot's Brain) object 
// ---------------------------
RBrain Robo_Brain;
NN Robo_NN;


#ifdef VIRTUAL_ROBOT
  // ---------------------------
  // RBS protocol object
  // ---------------------------
  // Need to control virtual robot
  // Hardware serial object
  RBSerial commProtocol;
#endif

bool isStarted = false; // "Start" command received via serial

// -------------
// State machine
// -------------
enum State {
  EVADE_MANEUVER,                       // Try to evade an obstacle
  EVADE_MANEUVER_INIT,                  // Evade maneuver initialization
  EVADE_MANEUVER_UPD_PROGRESS,          // Update Evade maneuver progress and status
  EVALUATE_SENSORS_DATA,                // Evaluate sensors readings
  FULL_SCAN,                            // Full environment scan
  MOVE_FW,                              // Moving forward  
  MOVE_FW_INIT,                         // Moving forward initialization
  NN_SAVE,                              // Saving NN weights and some statistics to EEPROM
  NN_TRAIN,                             // Train NN 
  NN_UPD_ESTIMATION_FOR_MPSEL,          // Update NN estimates for the selected motor program.
  NN_UPD_INPUT_DATA_ACTUAL_MWT,         // Update NN input data with actual motor working time
  NN_UPD_INPUT_DATA_MOTPROG_MANEUVER,   // Update NN input data with the Evade Maneuver motor program.
  NN_UPD_INPUT_DATA_MOTPROG_MOVE_FW,    // Update NN input data with the "Move Forward" motor program.
  NN_UPD_INPUT_DATA_SENSORS,            // Update NN input data with sensors readings
  NN_UPD_TARGET_DATA_SENSORS,           // Update NN target data with sensors readings
  PREP_TO_START,                        // Prepare to start
  QUICK_SCAN,                           // Bumpers and forward direction check
  RESTING,                              // Resting 
  SELECT_MOTPROG_BY_BRUTE_FORCE,        // Propose a motor program by checking all combinations of its parameters.
  SELECT_MOTPROG_MOVE_FW,               // Select the "Move Forward" motor program.
  SELECT_MOTPROG_BY_RANDOM_SEARCH,      // Propose a motor program selected from randomly generated programs.
  SELECT_MOTPROG_RANDOM,                // Select random motor program
  SELECT_MOTPROG_CUSTOM,
  STOP_OBST                             // Stop robot because of obstacle 
};
State robo_state = PREP_TO_START;




// ------------------------------------------------------------------------------------------------------------
// FUNCTION DEFINITIONS
// ------------------------------------------------------------------------------------------------------------

// ************************************************************************************************************
// USER DEFINED LOGIC
// These functions will be used by Robo_Brain
// ************************************************************************************************************

double udef_calcEncodedMotorSpeed(byte motor_idx, int motor_speed){

  // This function returns encoded motor speed value
  // - motor_idx - row in table M[][] with metadata for corresponding motor
  // - motor_speed - raw value to encode
  //
  // How to use:
  // Default
  // 1) Take motor_speed argument and calculate new value from it  (normalize, scale..etc). 
  //    Use data from table M[motor_idx][] row for Min/Max normalization.
  // 2) Return the calculated value.
  // OR
  // 1) Return value defined by custom logic

  // - Scale to activation function domain
  return Robo_Brain.mapVal((double)motor_speed,                                // motor speed
                           M[motor_idx][BRN_M_COL_MIN],                        // min pwm
                           M[motor_idx][BRN_M_COL_MAX],                        // max pwm
                           NN_HL_DOM_MIN,                                      // new domain min
                           NN_HL_DOM_MAX);                                     // new domain max  
}

// ************************************************************************************************************
double udef_calcEncodedMotorsWorkingTime(byte mwt_idx, int mwt_val){

  // This function returns encoded motor working time value
  // mwt_idx - row in table M[][] with metadata for corresponding motor working time
  // mwt_val - value to encode
  //
  // How to use:
  // Default
  // 1) Take mwt_val argument and calculate new value from it (normalize, scale...etc). 
  //    Use data from table M[mwt_idx][] row for Min/Max normalization.
  // 2) Return the calculated value.
  // OR
  // 1) Return value defined by custom logic


  // clip if value is too big 
  if(mwt_val >= 10*M[mwt_idx][BRN_M_COL_MAX]){
    mwt_val = 10*M[mwt_idx][BRN_M_COL_MAX];
  }
  
  // - Prescale
  double tmp = 0;
  tmp = Robo_Brain.mapVal(mwt_val,                      // motor working time
                          M[mwt_idx][BRN_M_COL_MIN],    // min mwt
                          M[mwt_idx][BRN_M_COL_MAX],    // max mwt
                          0,                            // new domain min
                          100);                         // new domain max
  // - Log norm                        
  tmp = log(tmp + 1);
  // - Scale to activation function domain
  return Robo_Brain.mapVal(tmp,                                  // log scaled mwt
                           log(M[mwt_idx][BRN_M_COL_MIN] + 1),   // min log scaled mwt
                           log(M[mwt_idx][BRN_M_COL_MAX] + 1),   // max log scaled mwt
                           NN_HL_DOM_MIN,                        // new domain min
                           NN_HL_DOM_MAX);                       // new domain max

}

// ************************************************************************************************************
void udef_encMotProg(byte src_arr, byte tgt_arr, byte mps){

  // Robo_Brain will use this function to encode a motor program
  // into NN's input arrays
  // src_arr - ID of the array containing the motor program (MPGEN[] or MPSEL[]), or a dummy value.
  // tgt_arr - id of NN input array (X[] or V[]). Or just dummy value.
  // mps - motor program step (column in the motor program array), or a dummy value.
  //
  // How to use:
  // Default
  // 1) Get motor program parameters from source array MPGEN[][] or MPSEL[][] (check src_arr and mps arguments).
  //    - src_arr argument defines source array
  //    - mps defines the column in the source array.
  // 2) calculate new encoded values
  //    - use table M[][] for MinMax normalization
  // 3) save new values into destination array X[] or V[] (check tgt_arr argument and table M[][])
  //    - tgt_arr argument defines destination array
  //    - use table M[][] for addressing (which parameter save to which element of destination array)  
  // OR
  // 1) Use any other logic to define encoded motor program parameter values.
  // 2) save encoded values into X[] or V[] array (check tgt_arr argument and table M[][])
  //    - tgt_arr argument defines destination array
  //    - use table M[][] for addressing (which parameter save to which element of destination array)  

  double tmp = 0;

  // 1) Encode left motor
  tmp = Robo_Brain.getArrEl(src_arr, m_row_lms, mps);             // Get left motor speed (from MPGEN[][] or MPSEL[][])
  tmp = udef_calcEncodedMotorSpeed(m_row_lms, tmp);               // calc encoded left motor speed [USER DEFINED LOGIC]
  Robo_Brain.setArrEl(tgt_arr,                                    // Save encoded value to target array (X[] or V[])
                      M[m_row_lms][BRN_M_COL_NNIO],               // element in target array
                      0,                                          // column in target array
                      tmp);                                       // encoded value                                                       
                                          
  // 2) Encode Right motor
  tmp = Robo_Brain.getArrEl(src_arr, m_row_rms, mps);             // Get right motor speed (from MPGEN[][] or MPSEL[][])
  tmp = udef_calcEncodedMotorSpeed(m_row_rms, tmp);               // calc encoded right motor speed [USER DEFINED LOGIC]
  Robo_Brain.setArrEl(tgt_arr,                                    // Save encoded value to target array (X[] or V[])
                      M[m_row_rms][BRN_M_COL_NNIO],               // element in target array
                      0,                                          // column in target array
                      tmp);                                       // encoded value 

  // 3) Encode Motors working time
  tmp = Robo_Brain.getArrEl(src_arr, m_row_mwt, mps);             // Get right motors working time (from MPGEN[][] or MPSEL[][])
  tmp = udef_calcEncodedMotorsWorkingTime(m_row_mwt, tmp);        // calc encoded Motors working time[USER DEFINED LOGIC]
  Robo_Brain.setArrEl(tgt_arr,                                    // Save encoded value to target array (X[] or V[])
                      M[m_row_mwt][BRN_M_COL_NNIO],               // element in target array
                      0,                                          // column in target array
                      tmp);                                       // encoded value   
}

// ************************************************************************************************************
void udef_encSensors(byte src_arr, byte tgt_arr){

  // Robo_Brain will use this function to encode sensors readings
  // into NN's i/o arrays
  // src_arr - id of sensors readings array (usually table S[][] column BRN_S_COL_REC or BRN_S_COL_VRT). Or just dummy value.
  // tgt_arr - id of NN i/o array (X[], V[], Y[]). Or just dummy value.
  //
  // How to use:
  // Default
  // 1) get sensor readings from table S[][], column with sensors readings defined by src_arr argument( S[][src_arr])
  //    - src_arr specifies column with sensors readings in table S: S[][src_arr]
  // 2) calculate new encoded values
  //    - use table S[][] for MinMax normalization
  // 3) save new values into destination X[] or V[] or Y[] array 
  //    - tgt_arr argument defines destination array
  //    - use table S[][] for addressing (which sensor value save to which element of destination array)
  // OR
  // 1) Use any other logic to define encoded values 
  // 2) save encoded values into X[] or V[] or Y[] array (check tgt_arr argument and table S[][])
  //    - tgt_arr argument defines destination array
  //    - use table S[][] for addressing (which parameter save to which element of destination array)  

  
  double tmp = 0;

  for(byte i = 0; i < rbt_sensors_cnt; i++){

    // - Min-Max normalization
    tmp = Robo_Brain.mapVal(S[i][src_arr],        // value of i-th sensor
                            S[i][BRN_S_COL_MIN],  // range min of i-th sensor
                            S[i][BRN_S_COL_MAX],  // range max of i-th sensor
                            NN_HL_DOM_MIN,                  // new domain min
                            NN_HL_DOM_MAX);                 // new domain max

    Robo_Brain.setArrEl(tgt_arr,                            // Save encoded value to target array (X[] or V[])
                        S[i][BRN_S_COL_NNIO],     // row in target array
                        0,                                  // column in target array
                        tmp);                               // encoded value                           
  }  
  
}

// ************************************************************************************************************
void udef_encTargets(byte src_arr, byte tgt_arr){

  // Robo_Brain will use this function to encode target values
  // into NN's i/o arrays
  // src_arr - id of sensors readings array (usually table S[][] column BRN_S_COL_REC or BRN_S_COL_VRT). Or just dummy value.
  // tgt_arr - id of NN i/o array (usually Y[]). Or just dummy value.
  //
  // How to use:
  // Default
  // 1) get target values (they can be sensors readings from table S[][] or they can be derived from sensors readings, or any other source)
  //    - src_arr specifies source array
  // 2) calculate new encoded values
  //    - use table S[][] for MinMax normalization if targets are sensors readings
  // 3) save new values into destination array 
  //    - tgt_arr argument defines destination array
  //    - use table S[][] for addressing (which sensor value save to which element of destination array) if targets are sensors readings
  // OR
  // 1) Use any other logic to define encoded values 
  // 2) save encoded values into destination array (check tgt_arr argument)
  //    - tgt_arr argument defines destination array
  //    - use table S[][] for addressing (which sensor value save to which element of destination array) if targets are sensors readings 
   
  if(Robo_Brain.evalActualSensors() >= rbt_eval_score_thr_max){
    // If robot escaped (class positive)
    // Y = 1, O = 1
    //Robo_Brain.setelY(1, 0);  // Y[0] = 1

    // Penalize False negative
    if(Robo_Brain.getelO(0) <= 0.5){ 
      // Y = 1, O = 0           
      Robo_Brain.setelY(1, 0);  // !!!!! Y[0] = [some value >1 ] instead of 1
    }
    else{
      // Y = 1, O = 1
      Robo_Brain.setelY(1, 0);  // Y[0] = 1   
    }  
    
  }
  else{
    // if robot still stuck (class negative)
    
    // Penalize False positive    
    if(Robo_Brain.getelO(0) >= 0.5){ 
      // Y = 0, O = 1           
      Robo_Brain.setelY(0, 0);  // !!!!! Y[0] = [some value <0 ] instead of 0
    }
    else{
      // Y = 0, O = 0
      Robo_Brain.setelY(0, 0);  // Y[0] = 0   
    }    
  }
}

// ************************************************************************************************************
void udef_decOutputs(byte tgt_arr, byte tgt_col){

  // Robo_Brain will use this function to decode NN outputs
  // into data arrays
  // tgt_arr - id of data array for decoded values  (usually P[] or S[][] column BRN_S_COL_VRT). Or just dummy value.
  // tgt_col - column in data array
  //
  // How to use:
  // Default
  // 1) get NN outputs
  // 2) calculate decoded values (re-scale if regression, rount up/down if class probabilities etc)
  // 3) save new values into destination array (Usually to array P{} and or to tmp values column in table S[][])
  //    tgt_arr and tgt_col specifies target array and column to save decoded values

  // Just copy, no math operations
  for(byte i = 0; i < rbt_nn_output_layer_nodes_cnt; i++){

    Robo_Brain.setArrEl(tgt_arr, i, tgt_col, Robo_Brain.getelO(i));   
  }
  
}

// ************************************************************************************************************
double udef_evalPredictions(){

  // Robo_Brain will use this function to evaluate predictions stored in array P[]
  // eturns evaluation score
  //
  // How to use:
  // Default
  // 1) get values from array p[]
  // 2) Calculate the score based on whether these values are good for the robot.

  double score = 0;

  if(Robo_Brain.getelP(0) >= 0.5){
    score = rbt_eval_score_thr_max;
  }
  else{
    score = 0;  
  }

  return score;
}

// ************************************************************************************************************
double udef_evalSensors(byte src_arr){

  // Robo_Brain will use this function to evaluate sensors readings
  // src_arr - id of data array for decoded values  (usually column BRN_S_COL_REC or BRN_S_COL_VRT in table S[]).
  // returns evaluation score
  //
  // How to use:
  // Default
  // 1) get sensors readings from array S[][src_arr] (column in table S[][])
  // 2) Calculate the score based on whether these sensor readings are good for the robot.
  
  double score = 0;
  
  for(byte s_idx = 0; s_idx < rbt_sensors_cnt; s_idx++){

    if((S[s_idx][src_arr] >= S[s_idx][BRN_S_COL_LBD]) && (S[s_idx][src_arr] <= S[s_idx][BRN_S_COL_UBD])){
      // add sensor's "weight" score
      score += S[s_idx][BRN_S_COL_WGT];
    }
    else{
      // do nothing
    }
  }
  
  return score;
}


// ************************************************************************************************************
void udef_generateCustomMotProg(){

  // Robo_Brain will use this function to generate a motor program.
  //
  // How to use:
  // 1) Set motor program parameters in table MPSEL[][].
  // 2) Done

  // Ver. 20.1
  // Bang-Bang program, with 1/20th random programm (to avoid repeating trajectories cycles)
  if(random(20) == 0){
    Robo_Brain.generateRandomMotProg();
    Robo_Brain.copyMpgenToMpsel();   
  }
  else{
    makeBangBangMotprog();     
  }
}


// ===========================================================================================================
// Regular functions
// ===========================================================================================================
void rbt_encMwtToX(byte mwt_idx, int mwt_val){

  Robo_Brain.setelX(udef_calcEncodedMotorsWorkingTime(mwt_idx, mwt_val), // calculated encoded MWT
                    M[mwt_idx][BRN_M_COL_NNIO]);              // address of motor working time in array X[]   
  
}

// ------------------------------------------------------------------------------------------------------------
void rbt_fullScan(){

  // Copilot comment: Failed IR-bumper queries are recorded as the minimum value (clear), while failed sonar queries are recorded as maximum range.
  // Copilot comment: This asymmetry can make a missing bumper response look like a clear sensor reading during later evaluation.
  #ifdef VIRTUAL_ROBOT
    // Inquiry IR bumper readings and save received data to table S
    if(commProtocol.commInquiryData(RBS_LBL_IRB)){
      Robo_Brain.setRecS(commProtocol.argArrToDbl(), s_row_irb);  
    }
    else{
      // "Sensor missed obstacle"
      Robo_Brain.setRecS(S[s_row_irb][BRN_S_COL_MIN], s_row_irb);  
    }
  
    // Inquiry Ultrasonic sensor forward sector readings and save received data to table S
    if(commProtocol.commInquiryData(RBS_LBL_USF)){
      Robo_Brain.setRecS(commProtocol.argArrToDbl(), s_row_usf); 
    }
    else{
      // "Sensor missed obstacle"
      Robo_Brain.setRecS(S[s_row_usf][BRN_S_COL_MAX], s_row_usf);  
    }
    
    // Inquiry Ultrasonic sensor left sector readings and save received data to table S
    if(commProtocol.commInquiryData(RBS_LBL_USL)){
      Robo_Brain.setRecS(commProtocol.argArrToDbl(), s_row_usl); 
    }
    else{
      // "Sensor missed obstacle"
      Robo_Brain.setRecS(S[s_row_usl][BRN_S_COL_MAX], s_row_usl);  
    }    
  
    // Inquiry Ultrasonic sensor right sector readings and save received data to table S
    if(commProtocol.commInquiryData(RBS_LBL_USR)){
      Robo_Brain.setRecS(commProtocol.argArrToDbl(), s_row_usr); 
    }
    else{
      // "Sensor missed obstacle"
      Robo_Brain.setRecS(S[s_row_usr][BRN_S_COL_MAX], s_row_usr);  
    }  
        
    // from version 16
    // Inquiry obstacle free timer and update motor working time INPUT data with it
    if(commProtocol.commInquiryData(RBS_LBL_OFT)){
      rbt_actual_mwt = commProtocol.argArrToDbl();
    }
    else{
      // "Timer did not work"
      rbt_actual_mwt = 0;
    }      
  #else
    // Code for Real robot

    // from version 16
    // Inquiry obstacle free timer and update motor working time INPUT data with it
    rbt_actual_mwt = (double)tmr_oft.getWorkTime(false);  

  #endif
}


// -------------------------------------------------------
int rbt_quickCheckBumpers(){

  // Copilot comment: A failed serial query returns zero, which is also the valid "no bumpers active" reading.
  // Copilot comment: Callers cannot distinguish a communication failure from a clear bumper array using this return value.
  #ifdef VIRTUAL_ROBOT
    if(commProtocol.commInquiryData(RBS_LBL_IRB)){
      return commProtocol.argArrToInt();
    }
    else{
      return 0;
    }  
  #else
    // Code for Real robot
    
  #endif
}


// -------------------------------------------------------
double rbt_quickCheckFwDir(){

  // Copilot comment: A failed sonar query returns zero, which the quick-scan caller interprets as an obstacle within the threshold.
  #ifdef VIRTUAL_ROBOT
    // Quick check Sonar in forward direction
    if(commProtocol.commInquiryData(RBS_LBL_USF)){
      return commProtocol.argArrToDbl();
    }
    else{
      return 0;
    } 
  #else
    // Code for Real robot
    
  #endif        
}


// -------------------------------------------------------
bool rbt_isFwPathFree(){

  // if no bumper sensors active and distance to obstacle in fw direction >= threshold
  if((S[s_row_irb][BRN_S_COL_REC]) == 0 && (S[s_row_usf][BRN_S_COL_REC]  >= S[s_row_usf][BRN_S_COL_LBD])){
    return true;
  }
  else{    
    return false;
  }
}


// -------------------------------------------------------
bool rbt_stopRobot(){

  #ifdef VIRTUAL_ROBOT
    if(commProtocol.commSendParsedFrame(RBS_LBL_RBT, RBS_TYPE_SET, RBS_ARG_STP)){
      return true;  
    }
    else{
      return false;  
    }
  #else
    // Code for Real robot
    
  #endif       
}

// -------------------------------------------------------
bool rbt_moveForward(){

  #ifdef VIRTUAL_ROBOT
    if(commProtocol.commSendParsedFrame(RBS_LBL_RBT, RBS_TYPE_SET, RBS_ARG_FWD)){
      return true;  
    }
    else{
      return false;  
    }    
  #else
    // Code for Real robot
    
  #endif  
}

// -------------------------------------------------------
bool rbt_maneuver(int spdL, int spdR, int ms){

  // Copilot comment: The caller must inspect this result to know whether all four command frames were acknowledged.
  // Copilot comment: The FSM currently ignores this return value, so a failed command can still be followed by sensor logging and NN training.
  #ifdef VIRTUAL_ROBOT
    // Command for left motor
    bool commandSent = commProtocol.commSendParsedFrame(RBS_LBL_LMS, RBS_TYPE_SET, spdL); 
    
    // do not proceed if failed to send
    if(!commandSent){
      return false;
    }
  
    // Command for right motor
    commandSent = commProtocol.commSendParsedFrame(RBS_LBL_RMS, RBS_TYPE_SET, spdR); 
  
    // do not proceed if failed to send
    if(!commandSent){
      return false;
    }
  
    // Set motors working time
    commandSent = commProtocol.commSendParsedFrame(RBS_LBL_MWT, RBS_TYPE_SET, ms); 
  
    // do not proceed if failed to send
    if(!commandSent){
      return false;
    }
  
    // Execute the motor program
    commandSent = commProtocol.commSendParsedFrame(RBS_LBL_RBT, RBS_TYPE_SET, RBS_ARG_EXE); 
    
    // !!! From version 20, wait for the motor program to finish
    delay(ms);
  
    return commandSent;
  #else
    // Code for Real robot
    
  #endif     
}


// ------------------------------------------------------------------------------------------------------------
void rbt_takeARestIfNeed(){

    // Stop motors for defined resting time

    #ifdef VIRTUAL_ROBOT
      Serial.println(F("{SLEEP}"));
    #endif
    
    rbt_stopRobot();
    delay(rbt_rest_time);

    #ifdef VIRTUAL_ROBOT
      Serial.println(F("{WAKE_UP}"));
    #endif
    
    // decide turn direction (In a case of ambiguity) 
    #ifdef RND_AFTER_REST
      byte turnDir = random(0,5);
    #else
      byte turnDir = 4;
    #endif

    // move according to direction decided on waking up
    switch(turnDir){
      case 0:{
        rbt_maneuver(M[m_row_lms][BRN_M_COL_MIN] , M[m_row_rms][BRN_M_COL_MAX] , M[m_row_mwt][BRN_M_COL_MAX]/2);
        break;
      }

      case 1:{
        rbt_maneuver(M[m_row_lms][BRN_M_COL_MAX], M[m_row_rms][BRN_M_COL_MIN], M[m_row_mwt][BRN_M_COL_MAX]/2);
        break;
      }

      case 2:{
        rbt_maneuver(M[m_row_lms][BRN_M_COL_MAX], M[m_row_rms][BRN_M_COL_MAX], M[m_row_mwt][BRN_M_COL_MAX]/2);
        break;
      }

      case 3:{
        rbt_maneuver(M[m_row_lms][BRN_M_COL_MIN], M[m_row_rms][BRN_M_COL_MIN], M[m_row_mwt][BRN_M_COL_MAX]/2);
        break;
      }

      case 4:{
        // Do nothing
        break;
      }

      default:{
        // Do nothing
        break;
      }
    }
}


// ------------------------------------------------------------------------------------------------------------
void makeBangBangMotprog(){

  // All possible combinations of IR and US sensors obstacle detections
  //DIGIT | IR L | IR R | IR F | US L | US R | US F | Correction | Comment | Motor Program
  //0 0 0 0 0 0 0   Free path FW
  //1 0 0 0 0 0 1   F obstacle detected Turn L/R 90 deg
  //2 0 0 0 0 1 0   R obstacle detected FW
  //3 0 0 0 0 1 1   F/R obstacles detected  Turn L 90 deg
  //4 0 0 0 1 0 0   L obstacle detected FW
  //5 0 0 0 1 0 1   F/L obstacles detected  Turn R 90 deg
  //6 0 0 0 1 1 0   L/R obstacles detected  FW
  //7 0 0 0 1 1 1   F/L/R obstacles detected  Turn L/R 180 deg
  //8 0 0 1 0 0 0 9 F obstacle bumped but NOT detected  Turn L/R 90 deg + BW
  //9 0 0 1 0 0 1   F obstacle bumped AND detected  Turn L/R 90 deg + BW
  //10  0 0 1 0 1 0 11  F obstacle bumped but NOT detected, also detected R Turn L 90 deg + BW
  //11  0 0 1 0 1 1   F obstacle bumped AND detected, also detected R Turn L 90 deg + BW
  //12  0 0 1 1 0 0 13  F obstacle bumped but NOT detected, also detected L Turn R 90 deg + BW
  //13  0 0 1 1 0 1   F obstacle bumped AND detected, also detected L Turn R 90 deg + BW
  //14  0 0 1 1 1 0 15  F obstacle bumped but NOT detected, also detected L/R Turn L/R 90 deg + BW
  //15  0 0 1 1 1 1   F obstacle bumped AND detected, also detected L/R Turn L/R 90 deg + BW
  //16  0 1 0 0 0 0 18  R obstacle bumped but NOT detected  Turn L 18 deg
  //17  0 1 0 0 0 1 19  R obstacle bumped but NOT detected, also detected F Turn L 90 deg
  //18  0 1 0 0 1 0   R obstacle bumped AND detected  Turn L 18 deg
  //19  0 1 0 0 1 1   R obstacle bumped AND detected, also detected F Turn L 90 deg
  //20  0 1 0 1 0 0 22  R obstacle bumped but NOT detected, also detected L Turn L 18 deg
  //21  0 1 0 1 0 1 23  R obstacle bumped but NOT detected, also detected F/L Turn L 162 deg
  //22  0 1 0 1 1 0   R obstacle bumped AND detected, also detected L Turn L 18 deg
  //23  0 1 0 1 1 1   R obstacle bumped AND detected, also detected F/L Turn L 162 deg
  //24  0 1 1 0 0 0 27  F/R obstacles bumped but NOT detected Turn R 90 deg + BW
  //25  0 1 1 0 0 1 27  F/R obstacles bumped but NOT detected R Turn R 90 deg + BW
  //26  0 1 1 0 1 0 27  F/R obstacles bumped but NOT detected F Turn R 90 deg + BW
  //27  0 1 1 0 1 1   F/R obstacles bumped AND detected Turn R 90 deg + BW
  //28  0 1 1 1 0 0 31  F/R obstacles bumped but NOT detected, also detected L  Turn R 90 deg + BW
  //29  0 1 1 1 0 1 31  F/R obstacles bumped but NOT detected R, also detected L  Turn R 90 deg + BW
  //30  0 1 1 1 1 0 31  F/R obstacles bumped but NOT detected F, also detected L  Turn R 90 deg + BW
  //31  0 1 1 1 1 1   F/R obstacles bumped AND detected, also detected L  Turn R 90 deg + BW
  //32  1 0 0 0 0 0 36  L obstacle bumped but NOT detected  Turn R 18 deg
  //33  1 0 0 0 0 1 37  L obstacle bumped but NOT detected, also detected F Turn R 90 deg
  //34  1 0 0 0 1 0 38  L obstacle bumped but NOT detected, also detected R Turn R 18 deg
  //35  1 0 0 0 1 1 39  L obstacle bumped but NOT detected, also detected F/R Turn R 162 deg
  //36  1 0 0 1 0 0   L obstacle bumped AND detected  Turn R 18 deg
  //37  1 0 0 1 0 1   L obstacle bumped AND detected, also detected F Turn R 90 deg
  //38  1 0 0 1 1 0   L obstacle bumped AND detected, also detected R Turn R 18 deg
  //39  1 0 0 1 1 1   L obstacle bumped AND detected, also detected F/R Turn R 162 deg
  //40  1 0 1 0 0 0 45  F/L bumped but NOT detected Turn L 90 deg + BW
  //41  1 0 1 0 0 1 45  F/L bumped but NOT detected L Turn L 90 deg + BW
  //42  1 0 1 0 1 0 47  F/L bumped but NOT detected, also detected R  Turn L 90 deg + BW
  //43  1 0 1 0 1 1 47  F/L bumped but NOT detected L, also detected R  Turn L 90 deg + BW
  //44  1 0 1 1 0 0 45  F/L bumped but NOT detected F Turn L 90 deg + BW
  //45  1 0 1 1 0 1   F/L bumped AND detected Turn L 90 deg + BW
  //46  1 0 1 1 1 0 47  F/L bumped but NOT detected F, also detected R  Turn L 90 deg + BW
  //47  1 0 1 1 1 1   F/L bumped AND detected, also detected R  Turn L 90 deg + BW
  //48  1 1 0 0 0 0 54  L/R bumped but NOT detected Turn L/R 90 deg + BW (Long)
  //49  1 1 0 0 0 1 55  L/R bumped but NOT detected, also detected F  Turn L/R 90 deg + BW (Long)
  //50  1 1 0 0 1 0 54  L/R bumped but NOT detected L Turn L/R 90 deg + BW (Long)
  //51  1 1 0 0 1 1 55  L/R bumped but NOT detected L, also detected F  Turn L/R 90 deg + BW (Long)
  //52  1 1 0 1 0 0 54  L/R bumped but NOT detected R Turn L/R 90 deg + BW (Long)
  //53  1 1 0 1 0 1 55  L/R bumped but NOT detected R, also detected F  Turn L/R 90 deg + BW (Long)
  //54  1 1 0 1 1 0   L/R bumped AND detected Turn L/R 90 deg + BW (Long)
  //55  1 1 0 1 1 1   L/R bumped AND detected, also detected F  Turn L/R 90 deg + BW (Long)
  //56  1 1 1 0 0 0 63  F/L/R/ bumped but NOT detected  BW
  //57  1 1 1 0 0 1 63  F/L/R/ bumped but NOT detected L/R  BW
  //58  1 1 1 0 1 0 63  F/L/R/ bumped but NOT detected L/F  BW
  //59  1 1 1 0 1 1 63  F/L/R/ bumped but NOT detected L  BW
  //60  1 1 1 1 0 0 63  F/L/R/ bumped but NOT detected F/R  BW
  //61  1 1 1 1 0 1 63  F/L/R/ bumped but NOT detected R  BW
  //62  1 1 1 1 1 0 63  F/L/R/ bumped but NOT detected F  BW
  //63  1 1 1 1 1 1   F/L/R/ bumped AND detected  BW


  // BB in for Arduino bumper bitmap
  //BB in  |IR L|IR R|IR F|US L|US R|US F| Arduino bumper bitmap
  //0         0 0 0 0 0 0       0
  //8         0 0 1 0 0 0       3      
  //16        0 1 0 0 0 0       4
  //24        0 1 1 0 0 0       7
  //32        1 0 0 0 0 0       8
  //40        1 0 1 0 0 0       11
  //48        1 1 0 0 0 0       12
  //56        1 1 1 0 0 0       15

  // Calcs
  // Arduino IRB = 0 => BB mum +0
  // Arduino IRB = 3 => BB mum +8     IR F
  // Arduino IRB = 4 => BB mum +16    IR R
  // Arduino IRB = 7 => BB mum +24    IR RF
  // Arduino IRB = 8 => BB mum +32    IR L
  // Arduino IRB = 11 => BB mum +40   IR LF
  // Arduino IRB = 12 => BB mum +48   IR LR
  // Arduino IRB = 15 => BB mum +56   IR LRF
  // [USF < threshold] => BB num +1     US F
  // [USL < threshold] => BB num +4     US L
  // [USR < threshold] => BB num +2     US R

  // Calculate BangBang number
  int bb_num = 0;

  // Check Robot's IR bitmap
  switch((int)S[s_row_irb][BRN_S_COL_REC]){

    case 0:{
      // do nothing
      break;
    }

    case 3:{
      bb_num += 8;
      break;
    }

    case 4:{
      bb_num += 16;
      break;
    }

    case 7:{
      bb_num += 24;
      break;
    }

    case 8:{
      bb_num += 32;
      break;
    }

    case 11:{
      bb_num += 40;
      break;
    }

    case 12:{
      bb_num += 48;
      break;
    }

    case 15:{
      bb_num += 56;
      break;
    }

    default:{
      // do nothing
      break;
    }    
  } // End switch Robots IR bitmap

  // Check USF
  if(S[s_row_usf][BRN_S_COL_REC] >= S[s_row_usf][BRN_S_COL_LBD] && S[s_row_usf][BRN_S_COL_REC] <= S[s_row_usf][BRN_S_COL_UBD]){
    // all is OK
  }
  else{
    bb_num += 1;
  }

  // Check USL
  if(S[s_row_usl][BRN_S_COL_REC] >= S[s_row_usl][BRN_S_COL_LBD] && S[s_row_usl][BRN_S_COL_REC] <= S[s_row_usl][BRN_S_COL_UBD]){
    // all is OK
  }
  else{
    bb_num += 4;
  }

  // Check USR
  if(S[s_row_usr][BRN_S_COL_REC] >= S[s_row_usr][BRN_S_COL_LBD] && S[s_row_usr][BRN_S_COL_REC] <= S[s_row_usr][BRN_S_COL_UBD]){
    // all is OK
  }
  else{
    bb_num += 2;
  }


  // Select motor programm
  switch(bb_num){

    // move: BW
    // --------
    case 56:
    case 57:
    case 58:
    case 59:
    case 60:
    case 61:
    case 62:
    case 63:{

      // move: BW
      Robo_Brain.setelMpsel(-250, m_row_lms, 0);
      Robo_Brain.setelMpsel(-250, m_row_rms, 0);
      Robo_Brain.setelMpsel(750, m_row_mwt, 0);   
      break;
    }


    // move: FW
    // --------
    case 0:
    case 2:
    case 4:
    case 6:{

      // move: FW
      Robo_Brain.setelMpsel(250, m_row_lms, 0);
      Robo_Brain.setelMpsel(250, m_row_rms, 0);
      Robo_Brain.setelMpsel(750, m_row_mwt, 0);        
      break;
    }


    // Turn L 162 deg
    // --------------
    case 21:
    case 23:{

      // Turn L 162 deg
      Robo_Brain.setelMpsel(-150, m_row_lms, 0);
      Robo_Brain.setelMpsel(150, m_row_rms, 0);
      Robo_Brain.setelMpsel(750, m_row_mwt, 0);       
      break;
    }


    // Turn L 18 deg
    // -------------
    case 16:
    case 18:
    case 20:
    case 22:{

      // Turn L 18 deg
      Robo_Brain.setelMpsel(-50, m_row_lms, 0);
      Robo_Brain.setelMpsel(50, m_row_rms, 0);
      Robo_Brain.setelMpsel(250, m_row_mwt, 0);        
      break;
    }


    // Turn L 90 deg
    // -------------
    case 3:
    case 17:
    case 19:{

      // Turn L 90 deg
      Robo_Brain.setelMpsel(-250, m_row_lms, 0);
      Robo_Brain.setelMpsel(250, m_row_rms, 0);
      Robo_Brain.setelMpsel(250, m_row_mwt, 0);      
      break;
    }


    // Turn L 90 deg + BW
    // ------------------
    case 10:
    case 11:
    case 40:
    case 41:
    case 42:
    case 43:
    case 44:
    case 45:
    case 46:
    case 47:{

      // Turn L 90 deg + BW
      Robo_Brain.setelMpsel(-200, m_row_lms, 0);
      Robo_Brain.setelMpsel(50, m_row_rms, 0);
      Robo_Brain.setelMpsel(500, m_row_mwt, 0);        
      break;
    }


    // Turn R 162 deg
    // --------------
    case 35:
    case 39:{

      // Turn R 162 deg
      Robo_Brain.setelMpsel(150, m_row_lms, 0);
      Robo_Brain.setelMpsel(-150, m_row_rms, 0);
      Robo_Brain.setelMpsel(750, m_row_mwt, 0);        
      break;
    }


    // Turn R 18 deg
    // -------------
    case 32:
    case 34:
    case 36:
    case 38:{

      // Turn R 18 deg
      Robo_Brain.setelMpsel(50, m_row_lms, 0);
      Robo_Brain.setelMpsel(-50, m_row_rms, 0);
      Robo_Brain.setelMpsel(250, m_row_mwt, 0);       
      break;
    }


    // Turn R 90 deg
    // -------------
    case 5:
    case 33:
    case 37:{

      // Turn R 90 deg
      Robo_Brain.setelMpsel(250, m_row_lms, 0);
      Robo_Brain.setelMpsel(-250, m_row_rms, 0);
      Robo_Brain.setelMpsel(250, m_row_mwt, 0);        
      break;
    } 


    // Turn R 90 deg + BW
    // ------------------
    case 12:
    case 13:
    case 24:
    case 25:
    case 26:
    case 27:
    case 28:
    case 29:
    case 30:
    case 31:{

      // Turn R 90 deg + BW
      Robo_Brain.setelMpsel(50, m_row_lms, 0);
      Robo_Brain.setelMpsel(-200, m_row_rms, 0);
      Robo_Brain.setelMpsel(500, m_row_mwt, 0);       
      break;
    }   


    // Turn L/R 180 deg
    // ----------------
    case 7:{

      // Turn L/R 180 deg
      if(random(2) > 0){
        Robo_Brain.setelMpsel(-250, m_row_lms, 0);
        Robo_Brain.setelMpsel(250, m_row_rms, 0);
        Robo_Brain.setelMpsel(500, m_row_mwt, 0);         
      }
      else{
        Robo_Brain.setelMpsel(250, m_row_lms, 0);
        Robo_Brain.setelMpsel(-250, m_row_rms, 0);
        Robo_Brain.setelMpsel(500, m_row_mwt, 0);           
      }
      break;
    }


    // Turn L/R 90 deg
    // ----------------
    case 1:{

      // Turn L/R 90 deg
      if(random(2) > 0){
        Robo_Brain.setelMpsel(-250, m_row_lms, 0);
        Robo_Brain.setelMpsel(250, m_row_rms, 0);
        Robo_Brain.setelMpsel(250, m_row_mwt, 0);         
      }
      else{
        Robo_Brain.setelMpsel(250, m_row_lms, 0);
        Robo_Brain.setelMpsel(-250, m_row_rms, 0);
        Robo_Brain.setelMpsel(250, m_row_mwt, 0);           
      }      
      break;
    }


    // Turn L/R 90 deg + BW
    // --------------------
    case 8:
    case 9:
    case 14:
    case 15:{

      // Turn L/R 90 deg + BW
      // Turn L/R 90 deg
      if(random(2) > 0){
        Robo_Brain.setelMpsel(-200, m_row_lms, 0);
        Robo_Brain.setelMpsel(50, m_row_rms, 0);
        Robo_Brain.setelMpsel(500, m_row_mwt, 0);       
      }
      else{
        Robo_Brain.setelMpsel(50, m_row_lms, 0);
        Robo_Brain.setelMpsel(-200, m_row_rms, 0);
        Robo_Brain.setelMpsel(500, m_row_mwt, 0);                 
      }          
      break;
    }    


    // Turn L/R 90 deg + BW (Long ark)
    // -------------------------------
    case 48:
    case 49:
    case 50:
    case 51:
    case 52:
    case 53:
    case 54:
    case 55:{

      // Turn L/R 90 deg + BW (Long ark)
      if(random(2) > 0){
        Robo_Brain.setelMpsel(-250, m_row_lms, 0);
        Robo_Brain.setelMpsel(-200, m_row_rms, 0);
        Robo_Brain.setelMpsel(750, m_row_mwt, 0);       
      }
      else{
        Robo_Brain.setelMpsel(-200, m_row_lms, 0);
        Robo_Brain.setelMpsel(-250, m_row_rms, 0);
        Robo_Brain.setelMpsel(750, m_row_mwt, 0);                 
      }         
      break;
    } 


    // default
    default:{

      break;
    }    
  } // end switch bb_num
  
}


// -------------------------------------------------------
bool checkIsStarted(){

  #ifdef VIRTUAL_ROBOT
    if(commProtocol.checkArgChar(RBS_ARG_RGO) && commProtocol.checkLbl(RBS_LBL_MSG)){
      return true;
    }
    else{
      return false;
    }
  #else
    // Code for Real robot
    // NOT USED
    
  #endif 
    
}

// ------------------------------------------------------------------------------------------------------------
int saveToEEPROM_double2D(double** Arr, int r_cnt, int c_cnt, int add){
  
  //
  // Save 2D Array passed as double pointer to EEPROM
  // Based on Arduino documentation on EEPROM
  // https://docs.arduino.cc/learn/programming/eeprom-guide
  // 
  // Arguments:
  // - double** Arr - 2D array as double pointer
  // - int r_cnt - number of rows
  // - int c_cnt - number of columns
  // - int add - EEPROM address to start with
  // 
  // Return:
  // - int add - next EEPROM address after the saved array
  // 
  // Depends/Updates
  //  - library <EEPROM.h>
  // 
  //
  for(int r = 0; r < r_cnt; r++){
    for(int c = 0; c < c_cnt; c++){
      EEPROM.put(add, Arr[r][c]);
      add += sizeof(double);
    }
  } 

  return add;
}

// ------------------------------------------------------------------------------------------------------------
int readFromEEPROM_double2D(double** Arr, int r_cnt, int c_cnt, int add){

  // Read data from EEPROM into 2D Array (passed as double pointer)
  // Based on Arduino documentation on EEPROM
  // https://docs.arduino.cc/learn/programming/eeprom-guide
  // 
  // Arguments:
  // - double** Arr - 2D array as double pointer
  // - int r_cnt - number of rows
  // - int c_cnt - number of columns
  // - int add - EEPROM address to start with
  // 
  // Return:
  // - int add - next EEPROM address after finishing reading array Arr
  // 
  // Depends/Updates
  //  - library <EEPROM.h>
  //
   
  for(int r = 0; r < r_cnt; r++){
    for(int c = 0; c < c_cnt; c++){
      EEPROM.get(add, Arr[r][c]);
      add += sizeof(double);
    }
  } 

  return add;
}

// ------------------------------------------------------------------------------------------------------------
int saveNNToEEPROM(unsigned int cnt_alerts, unsigned int cnt_learn){

  // Copilot comment: NaN parameters are skipped here, but loadNNFromEEPROM() reads every parameter slot unconditionally.
  // Copilot comment: If any saved value is NaN, later values shift relative to the read layout and can corrupt the restored weights and counters.
  // 2026-12-26 FIX: save zero instead of NaN
  
  // Save the robot's NN weights and some related data to EEPROM

  // reset starting address
  int eeprom_addr = 0; 

  // Save control bytes */
  EEPROM.put(eeprom_addr, eepromControl1);
  eeprom_addr += sizeof(byte);
  EEPROM.put(eeprom_addr, eepromControl2);
  eeprom_addr += sizeof(byte);
  EEPROM.put(eeprom_addr, eepromControl3);
  eeprom_addr += sizeof(byte);
  EEPROM.put(eeprom_addr, eepromControl4);
  eeprom_addr += sizeof(byte);

  // Save each layer nodes biases, bias weights and input weights (excluding input layer)   
  // for each layer (excluding input layer
  for(byte l_idx = 1; l_idx < Robo_NN.getCntL(); l_idx++){
    // for each node
    for(byte n = 0; n < Robo_NN.getCntN(l_idx); n++){
      // save biases
      if(!isnan(Robo_NN.getB(l_idx, n))){
        EEPROM.put(eeprom_addr, Robo_NN.getB(l_idx, n));
        eeprom_addr += sizeof(double);  
      }
      else{
        EEPROM.put(eeprom_addr, 0.0);
        eeprom_addr += sizeof(double);    
      }
        
      // save biases weights
      if(!isnan(Robo_NN.getWb(l_idx, n))){
        EEPROM.put(eeprom_addr, Robo_NN.getWb(l_idx, n));
        eeprom_addr += sizeof(double); 
      } 
      else{
        EEPROM.put(eeprom_addr, 0.0);
        eeprom_addr += sizeof(double);          
      }

      // for each input weight
      for(byte w = 0; w < Robo_NN.getCntW(l_idx); w++){
        // save inputs weights
        if(!isnan(Robo_NN.getW(l_idx, n , w))){
          EEPROM.put(eeprom_addr, Robo_NN.getW(l_idx, n , w));
          eeprom_addr += sizeof(double);   
        }
        else{
          EEPROM.put(eeprom_addr, 0.0);
          eeprom_addr += sizeof(double);             
        }
      } // end looping input weights  
    } // end looping nodes    
  } // end looping layers
   
  // Save context neuron values.
  for(byte i = 0; i < Robo_Brain.getCntC(); i++){
    EEPROM.put(eeprom_addr, Robo_Brain.getValC(i)); 
    eeprom_addr += sizeof(double); 
  }
        
  // save counters
  EEPROM.put(eeprom_addr, cnt_alerts);
  eeprom_addr += sizeof(unsigned int);
  EEPROM.put(eeprom_addr, cnt_learn);
  eeprom_addr += sizeof(unsigned int);

  return eeprom_addr;  
}

int loadNNFromEEPROM(unsigned int& cnt_alerts, unsigned int& cnt_learn){

  // Loads the robot's NN weights and some related data from EEPROM
  // Arguments:
  // - unsigned int cnt_alerts - counter storing the number of obstacles encountered by the robot
  // - unsigned int cnt_learn - counter storing the number of individual learning steps
  // 
  // Return:
  // - int eeprom_addr - next EEPROM address after finishing reading NN data

  // set starting address
  int eeprom_addr = 0; 

  // temp variable
  double temp = 0;

  // Load EEPROM control bytes and set the success flag if they match
  byte controlCheck1;
  byte controlCheck2;
  byte controlCheck3;
  byte controlCheck4;
  EEPROM.get(eeprom_addr, controlCheck1);
  eeprom_addr += sizeof(byte);
  EEPROM.get(eeprom_addr, controlCheck2);
  eeprom_addr += sizeof(byte);
  EEPROM.get(eeprom_addr, controlCheck3);
  eeprom_addr += sizeof(byte);
  EEPROM.get(eeprom_addr, controlCheck4);
  eeprom_addr += sizeof(byte);

  if((controlCheck1==eepromControl1) && (controlCheck2==eepromControl2) && (controlCheck3==eepromControl3) && (controlCheck4==eepromControl4)){
     isNNLoadedFromEEPROM = true;
  }
  else{
     isNNLoadedFromEEPROM = false;
  }

  // Copilot comment: A failed control-byte check sets isNNLoadedFromEEPROM to false but does not stop these subsequent reads.
  // 2026-12-26 FIX: check isNNLoadedFromEEPROM before loading
  
  // Copilot comment: Setup randomizes weights afterward, but the counters are still loaded from EEPROM without validating the marker.
  
  // Load each layer nodes biases, bias weights and input weights (excluding input layer)   
  // for each layer (excluding input layer
  if(isNNLoadedFromEEPROM){
    for(byte l_idx = 1; l_idx < Robo_NN.getCntL(); l_idx++){
      // for each node
      for(byte n = 0; n < Robo_NN.getCntN(l_idx); n++){
        // load biases
        EEPROM.get(eeprom_addr, temp);
        Robo_NN.setB(temp, l_idx, n);
        eeprom_addr += sizeof(double);
          
        // load biases weights
        EEPROM.get(eeprom_addr, temp);
        Robo_NN.setWb(temp, l_idx, n);
        eeprom_addr += sizeof(double);
  
        // for each input weight
        for(byte w = 0; w < Robo_NN.getCntW(l_idx); w++){
          // load inputs weights
          EEPROM.get(eeprom_addr, temp);
          Robo_NN.setW(temp, l_idx, n, w);
          eeprom_addr += sizeof(double);            
        } // end looping weights   
      } // end looping nodes   
    } // end looping layers
  
    // Load context neuron values.
    for(byte i = 0; i < Robo_Brain.getCntC(); i++){
      EEPROM.get(eeprom_addr, temp);
      Robo_Brain.setValC(temp, i);
      eeprom_addr += sizeof(double);
    }
    
    // load counters
    EEPROM.get(eeprom_addr, cnt_alerts);
    eeprom_addr += sizeof(unsigned int);
    EEPROM.get(eeprom_addr, cnt_learn);
    eeprom_addr += sizeof(unsigned int);
  }// end isNNLoadedFromEEPROM check

  return eeprom_addr;  
}


// ------------------------------------------------------------------------------------------------------------
void display_freeram() {
  #ifdef MIN_REPORT_MODE
    Serial.print(F(" - SRAM left: "));
    Serial.println(freeRam());
  #endif
}

int freeRam() {
  extern int __heap_start,*__brkval;
  int v;
  return (int)&v - (__brkval == 0  ? (int)&__heap_start : (int) __brkval);  
}



#ifdef VIRTUAL_ROBOT
// ------------------------------------------------------------------------------------------------------------
void transmitObstaclesCnt(){

  // Send cnt_obstacle_alerts counter info by serial
  commProtocol.commSendParsedFrame(RBS_LBL_OBS, RBS_TYPE_AT, (unsigned long)cnt_obstacle_alerts);
}


void transmitLearningsCnt(){

  // Send cnt_learnings_total counters info by serial
  commProtocol.commSendParsedFrame(RBS_LBL_NNL, RBS_TYPE_AT, (unsigned long)cnt_learnings_total);  
}


void transmitNnPredictions(){

  // Ver. 20
  if(isnan(Robo_Brain.getelO(0))){
    commProtocol.commSendParsedFrame(RBS_LBL_CLE_EST, RBS_TYPE_AT, (double)0.0);  
  }
  else{
    commProtocol.commSendParsedFrame(RBS_LBL_CLE_EST, RBS_TYPE_AT, (double)Robo_Brain.getelO(0));  
  }    
}


void transmitContextNeurones(){

    commProtocol.commSendParsedFrame(RBS_LBL_CN1, RBS_TYPE_AT, Robo_Brain.getelX(Robo_Brain.getNnIORefC(0)));
    commProtocol.commSendParsedFrame(RBS_LBL_CN2, RBS_TYPE_AT, Robo_Brain.getelX(Robo_Brain.getNnIORefC(1)));
    commProtocol.commSendParsedFrame(RBS_LBL_CN3, RBS_TYPE_AT, Robo_Brain.getelX(Robo_Brain.getNnIORefC(2)));
}


void transmitCommandToSaveInitSens(){

  commProtocol.commSendParsedFrame(RBS_LBL_LOG, RBS_TYPE_SET, RBS_ARG_INI_S);    
}


void transmitCommandToSaveInitMPG(){

  commProtocol.commSendParsedFrame(RBS_LBL_LOG, RBS_TYPE_SET, RBS_ARG_INI_M); 
}


void transmitCommandToCopyLastMPG(){
 
  commProtocol.commSendParsedFrame(RBS_LBL_LOG, RBS_TYPE_SET, RBS_ARG_LST_M); 
}


void transmitCommandToSaveResultSens(){
  
  commProtocol.commSendParsedFrame(RBS_LBL_LOG, RBS_TYPE_SET, RBS_ARG_RES_S);   
}

void transmitCommandNnLogNextRow(){

  commProtocol.commSendParsedFrame(RBS_LBL_LOG, RBS_TYPE_SET, RBS_ARG_NXT);
}

void transmitCommandToSaveMoveFwMPG(){

  commProtocol.commSendParsedFrame(RBS_LBL_LOG, RBS_TYPE_SET, RBS_ARG_FWD_M);
}

void transmitCommandToUpdateInitMwt(){

  commProtocol.commSendParsedFrame(RBS_LBL_LOG, RBS_TYPE_SET, RBS_ARG_MWT_U);
}

void transmitResultClass(){

  commProtocol.commSendParsedFrame(RBS_LBL_CLE_RES, RBS_TYPE_AT, Robo_Brain.getelY(0)); 
}

// ------------------------------------------------------------------------------------------------------------
void exportNN(){
  
}
#endif


// ------------------------------------------------------------------------------------------------------------
// SETUP() AND LOOP()
// ------------------------------------------------------------------------------------------------------------
void setup() {


  //Serial.begin(115200);
  Serial.begin(57600);

  #ifdef VIRTUAL_ROBOT
    commProtocol.addSerial(&Serial);
  #endif

  Serial.flush();
  delay(100);  

  
  #ifdef MIN_REPORT_MODE
    Serial.println();
    Serial.print(F("RAM at setup() start"));
    display_freeram();
  #endif

  // -----------
  // Set up the NN.
  // -----------

  // Set NN layers number and sizes
  Robo_NN.setNumOfLayers(rbt_nn_layers_cnt);    
  Robo_NN.setNumOfNodes(0, rbt_nn_input_layer_nodes_cnt);  
  Robo_NN.setNumOfNodes(1, rbt_nn_hidden_layer1_nodes_cnt);  
//  Robo_NN.setNumOfNodes(2, rbt_nn_hidden_layer2_nodes_cnt);  
  Robo_NN.setNumOfNodes(2, rbt_nn_output_layer_nodes_cnt);    

  // Initialize an empty NN (allocate memory according to the specified NN size).
  Robo_NN.initEmptyNN();   

  #ifdef MIN_REPORT_MODE
    Serial.println();
    Serial.print(F("RAM after Empty NN created"));
    display_freeram();
  #endif



  // ---------------------
  // Setup Robot's "Brain"
  // ---------------------

  // Set parameters and initialize the "Brain".
  Robo_Brain.setCntXY(rbt_nn_input_layer_nodes_cnt, rbt_nn_output_layer_nodes_cnt);       // set number of elements in data arrays X/V (Same as NN In layer), Y/P(Same as NN Out layer)   
  Robo_Brain.setMotProgGenerator(rbt_mpparam_cnt, rbt_mpsteps_cnt);                       // Set the number of motor program parameters and steps.
  Robo_Brain.setMotProgSelector(rbt_eval_score_thr_min, rbt_eval_score_thr_max, rbt_mpgenatt_cnt);  // Set motor program evaluation thresholds and the generation attempt limit.
  Robo_Brain.setEncMotProgFunction(udef_encMotProg);               // User defined logic
  Robo_Brain.setEncSensorsFunction(udef_encSensors);               // User defined logic
  Robo_Brain.setEncTargetsFunction(udef_encTargets);               // User defined logic
  Robo_Brain.setDecOutputsFunction(udef_decOutputs);               // User defined logic
  Robo_Brain.setEvalPredictionsFunction(udef_evalPredictions);     // User defined logic
  Robo_Brain.setEvalSensorsFunction(udef_evalSensors);             // User defined logic
  Robo_Brain.setGenerateCustomMotProgFunction(udef_generateCustomMotProg);
  Robo_Brain.setPredictionsAreSensorsReadings(false);
  
  Robo_Brain.init(false); // allocate memory and init the "Brain" ("false" argument: pre-defined static data tables to be passed by reference)
  
  Robo_Brain.addNN(&Robo_NN);                           // "Attach" NN to Robo_Brain
  Robo_Brain.addTableS(S, rbt_sensors_cnt);                   // "Attach" static S[][] table
  Robo_Brain.addTableM(M, rbt_mpparam_cnt);             // "Attach" static M[][] table
  Robo_Brain.addTableC(C, rbt_c_cnt);                   // "Attach" static C[][] table

  #ifdef MIN_REPORT_MODE
    Serial.println(F("BRN set"));  
    Robo_Brain.dispBRN();
    Serial.println();
    Serial.print(F("RAM After initialising of BRN"));
    display_freeram();
  #endif


  // ------------------------------------------
  // Load NN weights from EEPROM or Init random
  // ------------------------------------------
  
  // Load NN weights, context neuron data, and statistics from EEPROM.
  #ifdef LOAD_NN_FROM_EEPROM
    
    loadNNFromEEPROM(cnt_obstacle_alerts, cnt_learnings_total);
    
    #ifdef NOT_LOAD_CONTEXT_NEURONES
      // Replace context neuron values with their defaults.
      for(int i = 0; i < Robo_Brain.getCntC(); i++){
        Robo_Brain.setValC(c_init_val, i);
      }
    #endif
  #endif

  // If NN is not loaded from EEPROM
  // - randomize weights
  // - Initialize context neurons with the defined value.
  if(isNNLoadedFromEEPROM == false){

    // init NN weights with random values
    Robo_NN.randomizeWeights(0); 

    // Initialize context neurons with predefined values.
    for(int i = 0; i < Robo_Brain.getCntC(); i++){
      Robo_Brain.setValC(c_init_val, i);
    }
    
    #ifdef MIN_REPORT_MODE
      Serial.println();
      Serial.println(F("New NN: OK")); 
    #endif 
  }
  else{
    #ifdef MIN_REPORT_MODE
      Serial.println();
      Serial.println(F("EEPROM->NN: OK")); 
    #endif
  }


  #ifdef MIN_REPORT_MODE
    Serial.println();    
    Serial.println(F("NN and statistics before start:")); 
    Serial.print(F("Obs#/Tot: ")); 
    Serial.print(cnt_obstacle_alerts); 
    Serial.print(F("/")); 
    Serial.println(cnt_learnings_total);
    
    Robo_NN.disp_NN();
    
    Serial.println();
    Serial.print(F("RAM at setup() end"));
    display_freeram();
  #endif    


  // -----------------
  // Starting sequence
  // -----------------

  #ifdef MIN_REPORT_MODE
    Serial.println();
    Serial.println(F("Go!"));
    Serial.println();
  #endif

  // Wait after sonar is in forward position
  delay(2*rbt_idle_time);

}


void loop() {

// Check for "Start" command received via serial
if(isStarted){

  // -------------------------
  // State machine realisation
  // -------------------------
  
  switch(robo_state){
    
   // ----------------------------
    case EVADE_MANEUVER:{

      #ifdef VIRTUAL_ROBOT
        Serial.println(F("{MNVR}"));
      #endif

      #ifdef VIRTUAL_ROBOT
        // virtual timer data will be used
      #else
        tmr_oft.reset();
        tmr_oft.start();
      #endif
     
      rbt_maneuver(Robo_Brain.getelMpsel(m_row_lms, rbt_motprogstep_idx),    // left motor pwm
                   Robo_Brain.getelMpsel(m_row_rms, rbt_motprogstep_idx),    // right motor pwm
                   Robo_Brain.getelMpsel(m_row_mwt, rbt_motprogstep_idx));   // motors working time

      #ifdef VIRTUAL_ROBOT
        // virtual timer data will be used
      #else
        tmr_oft.stop();
      #endif
      
      // Next State
      robo_state = NN_UPD_INPUT_DATA_MOTPROG_MANEUVER;
          
      break;
    }


    // ----------------------------
    case EVADE_MANEUVER_INIT:{

      #ifdef VIRTUAL_ROBOT
        Serial.println(F("{MNVR_INIT}"));
      #endif

      rbt_motprogstep_idx = 0;
      rbt_motprog_accomplished = false;
      
      // Next State
      robo_state = EVADE_MANEUVER;
                        
      break;
    }


    // ----------------------------
    case EVADE_MANEUVER_UPD_PROGRESS:{

      #ifdef VIRTUAL_ROBOT
        Serial.println(F("{MNVR_UPD_PROGRESS}"));
      #endif

      rbt_motprogstep_idx++;

      if(rbt_motprogstep_idx >= rbt_mpsteps_cnt){
        rbt_motprog_accomplished = true;
        rbt_motprogstep_idx = 0;
      }
      else{
        rbt_motprog_accomplished = false; 
      }

      // Next State
      robo_state = FULL_SCAN;

      break;
    }


    // ----------------------------
    case EVALUATE_SENSORS_DATA:{

      #ifdef VIRTUAL_ROBOT
        // Calc outcome rating
        // !!! Not necessary, for report/debug purposes
        Serial.println(F("{EVAL_SENS_RDS}"));
        //Robo_Brain.dispS();
        eval_score = Robo_Brain.evalActualSensors();
        String valStr = "OUT:";
        valStr.concat(eval_score);
        Serial.println(valStr.c_str());
      #endif

      // Next state
      if(rbt_isFwPathFree()){
        robo_state = SELECT_MOTPROG_MOVE_FW;
      }
      else{

        if(rbt_motprog_accomplished){
          #if defined(RBT_NN_MOTPROG)
            robo_state = SELECT_MOTPROG_BY_RANDOM_SEARCH;  
          #elif defined(RBT_RND_MOTPROG)
            robo_state = SELECT_MOTPROG_RANDOM;  
          #elif defined(RBT_CUST_MOTPROG)
            robo_state = SELECT_MOTPROG_CUSTOM; 
          #elif defined(RBT_BRUTE_MOTPROG)
            robo_state = SELECT_MOTPROG_BY_BRUTE_FORCE; 
          #else
            robo_state = SELECT_MOTPROG_BY_RANDOM_SEARCH;  
          #endif
        }
        else{
          robo_state = EVADE_MANEUVER;
        }        
      }
      
      break;
    }

    
    // ----------------------------
    case FULL_SCAN:{  

      #ifdef VIRTUAL_ROBOT
        Serial.println(F("{FULL_SCAN}"));
      #endif

      // Scan using all sensors (table "S[][]" and rbt_actual_mwt will be updated by this function)
      rbt_fullScan(); 

      #ifdef VIRTUAL_ROBOT
        //Robo_Brain.dispS();
      #endif
     
      // Next state
      // Check tmr_wt (from Version 14)
      if(tmr_wt == 0){        
        // if robot just powered on
        robo_state = NN_UPD_INPUT_DATA_SENSORS;
      }
      else{        
        // if robot already moved
        robo_state = NN_UPD_INPUT_DATA_ACTUAL_MWT;  
      }
       
      break;
    }


    // ----------------------------
    case MOVE_FW:{
      
      // check working time timer while moving forward
      #ifdef VIRTUAL_ROBOT
        Serial.println(F("{MOVE_FW}"));
      #endif
      
      // Next state
      if(millis() - tmr_wt < (unsigned long)rbt_max_working_time){
        
        // does not exceed max working time
        robo_state = QUICK_SCAN;
      }
      else{
        
        // exceed max working time
        robo_state = RESTING;
      }
                
      break;
    }


    // ----------------------------
    case MOVE_FW_INIT:{
      
      #ifdef VIRTUAL_ROBOT
        Serial.println(F("{MOVE_FW_INIT}"));
      #endif

      // Clear the motor program completion flag.
      rbt_motprog_accomplished = false;

      // Restart obstacle free timer
      #ifdef VIRTUAL_ROBOT
        // virtual timer data will be used
      #else
        tmr_oft.reset();
        tmr_oft.start();
      #endif

      // Restart worktime timer
      tmr_wt = millis();

      // Send the program to the motor driver.
      rbt_moveForward();

      // Next state
      robo_state = MOVE_FW;
         
      break;
    }

    // ----------------------------
    case NN_SAVE:{

      #ifdef VIRTUAL_ROBOT
        Serial.println(F("{NN_SAVE}"));
      #endif
      
      // Save NN to EEPROM
      #ifdef SAVE_NN_TO_EEPROM
        saveNNToEEPROM(cnt_obstacle_alerts, cnt_learnings_total);
      #endif

      #ifdef VIRTUAL_ROBOT        
        transmitLearningsCnt();         // Send counters by serial         
        transmitCommandNnLogNextRow();  // Send command to start next row in log table
      #endif

      // Next state
      robo_state = NN_UPD_INPUT_DATA_SENSORS;

      #ifdef VIRTUAL_ROBOT
        //Robo_NN.disp_NN();
      #endif
      
      break;
    }


    // ----------------------------
    case NN_TRAIN:{

      #ifdef VIRTUAL_ROBOT 
        Serial.println(F("{NN_TRAIN}"));
      #endif

      #ifdef RBT_TRAIN_NN
        for(int i = 0; i < rbt_trainings_per_event; i++){
          //2026-12-18
          if(Robo_Brain.checkNnInputIsOk()){
            Robo_Brain.learn();       
            cnt_learnings_total++;
          }
        }
      #else
        // Just propagate
        Robo_Brain.predict();
      #endif
      
      Robo_Brain.copyContNodesToX();

      // Ver 20
      Robo_Brain.decOutputsToP(); // Brain Ver 5

      // Next state
      robo_state = NN_SAVE;

      break;
    }


    // ----------------------------
    case NN_UPD_ESTIMATION_FOR_MPSEL:{

      #ifdef VIRTUAL_ROBOT
        Serial.println(F("{NN_EST_OUTCOME}"));
      #endif

      #ifdef VIRTUAL_ROBOT
        double pred_scr = Robo_Brain.predict();

        Serial.println(F("{EVAL_PREDICTIONS}"));
        String valStr = "ESTIM:";
        valStr.concat(pred_scr);
        Serial.println(valStr.c_str());
       
        transmitNnPredictions();
      
      #endif

      // Next state
      // robo_state = EVADE_MANEUVER_UPD_PROGRESS;
      // Ver 20.1
      robo_state = NN_UPD_TARGET_DATA_SENSORS;
     
      break;
    }

    
    // ----------------------------
    case NN_UPD_INPUT_DATA_ACTUAL_MWT:{

      #ifdef VIRTUAL_ROBOT
        Serial.println(F("{NN_UPD_INP_MWT}"));
      #endif

      // Ver 20
      rbt_encMwtToX(m_row_mwt, rbt_actual_mwt);

      #ifdef VIRTUAL_ROBOT
        transmitCommandToUpdateInitMwt();
      #endif
      
      #ifdef VIRTUAL_ROBOT
        //Robo_Brain.dispX();
      #endif
     
      // Next state
      //robo_state = NN_UPD_TARGET_DATA_SENSORS;
      // Ver 20.1
      robo_state = NN_UPD_ESTIMATION_FOR_MPSEL;  

      break;
    }


    // ----------------------------
    case NN_UPD_INPUT_DATA_MOTPROG_MANEUVER:{

      #ifdef VIRTUAL_ROBOT
        Serial.println(F("{NN_UPD_INP_MNVR}"));
      #endif

      // Ver 20
      Robo_Brain.encMpselToX(rbt_motprogstep_idx);  // But Brain Ver 5

      #ifdef VIRTUAL_ROBOT
        transmitCommandToSaveInitMPG();
      #endif

      #ifdef VIRTUAL_ROBOT
        //Robo_Brain.dispX();
      #endif
      
      // Next state
      //robo_state = NN_UPD_ESTIMATION_FOR_MPSEL;
      // Ver 20.1
      robo_state = EVADE_MANEUVER_UPD_PROGRESS;

      break;
    }


    // ----------------------------
    case NN_UPD_INPUT_DATA_MOTPROG_MOVE_FW:{

      #ifdef VIRTUAL_ROBOT
        Serial.println(F("{NN_UPD_INP_MVFW}"));
      #endif

      // Ver. 20
      //rbt_encMpselToX();
      Robo_Brain.encMpselToX(rbt_motprogstep_idx);  // But Brain Ver 5
                               

      #ifdef VIRTUAL_ROBOT
         transmitCommandToSaveMoveFwMPG();
      #endif

      #ifdef VIRTUAL_ROBOT
        //Robo_Brain.dispX();
      #endif

      // Next state
      robo_state = MOVE_FW_INIT;

      break;
    }


    // ----------------------------
    case NN_UPD_INPUT_DATA_SENSORS:{

      #ifdef VIRTUAL_ROBOT
        Serial.println(F("{NN_UPD_INP_SENS}"));
      #endif

      // Ver 20
      // Scale to activation function min/max of activation function domain
      //udef_encSensorsToX();
      Robo_Brain.encSensorsToX(); // Brain V5
      
      #ifdef VIRTUAL_ROBOT
        transmitCommandToSaveInitSens();
        transmitContextNeurones();
      #endif

      #ifdef VIRTUAL_ROBOT
        //Robo_Brain.dispX();
      #endif

      // Next state
      robo_state = EVALUATE_SENSORS_DATA;

      break;
    }


    // ----------------------------
    case NN_UPD_TARGET_DATA_SENSORS:{

      #ifdef VIRTUAL_ROBOT
        Serial.println(F("{NN_UPD_TGT}"));
      #endif
      
      // Convert sensors readings to NN's target data           
      // Ver 20
      Robo_Brain.encTargetsToY(); // Brain Ver. 5; Callback user defined udef_encTargets()

      #ifdef VIRTUAL_ROBOT
        transmitCommandToSaveResultSens();
        transmitResultClass();
      #endif

      #ifdef VIRTUAL_ROBOT
        //Robo_Brain.dispY();
      #endif
           
      // Next state
      robo_state = NN_TRAIN;

      break;
    }


    // ----------------------------
    case PREP_TO_START:{
      
      // Prepare robot to Start

      #ifdef VIRTUAL_ROBOT
        Serial.println(F("{PREP_START}"));
      #endif
      
      // Reset timers
      tmr_wt = 0;

      #ifdef VIRTUAL_ROBOT
        // virtual timer data will be used
      #else
        tmr_oft.reset();
      #endif

      // Clear sensors readings
      // Ver 20
      Robo_Brain.encSensorsToX(); // Brain Ver 5

      // Copy context neuron values to input array X.
      Robo_Brain.copyContNodesToX();

      // Save the "Move Forward" program and encode it in input array X.
      // (robot is stopped before start)
      Robo_Brain.setelMpsel(M[m_row_lms][BRN_M_COL_MAX], m_row_lms, 0);
      Robo_Brain.setelMpsel(M[m_row_rms][BRN_M_COL_MAX], m_row_rms, 0);
      Robo_Brain.setelMpsel((double)rbt_max_working_time, m_row_mwt, 0);
      // Ver 20
      Robo_Brain.encMpselToX(0);  // But Brain Ver 5

      // Set the motor program status.
      rbt_motprog_accomplished = true;
      
      #ifdef VIRTUAL_ROBOT
        // Send cnt_obstacle_alerts counter info by serial
        transmitObstaclesCnt();
  
        // Send cnt_learnings_total counters info by serial
        transmitLearningsCnt();
      #endif

      // Next state
      robo_state = FULL_SCAN;

      break;
    }


   // ----------------------------
    case QUICK_SCAN:{
      
      // Quick bumpers check and scan in forward direction

      #ifdef VIRTUAL_ROBOT
        Serial.println(F("{QUICK_SCAN}"));
      #endif

      // Next state (may be changed by below checks)
      robo_state = MOVE_FW;
      
      // Check IR bumpers
      if(rbt_quickCheckBumpers() > 0){
        
        // EMERGENCY STOP
        rbt_stopRobot();
                  
        // Next state
        robo_state = STOP_OBST;    

        break;        
      }

      // Check Ultrasonic sensor FW direction
      if(rbt_quickCheckFwDir() < S[s_row_usf][BRN_S_COL_LBD]){
        
        // EMERGENCY STOP
        rbt_stopRobot();
              
        // Next state
        robo_state = STOP_OBST;        

        break;
      }  
  
      break;
    }


    // ----------------------------
    case RESTING:{

      #ifdef VIRTUAL_ROBOT
        Serial.println(F("{REST}"));
      #endif
      
      #ifdef USE_RESTING

        #ifdef VIRTUAL_ROBOT
          // virtual timer data will be used
        #else
          tmr_oft.stop();
        #endif
        
        rbt_takeARestIfNeed();

      #endif

      // Next state
      robo_state = FULL_SCAN;
      
      break;
    }


    // ----------------------------
    case SELECT_MOTPROG_BY_BRUTE_FORCE:{

      #ifdef VIRTUAL_ROBOT
        Serial.println(F("{SEL_MPG_BRUTE}"));
      #endif

      //rbt_candidate_mpg_found = Robo_Brain.proposeMotProgBruteForce();
      Robo_Brain.proposeMotProgBruteForce();

      #ifdef VIRTUAL_ROBOT
        //Robo_Brain.dispMPSEL();
      #endif

      // Next state
      robo_state = EVADE_MANEUVER_INIT;

      break;
    }


    // ----------------------------
    case SELECT_MOTPROG_MOVE_FW:{

      #ifdef VIRTUAL_ROBOT
        Serial.println(F("{SEL_MPG_MVFW}"));
      #endif

      // Save the "Move Forward" motor program in the Brain's MPSEL table.
      Robo_Brain.setelMpsel(M[m_row_lms][BRN_M_COL_MAX], m_row_lms, 0);
      Robo_Brain.setelMpsel(M[m_row_rms][BRN_M_COL_MAX], m_row_rms, 0);
      Robo_Brain.setelMpsel(M[m_row_mwt][BRN_M_COL_MAX], m_row_mwt, 0);

      #ifdef VIRTUAL_ROBOT
        //Robo_Brain.dispMPSEL();
      #endif      

      // Next state
      robo_state = NN_UPD_INPUT_DATA_MOTPROG_MOVE_FW;

      break;
    }


    // ----------------------------
    case SELECT_MOTPROG_BY_RANDOM_SEARCH:{
      
      // Propose a motor program.

      #ifdef VIRTUAL_ROBOT
        Serial.println(F("{SEL_MPG_RND}"));
      #endif

      //rbt_candidate_mpg_found = Robo_Brain.proposeMotProgRandomSearch();
      Robo_Brain.proposeMotProgRandomSearch();

      #ifdef VIRTUAL_ROBOT
        //Robo_Brain.dispMPSEL();
      #endif
     
      robo_state = EVADE_MANEUVER_INIT; 
          
      break;
    }


    case SELECT_MOTPROG_RANDOM:{

      #ifdef VIRTUAL_ROBOT
        Serial.println(F("{SEL_RND_MPG}"));
      #endif

      Robo_Brain.generateRandomMotProg();
      Robo_Brain.copyMpgenToMpsel();
      //rbt_candidate_mpg_found = true;
      
      // Next state
      robo_state = EVADE_MANEUVER_INIT;
      
      break;
    }


    case SELECT_MOTPROG_CUSTOM:{

      #ifdef VIRTUAL_ROBOT
        Serial.println(F("{SEL_RND_CST}"));
      #endif

      Robo_Brain.useCustomMotProg();
      //rbt_candidate_mpg_found = true;
      
      // Next state
      robo_state = EVADE_MANEUVER_INIT;
        
      break;
    }

    // ----------------------------
    case STOP_OBST:{

      #ifdef VIRTUAL_ROBOT 
        Serial.println(F("{STOP}"));
      #endif

      #ifdef VIRTUAL_ROBOT
        // virtual timer data will be used
      #else
        tmr_oft.stop();
      #endif
      
      rbt_stopRobot();

      // Set motprog_accomplished flag and reset counter
      rbt_motprog_accomplished = true;
      rbt_motprogstep_idx = 0;

      // ncrement obstacles counter
      cnt_obstacle_alerts++; 

      #ifdef VIRTUAL_ROBOT 
        // Send counter info by serial
        transmitObstaclesCnt();
      #endif
      
      // Next state
      robo_state = FULL_SCAN;
    
      break;
    }


    // ----------------------------
    default:{

      #ifdef VIRTUAL_ROBOT 
        Serial.println(F("{DEF}"));
      #endif

      // Next state - restart
      robo_state = PREP_TO_START;
      
      break;
    }

  } // end switch

}
else{
  #ifdef VIRTUAL_ROBOT
    // Check whether a "start" message was received.
    commProtocol.receiveARQ();
    isStarted = checkIsStarted();  
  #else
    // Start real robot
    isStarted = true;
  #endif    
} // End if(isStarted)

} // End loop()
