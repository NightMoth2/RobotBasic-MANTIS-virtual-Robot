/*
"BRAINS" FOR ARDUINO ROBOT
Class to integrate NN (neural network) class from "KB_NN_3.h" with Arduino robot

Version 5 - 2026-12-06
1) Main update: User defined functions called via function pointers.
   Functions for feature scaling and generated motor program evaluation can now be defined in the main program.
2) KB_Odometer class used
3) evalNNOut() added
4) generateRandomMotProg() function - MPGEN values explicit convert to int
5) getelO() method added
6) checkNnInputIsOk() added

Version 4.6 - 2026-07-31
 - proposeMotProgBruteForce() algorithm modified.
   Now it is iterative "odometer" (carry) algorithm, idea proposed by github copilot[3]
 - evaluateMpgen() added
 - convertMpgenDataPointsIdxToDataValues() added

Version 4.5 - 2026-07-12
 - void predict() added

Version 4.4 - 2026-07-04
 - proposeMotProgRandomSearch() now returns a bool (true if a good motor program is found).
 - proposeMotProgBruteForce() added

Version 4.3 - 2026-06-11
 - Activation function domain definitions moved to NN class
 - optimized methods that use activation function data

Version 4.2 - 2026-05-30
 - Added BRN_MPP_INTERVALS_CNT parameter:
   generateRandomMotProg() now generates discrete levels rather than continuous values for motor program parameters.
   For example, instead of -250,-249,-248,..., 248, 249, 250 possible values it will generate  -250, -200, -150, -100, -50, 0, 50, 100, 150, 200, 250

Version 4.1 - 2026-04-28
 - Implements arbitrary motor program steps (applied and learned one by one)
 - added one more column to S table
 - re-naming of methods and members
 - code optimisation
 

Version 4.0 - 2026-04-24
 - Implements an arbitrary number of motor program steps (applied and learned in parallel)

Version 3.0 - 2026-04-23
 - Flexible: can be tuned to any number of sensors, motor program parameters, and context neurons.

Version 2.3 - 2026-04-19
 - double evalRawSensData(byte irc, double usf, double usl, double usr);
 - double evalEncSensors(byte data_source);
   instead of only one double evalEncSensors(byte data_source);

Version 2.2 - 2026-04-14
 - Context neuron indexes are stored in an array and managed automatically.

Version 2.1 - 2026-04-12
 - Some changes into constructor

Version 2.0 - 2026-04-07 
 - Realised as class
 
Version 1.0 - 
 - Basic
 
Features
 - Implements storage of sensor readings and their encoding/decoding in NN input/output arrays.
 - Implements evaluation of actual and NN-predicted sensor readings ("outcome rating").
 - Implements multi-step motor program generation, selection, and storage.
 - Implements encoding/decoding of motor program parameters in NN input arrays.
 - Implements a form of recurrent NN behavior by copying "context"/"memory" neuron activations back to the NN input.

Refs
[1] J. L. Elman, “Finding Structure in Time,” Cognitive Science, vol. 14, no. 2, pp. 179–211, Mar. 1990, doi: 10.1207/s15516709cog1402_1.
    Accesed: April 03, 2026. [Online]. Available: 
    https://onlinelibrary.wiley.com/doi/10.1207/s15516709cog1402_1
[2] helasraizam, “Converting two dimensional array to double pointer,” cplusplus.com. Accessed: Apr. 27, 2026. 
    [Online]. Available: https://cplusplus.com/forum/beginner/43003/
[3] https://github.com/copilot/c/63c85496-1bad-4fef-83d7-36db903c479d

 */

#ifndef KB_RBrain_H
#define KB_RBrain_H

#include <Arduino.h>
#include "Mantis_NN.h"
#include "KB_Odometer.h"

// RUN MODE
// #define BRN_DEBUG_MODE
//#define BRN_REPORT_MODE


// ---------------------------------
// Data arrays/tables specifications
// ---------------------------------

// Table S ("Sensors data table") 
#define BRN_S_COL_CNT 8       // number of columns in table (2D array) S;
#define BRN_S_COL_NNIO 0      // Alias for the column holding NN I/O channel indexes for each sensor (indexes into X/V/O/Y).
#define BRN_S_COL_MIN 1       // alias of column that holds sensors min detectable values (according to datasheet);
#define BRN_S_COL_MAX 2       // alias of column that holds sensors max detectable values (according to datasheet);
#define BRN_S_COL_LBD 3       // alias of column that holds lower bounds of acceptable sensors readings;
#define BRN_S_COL_UBD 4       // alias of column that holds upper bounds of acceptable sensors readings;
#define BRN_S_COL_WGT 5       // alias of column that holds "weights" or "importance scores" of corresponding sensors (used to score environment conditions);
#define BRN_S_COL_REC 6       // Alias for the column holding actual sensor readings.
#define BRN_S_COL_VRT 7       // Alias for the column holding temporary/virtual sensor readings.

// Table M ("Motor program settings table")
#define BRN_M_COL_CNT 3       // number of columns in table (2D array) M;
#define BRN_M_COL_NNIO 0      // Alias for the column holding NN I/O channel indexes for motor program parameters (indexes into X/V).
#define BRN_M_COL_MIN 1       // Alias for the column holding minimum allowed motor program parameter values.
#define BRN_M_COL_MAX 2       // Alias for the column holding maximum allowed motor program parameter values.

// Table C ("Context neurons table")
#define BRN_C_COL_CNT 3       // number of columns in table (2D array) C
#define BRN_C_COL_NNIO 0      // Alias for the column holding NN I/O channel indexes for context neuron activations (indexes into X/V).
#define BRN_C_COL_IDL 1       // Alias for the column holding the NN layer index of a context neuron.
#define BRN_C_COL_IDN 2       // Alias for the column holding the node index of a context neuron within its layer.

// IDs of data arrays/tables
#define BRN_X_ID 0            // id of array X
#define BRN_O_ID 1            // ID of the NN output-layer node array
#define BRN_Y_ID 2            // id of array Y
#define BRN_V_ID 3            // id of array V
#define BRN_S_ID 4            // id of table S
#define BRN_M_ID 5            // id of table M
#define BRN_C_ID 6            // id of table C
#define BRN_MPGEN_ID 7        // id of table MPGEN
#define BRN_MPSEL_ID 8        // id of table MPSEL
#define BRN_P_ID 9


// ------------------------
// MOTOR PROGRAM GENERATOR
// ------------------------
#define BRN_MPP_INTERVALS_CNT 5    // Divides each motor program parameter range into intervals, creating BRN_MPP_INTERVALS_CNT + 1 points.
#define BRN_BRUTE_MPGEN_COMB_STEP_SIZE 1  // step size for combinations to check motor program
                                

class RBrain
{
  private:

    // NN
    NN* brNN;           // pointer to NN (Neural net) object
    
    // NN's In/Out data
    double* X;          // array X[x_cnt] for encoded actual NN inputs (x_cnt must be the same as number of NN inputs)
    double* V;          // array V[x_cnt] for encoded virtual NN inputs (x_cnt must be the same as number of NN inputs)
    double* Y;          // array Y[y_cnt] for encoded NN targets (y_cnt must be the same as number of NN outputs)
    double* P;          // array P[y_cnt] for decoded NN outputs (y_cnt must be the same as number of NN outputs)
    byte x_cnt;         // number of elements in arrays X, V (= number of NN inputs).
    byte y_cnt;         // number of elements in arrays Y, P (= number of NN outputs).

    // Motor program generator/selector tables
    int** MPGEN;        // table MPGEN[mpp_cnt][mps_cnt] for temporary generated motor programs. Dynamically allocated.
    int** MPSEL;        // Table MPSEL[mpp_cnt][mps_cnt] for the selected motor program. Dynamically allocated.
    
    // Reference/Data tables
    double** S;         // table S[s_cnt][BRN_S_COL_CNT] for sensors data and metadata. Dynamic or static passed by pointer.
    int** M;            // Table M[mpp_cnt][BRN_M_COL_CNT] motor program metadata; dynamically allocated or attached by pointer.
    byte** C;           // Table C[c_cnt][BRN_C_COL_CNT] context neuron metadata; dynamically allocated or attached by pointer.
    byte s_cnt;         // number of rows in table S / number of sensor inputs
    byte c_cnt;         // Number of rows in table C / number of context neurons
    byte mpp_cnt;       // number of rows in tables M, MPGEN and MPSEL / number of motor program parameters
    byte mps_cnt;       // number of columns in tables MPGEN and MPSEL / number of motor program steps
    
    // Whether to allocate data tables S, M and C.
    bool allocateRefTables;   // true/false; If false - S, M and C must be static arrays passed by pointer.                             
       
    // Motor program selector parameters
    double eval_score_thr_min;     // Threshold value for a candidate motor program
    double eval_score_thr_max;     // Threshold value for a selected motor program
    int att_cnt;                    // number of attempts to select randomly generated motor program

    // Ver 5
    // User defined functions passed by function pointers
    void (*fptr_encMotProg)(byte, byte, byte);  // Encode a motor program into NN I/O arrays (source array ID, target array ID, motor program step)
    void (*fptr_encSensors)(byte, byte);        // Encode sensor readings into NN I/O arrays (source array ID, target array ID)
    void (*fptr_encTargets)(byte, byte);        // Encode targets into NN I/O arrays (source array ID, target array ID)
    void (*fptr_decOutputs)(byte, byte);        // Decode NN outputs into a data array (target array ID, column ID)
    double (*fptr_evalPredictions)();           // Score NN predictions
    double (*fptr_evalSensors)(byte);           // Score sensors data (Args: source array id) 
    void (*fptr_generateCustomMotProg)();        // Generate a custom motor program

    bool predictionsAreSensorsReadings;         // Does NN try to predict sensors readings
    
  public:
  
    // Constructors, destructors
    // -------------------------
    RBrain();               // Default constructor
    ~RBrain();              // Destructor


    // Initialisation
    // --------------
    void init(bool allocateRefTables);    // allocateRefTables controls whether reference tables S, M, and C are allocated dynamically.
                                          // If false, attach static arrays using the corresponding addTable method.
    
    // Settings BEFORE Initialisation init()
    // -------------------------------------
    void setCntXY(byte x_cnt, byte y_cnt);                            
    void setMotProgSelector(double thr1, double thr2, int att_cnt);
    // Optional, use if S, M, C arrays are dynamic, allocateRefTables == true:
    void setCntS(byte s_cnt);                                         
    void setMotProgGenerator(byte mpp_cnt, byte mps_cnt);                         
    void setCntC(byte c_cnt);                                           
    
    // Ver 5 
    // Save pointers to user defined functions
    void setEncMotProgFunction(void (*f)(byte, byte, byte));
    void setEncSensorsFunction(void (*f)(byte, byte));
    void setEncTargetsFunction(void (*f)(byte, byte));
    void setDecOutputsFunction(void (*f)(byte, byte));
    void setEvalPredictionsFunction(double (*f)());
    void setEvalSensorsFunction(double (*f)(byte));    
    void setGenerateCustomMotProgFunction(void (*f)());
    
    void setPredictionsAreSensorsReadings(bool val);
    
    // settings AFTER Initialisation init()
    // ------------------------------------
    void addNN(NN* ptrNN);                                      // attach Neural Network object
    // Optional use if S, M, C arrays are static, allocateRefTables == false:
    void addTableS(double arr[][BRN_S_COL_CNT], byte s_cnt);    // attach static 2D array S 
    void addTableM(int arr[][BRN_M_COL_CNT], byte mpp_cnt);     // attach static 2D array M 
    void addTableC(byte arr[][BRN_C_COL_CNT], byte c_cnt);      // attach static 2D array C 
    
       
    // Getters and Setters
    // -------------------
    double getelX(byte n);                        // Get X[n]
    void setelX(double x, byte n);                // Set X[n] = x
    
    double getelY(byte n);                        // Get Y[n]
    void setelY(double y, byte n);                // Set Y[n] = y

    double getelP(byte n);                        // Get P[n]
    void setelP(double p, byte n);                // Set P[n] = p

    double getelO(byte n);                        // Get brNN's output layer n-th node activation value O[n]

    double getelS(byte row, byte col);            // Get S[row][col]
    void setelS(double val, byte row, byte col);  // Set S[row][col] = val
    double getRecS(byte s_idx);                   // Get actual sensor record from table S (S[s_idx][BRN_S_COL_REC])
    void setRecS(double val, byte s_idx);         // Set actual sensor record in table (S[s_idx][BRN_S_COL_REC] = val)

    double getelM(byte row, byte col);            // Get M[row][col]
    void setelM(double val, byte row, byte col);  // Set M[row][col] = val
   
    byte getCntC();                               // Get the number of context neurons
    byte getNnIORefC(byte c_idx);                 // Get the context neuron's index in NN input/output arrays
    double getValC(byte c_idx);                   // Get a context neuron's activation value
    void setValC(double val, byte c_idx);         // Set a context neuron's activation value

    int getelMpsel(byte mpp_idx, byte mps_idx);              // Get the value of parameter mpp_idx at step mps_idx in MPSEL
    void setelMpsel(double val, byte mpp_idx, byte mps_idx); // Set the value of parameter mpp_idx at step mps_idx in MPSEL

    double getArrEl(byte arr_id, byte row, byte col);           // Get value of element in any array by arr_id
    void setArrEl(byte arr_id, byte row, byte col, double val); // Set value of element in any array by arr_id


    // Updating rows in reference/data tables
    // --------------------------------------
    void fillRowS(byte s_idx, byte nnio_ref, double min_val, double max_val, 
                  double lbd_val, double ubd_val, double wgt_val,
                  double rec_val, double vrt_val);                              // fill a row in table S
    void fillRowM(byte mpp_idx, byte nnio_ref, int min_val, int max_val);       // fill a row in table M
    void fillRowC(byte c_idx, byte nnio_ref, byte l_idx, byte n_idx);           // fill a row in table C


    // Math
    // ----
    double mapVal(double x, double x_min, double x_max, double y_min, double y_max);  // mapping for doubles


    // Data conditioning/encoding/decoding/copying into/from NN's input/output arrays (X, V, Y...)
    // -------------------------------------------------------------------------------------------
    // Arbitrary values
   
    // Sensors
    //void encSensRdsToNnIOArr(byte dest_arr_id);   // Encode actual sensor records from table S into an arbitrary NN input/output array.
    void encSensorsToX();                           // Encode actual sensor readings from table S into X using fptr_encSensors.
    void encSensorsToY();                           // Encode actual sensor readings from table S into Y using fptr_encSensors.
    // Ver 5
    void encTargetsToY();                           // Encode targets into Y using fptr_encTargets.
    void decOutputsToP();
    void copyPredictionsToActS();
    void copyPredictionsToVrtS();
   
    // Motor program
    void encMpselToX(byte mps_idx);              // Encode all MPSEL motor program parameters for step mps_idx into X using fptr_encMotProg.
    void copyMpgenToMpsel();                     // Copy values from table MPGEN into MPSEL.

    // Context neurons
    void copyContNodesToNnInpLayer();  // Copy context neuron activations into the corresponding neurons in the NN input layer.
    void copyContNodesToX();            // Copy context neuron activations into the corresponding cells of X.
    void copyContNodesToV();            // Copy context neuron activations into the corresponding cells of V.
    
    // Other
    void copyYtoX();                   // Copy values from Y into the corresponding elements of X.
    
    
    // Core
    // ----
    // Methods marked with [!!!] define the robot's behavior; change their logic to change that behavior.
    double evalActualSensors();                   // Evaluate raw sensor data in table S using fptr_evalSensors.
    double evalEncSensors(byte src_arr_id);       // Evaluate encoded sensor data in the specified NN input/output array.
    double evalMpgen();                           // Evaluate a generated motor program using the configured callbacks.
    void generateRandomMotProg();                 // [!!!] Generate a random motor program.
    void useCustomMotProg();
    bool proposeMotProgRandomSearch();            // Select a motor program by random search, limited by att_cnt.
    bool proposeMotProgBruteForce();              // Select a motor program by checking every parameter combination.
    void learn();                                 // Train the NN using data in X and Y; decode outputs with fptr_decOutputs.
    double predict();                             // Run the NN once with X and evaluate predictions using the configured callbacks.

    void convertMpgenDataPointsIdxToDataValues(); // Convert parameter data-point indexes into values when generating motor programs.
    bool checkNnInputIsOk();                      // Check NN inputs before training to avoid values such as NaN.

    // Disp
    // ----
    void dispNN();                          // display NN
    void dispX();                           // display 1D array X
    void dispV();                           // display 1D array V
    void dispY();                           // display 1D array Y
    void dispS();                           // display 2D array S
    void dispM();                           // display 2D array M
    void dispC();                           // display 2D array C
    void dispMPGEN();                       // display 2D array MPGEN
    void dispMPSEL();                       // display 2D array MPSEL
    void dispBRN();                         // display all Brain's data + arrays
     
};


#endif
