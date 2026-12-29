#include "KB_RBrain.h"
#include <Arduino.h>


// Default constructor
// -----------------------------------------------------------------------------------------------------------------------
RBrain::RBrain(){
  
  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::Default constructor start"));
  #endif

  // NN 
  brNN = NULL;
  // Data arrays (Inputs to NN)
  X = NULL;
  V = NULL;
  Y = NULL;
  P = NULL; // Ver 5
  // Data tables
  S = NULL;           
  M = NULL;           
  C = NULL;           
  // Motor program
  MPGEN = NULL;       
  MPSEL = NULL;

  // Data tables related
  allocateRefTables = false;

  // NN inputs related
  x_cnt = 0;     
  y_cnt = 0;    

  // Sensors related
  s_cnt = 0;       
     
  // Motor program generator parameters
  mps_cnt = 0;     
  mpp_cnt = 0;       

  // Motor program selector parameters
  eval_score_thr_min = 0;     
  eval_score_thr_max = 0;     
  att_cnt = 0;                 

  // Context neuron data
  c_cnt = 0;   

  // Ver 5
  // function pointers (pointers to user defined functions)
  fptr_encMotProg = NULL;
  fptr_encSensors = NULL;
  fptr_encTargets = NULL; 
  fptr_decOutputs = NULL; 
  fptr_evalPredictions = NULL;
  fptr_evalSensors = NULL;
  fptr_generateCustomMotProg = NULL;
  
  predictionsAreSensorsReadings = false;
}


// Destructor
// -----------------------------------------------------------------------------------------------------------------------
RBrain::~RBrain(){
  
  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::Destructor start"));
  #endif

  // delete 1D arrays
  delete[] X;
  delete[] V;
  delete[] Y;
  delete[] P; // Ver 5

  // If 2D data arrays was dynamically allocated by RBrain
  // Deallocate 2D arrays
  if(allocateRefTables){
        
    // delete 2D array S
    if(s_cnt > 0){
      for(byte i = 0; i < s_cnt; i++){
        delete[] S[i]; 
      }
      delete[] S;     
    }
    else{
      delete S;
    }

    // delete 2D array M
    if(mpp_cnt > 0){
      for(byte i = 0; i < mpp_cnt; i++){
        delete[] M[i]; 
      }
      delete[] M;     
    }
    else{
      delete M;
    }

    // delete 2D array C
    if(c_cnt > 0){
      for(byte i = 0; i < c_cnt; i++){
        delete[] C[i]; 
      }
      delete[] C;     
    }
    else{
      delete C;
    }
  }
  else{
    // Clear pointers to static arrays
    S = NULL;
    M = NULL;
    C = NULL;
  } //end if(allocateRefTables)

  // delete 2D arrays MPGEN and MPSEL
  if(mps_cnt > 0){
    
    for(byte i = 0; i < mps_cnt; i++){
      delete[] MPGEN[i]; 
      delete[] MPSEL[i]; 
    }
    delete[] MPGEN;
    delete[] MPSEL;       
  }
  else{
    delete MPGEN;
    delete MPSEL;
  }
  
  // Clear pointer to NN object
  brNN = NULL;

  // Ver 5
  // Clear pointers to functions
  fptr_encMotProg = NULL;
  fptr_encSensors = NULL;
  fptr_encTargets = NULL; 
  fptr_decOutputs = NULL; 
  fptr_evalPredictions = NULL;
  fptr_evalSensors = NULL;
  fptr_generateCustomMotProg = NULL;
}


// -----------------------------------------------------------------------------------------------------------------------
// init/setup
// -----------------------------------------------------------------------------------------------------------------------
void RBrain::init(bool allocateRefTables){
  
  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::init() start"));
  #endif

  this->allocateRefTables = allocateRefTables;
  
  // Allocate memory for 1D dynamic arrays
  X = new double[x_cnt];
  V = new double[x_cnt];
  Y = new double[y_cnt];
  P = new double[y_cnt];

  //init 1D dynamic arrays
  for(byte i = 0; i < x_cnt; i++){
    X[i] = 0.0;
    V[i] = 0.0;
  }

  for(byte i = 0; i < y_cnt; i++){
    Y[i] = 0.0;
    P[i] = 0.0;
  }

  // If 2D data arrays was to be dynamically allocated here
  if(allocateRefTables){
    
    // Allocate 2D array S and init it elements with zeros
    if(s_cnt > 0){
      
      S = new double*[s_cnt];
      
      for(byte i = 0; i < s_cnt; i++){
        S[i] = new double[BRN_S_COL_CNT];
      }

      for(byte i = 0; i < s_cnt; i++){        
        for(byte j = 0; j < BRN_S_COL_CNT; j++){
          S[i][j] = 0.0;
        }
      }    
    }
    else{
      S = NULL;    
    }

    // Allocate 2D array M and init it elements with zeros
    if(mpp_cnt > 0){
      
      M = new int*[mpp_cnt];
      
      for(byte i = 0; i < mpp_cnt; i++){
        M[i] = new int[BRN_M_COL_CNT];
      }

      for(byte i = 0; i < mpp_cnt; i++){
        for(byte j = 0; j < BRN_M_COL_CNT; j++){
          M[i][j] = 0;
        }
      }    
    }
    else{
      M = NULL;    
    }

    // Allocate 2D array M and init it elements with zeros
    if(c_cnt > 0){
      
      C = new byte*[c_cnt];
      for(byte i = 0; i < c_cnt; i++){
        C[i] = new byte[BRN_C_COL_CNT];
      }

      for(byte i = 0; i < c_cnt; i++){
        for(byte j = 0; j < BRN_C_COL_CNT; j++){
          C[i][j] = 0;
        }
      }    
    }
    else{
      C = NULL;    
    }
  }
  else{
    // Keep pointers cleared; they will be initialized by other methods.
    S = NULL;
    M = NULL;
    C = NULL;
  } // end if(allocateRefTables)
                       
  
  // Allocate 2D array MPGEN and init it elements with zeros
  if(mpp_cnt > 0){
    
    MPGEN = new int*[mpp_cnt];
    
    for(byte i = 0; i < mpp_cnt; i++){
      MPGEN[i] = new int[mps_cnt];
    }

    for(byte i = 0; i < mpp_cnt; i++){
      for(byte j = 0; j < mps_cnt; j++){
        MPGEN[i][j] = 0;
      }
    }    
  }
  else{
    MPGEN = NULL;    
  }
      
  // Allocate 2D array MPSEL and init it elements with zeros
  if(mpp_cnt > 0){
    
    MPSEL = new int*[mpp_cnt];
    
    for(byte i = 0; i < mpp_cnt; i++){
      MPSEL[i] = new int[mps_cnt];
    }

    for(byte i = 0; i < mpp_cnt; i++){
      for(byte j = 0; j < mps_cnt; j++){
        MPSEL[i][j] = 0;
      }
    }    
  }
  else{
    MPSEL = NULL;    
  }
}


// -----------------------------------------------------------------------------------------------------------------------
// Settings BEFORE initialization with init().
// -----------------------------------------------------------------------------------------------------------------------
void RBrain::setCntXY(byte x_cnt, byte y_cnt){
  
  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::setCntXY() start"));
  #endif
  
  this->x_cnt = x_cnt;
  this->y_cnt = y_cnt;

  #ifdef BRN_DEBUG_MODE
    Serial.print(F("this->x_cnt = "));
    Serial.print(this->x_cnt);
    Serial.print(F("; this->y_cnt = "));
    Serial.println(this->y_cnt);
  #endif
}


// -----------------------------------------------------------------------------------------------------------------------
void RBrain::setCntS(byte s_cnt){
  
  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::setCntS() start"));
  #endif
  
  this->s_cnt = s_cnt;

  #ifdef BRN_DEBUG_MODE
    Serial.print(F("this->s_cnt = "));
    Serial.println(this->s_cnt);
  #endif
}


// -----------------------------------------------------------------------------------------------------------------------
void RBrain::setMotProgGenerator(byte mpp_cnt, byte mps_cnt)
{ 
  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::setMotProgGenerator() start"));
  #endif
  
  this->mpp_cnt = mpp_cnt;
  this->mps_cnt = mps_cnt;

  #ifdef BRN_DEBUG_MODE
    Serial.print(F("this->mpp_cnt = "));
    Serial.print(this->mpp_cnt);
    Serial.print(F("; this->mps_cnt = "));
    Serial.println(this->mps_cnt);
  #endif
}


// -----------------------------------------------------------------------------------------------------------------------
void RBrain::setMotProgSelector(double thr1, double thr2, int att_cnt){

  // Arguments:
  //  - thr1 - first outcome-rating threshold (save a motor program if its predicted rating exceeds this threshold)
  //  - thr2 - second outcome-rating threshold (select a motor program if its predicted environment rating exceeds this threshold)
  //  - att_cnt - number of attempts to generate a motor program
 
  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::setMotProgSelector() start"));
  #endif
  
  this->eval_score_thr_min = thr1;
  this->eval_score_thr_max = thr2;
  this->att_cnt = att_cnt;

  #ifdef BRN_DEBUG_MODE
    Serial.print(F("this->eval_score_thr_min = "));
    Serial.print(this->eval_score_thr_min);
    Serial.print(F("; this->eval_score_thr_max = "));
    Serial.print(this->eval_score_thr_max);
    Serial.print(F("; this->att_cnt = "));
    Serial.println(this->att_cnt);
  #endif
}


// -----------------------------------------------------------------------------------------------------------------------
void RBrain::setCntC(byte c_cnt){
    
  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::setCntC() start"));
  #endif
  
  this->c_cnt = c_cnt;

  #ifdef BRN_DEBUG_MODE
    Serial.print(F("this->c_cnt = "));
    Serial.println(this->c_cnt);
  #endif
}


// -----------------------------------------------------------------------------------------------------------------------
void RBrain::setEncMotProgFunction(void (*f)(byte, byte, byte)){

  fptr_encMotProg = f;
}

void RBrain::setEncSensorsFunction(void (*f)(byte, byte)){

  fptr_encSensors = f;
}

void RBrain::setEncTargetsFunction(void (*f)(byte, byte)){

  fptr_encTargets = f;
}

void RBrain::setDecOutputsFunction(void (*f)(byte, byte)){

  fptr_decOutputs = f;
}


void RBrain::setEvalPredictionsFunction(double (*f)()){

  fptr_evalPredictions = f;
}

void RBrain::setEvalSensorsFunction(double (*f)(byte)){

  fptr_evalSensors = f;
}

void RBrain::setGenerateCustomMotProgFunction(void (*f)()){

  fptr_generateCustomMotProg = f;
}

// -----------------------------------------------------------------------------------------------------------------------
void RBrain::setPredictionsAreSensorsReadings(bool val){

  predictionsAreSensorsReadings = val;
}


// -----------------------------------------------------------------------------------------------------------------------
// Settings AFTER Initialisation init()
// -----------------------------------------------------------------------------------------------------------------------
void RBrain::addNN(NN* ptrNN){
 
  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::addNN() start"));
  #endif
  
  // pointer to NN
  brNN = ptrNN;
}


// -----------------------------------------------------------------------------------------------------------------------
void RBrain::addTableS(double arr[][BRN_S_COL_CNT], byte s_cnt){
  
  // Description:
  //  - Attaches external table S (if table S was not allocated during RBrain object initialisation)
  //
  // Purpose/Function:
  //  - Save the addresses of arr[][] rows in the pointer array S
  //  - Save the number of rows
  //
  // Arguments:
  //  - arr[][BRN_S_COL_CNT] - external table S
  //  - s_cnt - number of rows
  
  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::addTableS() start"));
  #endif
  
  this->s_cnt = s_cnt; 
  
  S = new double*[s_cnt];     // Array of pointers

  // for each pointer in the array
  for(byte row = 0; row < s_cnt; row++){
    // Initialize it with the address of the first element in the static array row.
    S[row] = &arr[row][0];
  }
}


// -----------------------------------------------------------------------------------------------------------------------
void RBrain::addTableM(int arr[][BRN_M_COL_CNT], byte mpp_cnt){
  
  // Description:
  //  - Attaches external table M (if own table M was not allocated during RBrain object initialisation)
  //
  // Purpose/Function:
  //  - Save the addresses of arr[][] rows in the pointer array M
  //  - Save the number of rows
  //
  // Arguments:
  //  - arr[][BRN_M_COL_CNT] - external table M
  //  - mpp_cnt - number of rows
  
  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::addTableM() start"));
  #endif

  this->mpp_cnt = mpp_cnt; 

  M = new int*[mpp_cnt];    // Array of pointers

  // for each pointer in the array
  for(byte row = 0; row < mpp_cnt; row++){
    // Initialize it with the address of the first element in the static array row.
    M[row] = &arr[row][0];
  }
}


// -----------------------------------------------------------------------------------------------------------------------
void RBrain::addTableC(byte arr[][BRN_C_COL_CNT], byte c_cnt){
  
  // Description:
  //  - Attaches external table C (if own table C was not allocated during RBrain object initialisation)
  //
  // Purpose/Function:
  //  - Save the addresses of arr[][] rows in the pointer array C
  //  - Save the number of rows
  //
  // Arguments:
  //  - arr[][BRN_C_COL_CNT] - external table C
  //  - c_cnt - number of rows
  
  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::addTableC() start"));
  #endif
  
  this->c_cnt = c_cnt;  // Array of pointers
  
  C = new byte*[c_cnt];
  
  // for each pointer in the array
  for(byte row = 0; row < c_cnt; row++){
    // Initialize it with the address of the first element in the static array row.
    C[row] = &arr[row][0];
  }
}


// -----------------------------------------------------------------------------------------------------------------------
void RBrain::fillRowS(byte s_idx, byte nnio_ref, 
                      double min_val, double max_val, 
                      double lbd_val, double ubd_val, double wgt_val, 
                      double rec_val, double vrt_val)
{
  // Description:
  //  - Fill row #s_idx in table S
  
  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::fillRowS() start"));
  #endif

  // if row index is in range
  if((s_idx >= 0) && (s_idx < s_cnt)){
    S[s_idx][BRN_S_COL_NNIO] = (double)nnio_ref;
    S[s_idx][BRN_S_COL_MIN] = min_val;
    S[s_idx][BRN_S_COL_MAX] = max_val;
    S[s_idx][BRN_S_COL_LBD] = lbd_val;
    S[s_idx][BRN_S_COL_UBD] = ubd_val;
    S[s_idx][BRN_S_COL_WGT] = wgt_val;
    S[s_idx][BRN_S_COL_REC] = rec_val;
    S[s_idx][BRN_S_COL_VRT] = vrt_val;
  }

  #ifdef BRN_DEBUG_MODE
    Serial.print(F("Sensor input #"));
    Serial.println(s_idx);
    RBrain::dispS();
  #endif
}


// -----------------------------------------------------------------------------------------------------------------------
void RBrain::fillRowM(byte mpp_idx, byte nnio_ref, int min_val, int max_val){
  
  // Description:
  //  - Fill row #mpp_idx in table M

  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::fillRowM() start"));
  #endif

  // if row index is in range
  if((mpp_idx >= 0) && (mpp_idx < mpp_cnt)){
    M[mpp_idx][BRN_M_COL_NNIO] = nnio_ref;
    M[mpp_idx][BRN_M_COL_MIN] = min_val;
    M[mpp_idx][BRN_M_COL_MAX] = max_val;
  }

  #ifdef BRN_DEBUG_MODE
    Serial.print(F("Motor programm paramente #"));
    Serial.print(mpp_idx);
    RBrain::dispM();
  #endif
}
    

// -----------------------------------------------------------------------------------------------------------------------
void RBrain::fillRowC(byte c_idx, byte nnio_ref, byte l_idx, byte n_idx){
  
  // Description:
  //  - Fill row #c_idx in table C
  
  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::fillRowC() start"));
  #endif

  // if row index is in range
  if((c_idx >= 0) && (c_idx < c_cnt)){
    C[c_idx][BRN_C_COL_NNIO] = nnio_ref;
    C[c_idx][BRN_C_COL_IDL] = l_idx;
    C[c_idx][BRN_C_COL_IDN] = n_idx;   
  }

  #ifdef BRN_DEBUG_MODE
    Serial.print(F("Context neuron #"));
    Serial.println(c_idx);
    RBrain::dispC();
  #endif  
}


// -----------------------------------------------------------------------------------------------------------------------
// Getters / Setters
// -----------------------------------------------------------------------------------------------------------------------
double RBrain::getelX(byte n){
  return X[n];
}

void RBrain::setelX(double x, byte n){
  X[n] = x;
}


// -----------------------------------------------------------------------------------------------------------------------
double RBrain::getelY(byte n){
  return Y[n];
}

void RBrain::setelY(double y, byte n){
  Y[n] = y;
}

// -----------------------------------------------------------------------------------------------------------------------
double RBrain::getelP(byte n){
  return P[n];
}

void RBrain::setelP(double p, byte n){
  P[n] = p;
}


// -----------------------------------------------------------------------------------------------------------------------
double RBrain::getelO(byte n){

  return brNN->getOut(n);
}


// -----------------------------------------------------------------------------------------------------------------------
double RBrain::getelS(byte row, byte col){
  return S[row][col];
}

void RBrain::setelS(double val, byte row, byte col){
  S[row][col] = val;
}

double RBrain::getRecS(byte s_idx){
  return S[s_idx][BRN_S_COL_REC];
}

void RBrain::setRecS(double val, byte s_idx){
  S[s_idx][BRN_S_COL_REC] = val;
}


// -----------------------------------------------------------------------------------------------------------------------
double RBrain::getelM(byte row, byte col){
  return M[row][col];
}

void RBrain::setelM(double val, byte row, byte col){
  M[row][col] = val;
}


// -----------------------------------------------------------------------------------------------------------------------
byte RBrain::getCntC(){
  return c_cnt;
}

byte RBrain::getNnIORefC(byte c_idx){
  return C[c_idx][BRN_C_COL_NNIO];
}

double RBrain::getValC(byte c_idx){
  return brNN->getA(C[c_idx][BRN_C_COL_IDL], C[c_idx][BRN_C_COL_IDN]);
}

void RBrain::setValC(double val, byte c_idx){
  brNN->setA(val, C[c_idx][BRN_C_COL_IDL], C[c_idx][BRN_C_COL_IDN]);
}


// -----------------------------------------------------------------------------------------------------------------------
int RBrain::getelMpsel(byte mpp_idx, byte mps_idx){
  return MPSEL[mpp_idx][mps_idx];
}

void RBrain::setelMpsel(double val, byte mpp_idx, byte mps_idx){
  MPSEL[mpp_idx][mps_idx] = val;
}

// -----------------------------------------------------------------------------------------------------------------------
double RBrain::getArrEl(byte arr_id, byte row, byte col){

  double return_val = 0;

  switch(arr_id){

    case BRN_X_ID:{

      return_val = X[row];
      break;
    }

    case BRN_O_ID:{

      return_val = brNN->getOut(row);
      break;
    }

    case BRN_Y_ID:{

      return_val = Y[row];
      break;
    }   

    case BRN_P_ID:{

      return_val = P[row];
      break;
    }   

    case BRN_V_ID:{

      return_val = V[row];
      break;
    }

    case BRN_S_ID:{

      return_val = S[row][col];
      break;
    }

    case BRN_M_ID:{

      return_val = M[row][col];
      break;
    }

    case BRN_C_ID:{

      return_val = C[row][col];
      break;
    }  

    case BRN_MPGEN_ID:{

      return_val = MPGEN[row][col];
      break;
    }

    case BRN_MPSEL_ID:{

      return_val = MPSEL[row][col];
      break;
    }

    default:{

      break;                  
    }
    
  }

  return return_val;
}

void RBrain::setArrEl(byte arr_id, byte row, byte col, double val){

  switch(arr_id){

    case BRN_X_ID:{

      X[row] = val;
      break;
    }

    case BRN_O_ID:{

      // do nothing
      break;
    }

    case BRN_Y_ID:{

      Y[row] = val;
      break;
    } 

    case BRN_P_ID:{

      P[row] = val;
      break;
    }           

    case BRN_V_ID:{

      V[row] = val;
      break;
    }

    case BRN_S_ID:{

      S[row][col] = val;
      break;
    }

    case BRN_M_ID:{

      M[row][col] = val;
      break;
    }

    case BRN_C_ID:{

      C[row][col] = val;
      break;
    }  

    case BRN_MPGEN_ID:{

      MPGEN[row][col] = val;
      break;
    }

    case BRN_MPSEL_ID:{

      MPSEL[row][col] = val;
      break;
    }

    default:{

      break;                  
    }    
  }
  
}


// -----------------------------------------------------------------------------------------------------------------------
// Math
// -----------------------------------------------------------------------------------------------------------------------    
double RBrain::mapVal(double x, double x_min, double x_max, double y_min, double y_max){
 
 // same as Arduino map() function, but for double type 
 // Formula here:
 // https://docs.arduino.cc/language-reference/en/functions/math/map/

  return (x - x_min) * (y_max - y_min) / (x_max - x_min) + y_min;
}


// ----------------------------------------------------------------------------------------------------------------------- 
// Data conditioning and encoding/decoding
// -----------------------------------------------------------------------------------------------------------------------  


// -----------------------------------------------------------------------------------------------------------------------    
// Core
// -----------------------------------------------------------------------------------------------------------------------    



// -----------------------------------------------------------------------------------------------------------------------  
double RBrain::evalEncSensors(byte src_arr_id){

  // Description:
  //  - Calculate outcome rating score using encoded values of sensor's readings tored in one of NN's in/out data arrays
  //    - decode values into virt/temp sensors readings column in table S
  //    - apply BRN_MPP_INTERVALS_CNT() function for values in virt/temp sensors readings column in table S
  //
  // Arguments:
  //  - src_arr_id - id of source array with encoded sensors readings
  //
  // Return:
  //  - outcome rating score

  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::evalEncSensors() start"));
  #endif

  // Ver 5 
  RBrain::fptr_decOutputs(BRN_S_ID, BRN_S_COL_VRT);

  return RBrain::fptr_evalSensors(BRN_S_COL_VRT);
}


// -----------------------------------------------------------------------------------------------------------------------    
double RBrain::evalActualSensors(){
  
  // Description:
  //  - Calculate the outcome-rating score for actual sensor readings stored in table S.
  //
  // Arguments:
  //  - src_arr_id - id of source array with encoded sensors readings
  //
  // Return:
  //  - outcome rating score
  
  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::evalActualSensors() start"));
  #endif

  // Ver 5
  return RBrain::fptr_evalSensors(BRN_S_COL_REC);
}

// -----------------------------------------------------------------------------------------------------------------------    
void RBrain::generateRandomMotProg(){
  
  // Description:
  //  - Motor program generator
  //
  // Purpose/Function:
  //  - Randomly generates a motor program according to table M and saves it in table MPGEN.
  //    It can also generate a multi-step motor program.

  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::generateRandomMotProg() start"));
  #endif
  
  // Copilot comment: Reseeding on every generation can repeat candidate sequences when calls occur within the same millisecond.
  // 2026-12-26 FIXED: delay 1ms added
  delay(1);
  randomSeed(millis());

  // For each motor program parameter
  for(byte mpp_idx = 0; mpp_idx < mpp_cnt; mpp_idx++){
    // For each program step
    for(byte mps_idx = 0; mps_idx < mps_cnt; mps_idx++){
      
      MPGEN[mpp_idx][mps_idx] = (int) map((int)random(BRN_MPP_INTERVALS_CNT + 1), 
                                          0, 
                                          BRN_MPP_INTERVALS_CNT, 
                                          M[mpp_idx][BRN_M_COL_MIN], 
                                          M[mpp_idx][BRN_M_COL_MAX]);
    }    
  }

  #ifdef BRN_DEBUG_MODE
    Serial.println(F(" - generated programm:"));
    RBrain::dispMPGEN();
  #endif
}

// -----------------------------------------------------------------------------------------------------------------------  
void RBrain::useCustomMotProg(){

  RBrain::fptr_generateCustomMotProg();
}


// -----------------------------------------------------------------------------------------------------------------------  
double RBrain::evalMpgen(){

  
  // "Virtual maneuver"
  // For each motprog step
  for(byte mps_idx = 0; mps_idx < mps_cnt; mps_idx++){

    // Copy the current motor program step commands from MPGEN to V.
    RBrain::fptr_encMotProg(BRN_MPGEN_ID, BRN_V_ID, mps_idx);

    // Predicted outcome for the maneuver step.
    // propagate NN with updated V
    brNN->propagate_network(V);
    // Ver 5
    RBrain::fptr_decOutputs(BRN_P_ID, 0);

    
    // VER 5
    if(predictionsAreSensorsReadings){

      // Copy prediction to tmp sensors array
      for(byte s_idx = 0; s_idx < s_cnt; s_idx++){

        
        S[s_idx][BRN_S_COL_VRT] = P[(byte)S[s_idx][BRN_S_COL_NNIO]];
      }

      // Encode tmp sensors to V[]
      RBrain::fptr_encSensors(BRN_S_COL_VRT, BRN_V_ID);
      
    }
      
    // Context neuron feedback.
    if(c_cnt > 0){
      RBrain::copyContNodesToV();
    }    
  }

  // Ver 5
  return RBrain::fptr_evalPredictions();
}


// -----------------------------------------------------------------------------------------------------------------------  
bool RBrain::proposeMotProgRandomSearch(){
  
  // Description:
  //  - Motor program selector
  //
  // Purpose/Function:
  //  - Generate motor programs and evaluate them with the NN. Select a motor program with a good predicted outcome rating.
  //    - Call the motor program generator (the generated motor program is stored in table MPGEN).
  //    - Copy/encode sensor readings, context neurons, and the generated motor program into NN virtual input array V.
  //    - Run the NN and calculate the outcome-rating score for predicted sensor readings.
  //    - For a multi-step motor program, copy predicted sensor readings back to V, encode the next program step,
  //      feed back context neurons into V, and repeat for all steps.
  //    - Repeat until a good motor program is found or the attempt limit is reached.
  //    - Save the selected motor program in MPSEL (or save the last one if no good program is found).
  //
  // Arguments:
  //  - None
  //
  // Return:
  //  - True if a suitable candidate was found; otherwise false.

  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::proposeMotProgRandomSearch() start"));
  #endif
  
  // Flag indicating whether a good or candidate motor program was found.
  bool found = false;
  double eval_result = 0;
  
  // For each attempt
  for(int a = 0; a < att_cnt; a++){
    
    #ifdef BRN_DEBUG_MODE
      Serial.print(F(" - attempt #"));
      Serial.println(a);
    #endif
    
    // copy actual NN input array to virtual/temporal NN input array
    // --------------------------------------------------
    for(int n = 0; n < x_cnt; n++){
      V[n] = X[n];
    }

    #ifdef BRN_DEBUG_MODE
      RBrain::dispX();
      RBrain::dispV();
    #endif

    // generate random motprog (updates MPGEN 2D array)
    // --------------------------------------------------
    RBrain::generateRandomMotProg();

    #ifdef BRN_DEBUG_MODE
      RBrain::dispMPGEN();
    #endif

    eval_result = RBrain::evalMpgen();
   
    if(eval_result >= eval_score_thr_max){
      // A good motor program was found.
      // Save the current program to MPSEL and finish.

      #ifdef BRN_DEBUG_MODE
        Serial.println(F(" - Good programm found!"));
      #endif

      found = true;

      RBrain::copyMpgenToMpsel();
      
      break;  // break attempts    
    }

    if(eval_result >= eval_score_thr_min){
      // A candidate program was found.
      // Save it as the selected program and continue searching.
      
      #ifdef BRN_DEBUG_MODE
        Serial.println(F(" - Candidate programm found"));
      #endif

      found = true;  

      RBrain::copyMpgenToMpsel();              
    }    
  } // End for: attempts

  // If no good or candidate program was found, save and propose the last generated program.
  if(found == false){
    #ifdef BRN_DEBUG_MODE
      Serial.println(F(" - No programm found, using last one"));
    #endif

    RBrain::copyMpgenToMpsel();
  }  

  #ifdef BRN_DEBUG_MODE
    Serial.print(F(" - MPGEN after selection"));
    RBrain::dispMPGEN();
    Serial.print(F(" - MPSEL after selection"));
    RBrain::dispMPSEL();
  #endif

  return found;

}

// -----------------------------------------------------------------------------------------------------------------------  
void RBrain::convertMpgenDataPointsIdxToDataValues(){

  // MPGEN contains data-point indexes rather than actual parameter values.
  // Convert the stored data-point indexes into actual values.

  for(int mpp_idx = 0; mpp_idx < mpp_cnt; mpp_idx++){
    for(int mps_idx = 0; mps_idx < mps_cnt; mps_idx++){
      MPGEN[mpp_idx][mps_idx] = map((int)MPGEN[mpp_idx][mps_idx], 0, BRN_MPP_INTERVALS_CNT, M[mpp_idx][BRN_M_COL_MIN], M[mpp_idx][BRN_M_COL_MAX]);
    }
  }

}



// -----------------------------------------------------------------------------------------------------------------------  
bool RBrain::proposeMotProgBruteForce(){

  // Copilot comment: The odometer's maximum digit is set one above BRN_MPP_INTERVALS_CNT, but conversion maps only 0..BRN_MPP_INTERVALS_CNT.
  // Copilot comment: The extra index can therefore produce parameter values beyond the configured min/max range.
  // 2026-12-26 FIXED
  KB_Odometer odometer;
  odometer.setPlacesCnt(mpp_cnt*mps_cnt);
  odometer.setDigitMinVal(0);
  odometer.setDigitMaxVal(BRN_MPP_INTERVALS_CNT);
  odometer.initOdometer();

  int eval_result = 0;
  bool found = false;                   // Flag indicating whether a good/candidate motor program was found.
  bool generate_next_motprog = true;     
  int generated_motprogs_cnt = 0;       // counter how much motor programs (combinations of parameters) has been generated
       
  int mpp_idx = 0;
  int mps_idx = 0;

  // Generate combinations
  // ---------------------
  while(generate_next_motprog){

    // copy actual NN input array to virtual/temporal NN input array
    for(int n = 0; n < x_cnt; n++){
      V[n] = X[n];
    }


    // Fill table with new combination
    // -------------------------------
    for(int k = 0; k < odometer.getPlacesCnt(); k++){

      mpp_idx = k/mps_cnt;
      mps_idx = k%mps_cnt;

      MPGEN[mpp_idx][mps_idx] = odometer.getDigit(k);    
    }

    generated_motprogs_cnt++;

    // proceed generated combination
    // -----------------------------
    if(generated_motprogs_cnt%BRN_BRUTE_MPGEN_COMB_STEP_SIZE == 0){

      RBrain::convertMpgenDataPointsIdxToDataValues();

      eval_result = RBrain::evalMpgen();

      // Best program found.
      if(eval_result >= eval_score_thr_max){       
        RBrain::copyMpgenToMpsel();
        found = true;
        generate_next_motprog = false; 
        break;                 
      }   

      // A good program was found; save it as the selected program but continue trying.
      if(eval_result >= eval_score_thr_min){
        RBrain::copyMpgenToMpsel();
        found = true;
        generate_next_motprog = true;               
      }                  
    }

    // increment odometer
    // ------------------
    odometer.incrementOdometer();
    if(odometer.getIsMaxValReached()){
      generate_next_motprog = false;
      break;       
    }

  } // end while


  // If nothing was found, save the last generated program.
  if(found == false){
    RBrain::copyMpgenToMpsel();    
  }
     
  return found;
}


// -----------------------------------------------------------------------------------------------------------------------  
void RBrain::learn(){
    
  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::learn() start"));
  #endif
  
  brNN->single_train(X, Y);
  // Ver 5
  //RBrain::fptr_decOutputs(BRN_P_ID, 0);

}

// -----------------------------------------------------------------------------------------------------------------------  
double RBrain::predict(){

  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::predict() start"));
  #endif

  brNN->propagate_network(X);
  // Ver 5
  RBrain::fptr_decOutputs(BRN_P_ID, 0);
  
  // Ver 5
  return RBrain::fptr_evalPredictions();
}


// -----------------------------------------------------------------------------------------------------------------------  
// Aux
// -----------------------------------------------------------------------------------------------------------------------  
void RBrain::encSensorsToX(){

  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::encSensorsToX() start"));
  #endif

  // Ver 4
  //RBrain::encSensRdsToNnIOArr(BRN_X_ID); 
  // Ver 5
  RBrain::fptr_encSensors(BRN_S_COL_REC, BRN_X_ID);
}


// -----------------------------------------------------------------------------------------------------------------------  
void RBrain::encTargetsToY(){


  // Ver 5
  RBrain::fptr_encTargets(BRN_S_COL_REC, BRN_Y_ID);  
}

// -----------------------------------------------------------------------------------------------------------------------  
void RBrain::decOutputsToP(){

  // Ver 5
  RBrain::fptr_decOutputs(BRN_P_ID, 0); 
}

// -----------------------------------------------------------------------------------------------------------------------  
void RBrain::copyPredictionsToActS(){

  // Ver 5
  RBrain::fptr_decOutputs(BRN_S_ID, BRN_S_COL_REC);
}

// -----------------------------------------------------------------------------------------------------------------------  
void RBrain::copyPredictionsToVrtS(){

  // Ver 5
  RBrain::fptr_decOutputs(BRN_S_ID, BRN_S_COL_VRT);  
}

// ----------------------------------------------------------------------------------------------------------------------- 
void RBrain::encMpselToX(byte mps_idx){
  
  // Description:
  // Encode the selected motor program parameters for one step from MPSEL into NN input array X.

  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::encodeMPSELtoX start"));
  #endif

  // Ver 20
  RBrain::fptr_encMotProg(BRN_MPSEL_ID, BRN_X_ID, mps_idx); // (source array ID: MPGEN or MPSEL; target array ID: X[] or V[]; program step)
  
  #ifdef BRN_DEBUG_MODE
    RBrain::dispMPSEL();
  #endif
}


// -----------------------------------------------------------------------------------------------------------------------  
void RBrain::encSensorsToY(){

  // Description:
  //  - Encode actual sensor readings from table S into table Y.

  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::encSensorsToY() start"));
  #endif

  // Ver 5
  RBrain::fptr_encSensors(BRN_S_COL_REC, BRN_Y_ID);
}


// ----------------------------------------------------------------------------------------------------------------------- 
void RBrain::copyContNodesToNnInpLayer(){

  // Description:
  //  - Copy context neuron activations into the corresponding neurons in the NN input layer.

  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::copyContNodesToNnInpLayer() start"));
  #endif
  
  for(int i = 0; i < c_cnt; i++){
    // copy value of context neuron to corresponding neuron in input layer
    brNN->copy_node_activation(C[i][BRN_C_COL_IDL], C[i][BRN_C_COL_IDN], 0, C[i][BRN_C_COL_NNIO], 1);
  }
}


// ----------------------------------------------------------------------------------------------------------------------- 
void RBrain::copyContNodesToX(){
  
  // Description:
  //  - Copy context neuron activations into the corresponding elements of NN input array X.
  
  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::copyContNodesToX() start"));
  #endif
  
  for(int i = 0; i < c_cnt; i++){
    X[C[i][BRN_C_COL_NNIO]] = brNN->getA(C[i][BRN_C_COL_IDL], C[i][BRN_C_COL_IDN]);
  }  
}


// ----------------------------------------------------------------------------------------------------------------------- 
void RBrain::copyContNodesToV(){
  
  // Description:
  //  - Copy context neuron activations into the corresponding elements of virtual NN input array V.


  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::copyContNodesToV() start"));
  #endif
  
  for(int i = 0; i < c_cnt; i++){
    V[C[i][BRN_C_COL_NNIO]] = brNN->getA(C[i][BRN_C_COL_IDL], C[i][BRN_C_COL_IDN]);
  }
}


// ----------------------------------------------------------------------------------------------------------------------- 
void RBrain::copyYtoX(){
  
  // Description:
  //  - copy values from array Y into corresponding elements of array X

  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::copyYtoX() start"));
  #endif
  
  for(int n = 0; n < y_cnt; n++){
    if(n < x_cnt){
      X[n] = Y[n];
    }    
  }

  #ifdef BRN_DEBUG_MODE
    RBrain::dispX();
    RBrain::dispY();
  #endif
}


// ----------------------------------------------------------------------------------------------------------------------- 
void RBrain::copyMpgenToMpsel(){

  // Purpose/Function:
  //  - copy all values from taple MPGEN into table MPSEL


  #ifdef BRN_DEBUG_MODE
    Serial.println(F("BRN::copyMpgenToMpsel() start"));
  #endif

  // For each motor program parameter
  for(byte mpp_idx = 0; mpp_idx < mpp_cnt; mpp_idx++){
    // For each motor program step
    for(byte mps_idx = 0; mps_idx < mps_cnt; mps_idx++){
      MPSEL[mpp_idx][mps_idx] = MPGEN[mpp_idx][mps_idx];
    }
  }

  #ifdef BRN_DEBUG_MODE
    RBrain::dispMPGEN();
    RBrain::dispMPGEN();
  #endif
  
}

// ----------------------------------------------------------------------------------------------------------------------- 
  // 2026-12-18
  // Check inputs before learn
bool RBrain::checkNnInputIsOk(){
  

  bool inputIsOk = true;

  for(byte i = 0; i < x_cnt; i++){
    if(isnan(X[i])){
      inputIsOk = false;  
    }
  }

  for(byte i = 0; i < y_cnt; i++){
    if(isnan(Y[i])){
      inputIsOk = false;  
    }
  }

  return inputIsOk;

}

// ----------------------------------------------------------------------------------------------------------------------- 
void RBrain::dispNN(){
  
  // Description:
  //  - display NN's information on serial monitor

  
  #ifdef BRN_REPORT_MODE

    brNN->disp_NN();
  #endif 
}


// ----------------------------------------------------------------------------------------------------------------------- 
void RBrain::dispX(){
  
  #ifdef BRN_REPORT_MODE
    Serial.print(F("Data array X: "));
    for(int i = 0; i < x_cnt; i++){
      Serial.print(X[i]);
      Serial.print(F("; "));
    }
    Serial.println();
  #endif  
}


// ----------------------------------------------------------------------------------------------------------------------- 
void RBrain::dispV(){
  #ifdef BRN_REPORT_MODE   
    Serial.print(F("Data array V: "));
    
    for(int i = 0; i < x_cnt; i++){
      Serial.print(V[i]);
      Serial.print(F("; "));
    }
    Serial.println();
  #endif  
}


// ----------------------------------------------------------------------------------------------------------------------- 
void RBrain::dispY(){
  #ifdef BRN_REPORT_MODE    
    Serial.print(F("Data array Y: "));
    for(int i = 0; i < y_cnt; i++){
      Serial.print(Y[i]);
      Serial.print(F("; "));
    }
    Serial.println();
  #endif  
}


// ----------------------------------------------------------------------------------------------------------------------- 
void RBrain::dispS(){
  #ifdef BRN_REPORT_MODE  
    Serial.println(F("Data array S: "));
    for(int i = 0; i < s_cnt; i++){
      for(int j = 0; j < BRN_S_COL_CNT; j++){
        Serial.print(S[i][j]);
        Serial.print(F("; "));
      }
      Serial.println();
    }
  #endif 
}


// ----------------------------------------------------------------------------------------------------------------------- 
void RBrain::dispM(){
  
  #ifdef BRN_REPORT_MODE
    Serial.println(F("Data array M: "));
    for(int i = 0; i < mpp_cnt; i++){
      for(int j = 0; j < BRN_M_COL_CNT; j++){
        Serial.print(M[i][j]);
        Serial.print(F("; "));
      }
      Serial.println();
    }
  #endif 
}


// ----------------------------------------------------------------------------------------------------------------------- 
void RBrain::dispC(){
  
  #ifdef BRN_REPORT_MODE
    Serial.println(F("Data array C: "));
    for(int i = 0; i < c_cnt; i++){
      for(int j = 0; j < BRN_C_COL_CNT; j++){
        Serial.print(C[i][j]);
        Serial.print(F("; "));
      }
      Serial.println();
    }
  #endif 
}


// ----------------------------------------------------------------------------------------------------------------------- 
void RBrain::dispMPGEN(){
  
  #ifdef BRN_REPORT_MODE
    Serial.println(F("Data array MPGEN: "));
    for(int i = 0; i < mpp_cnt; i++){
      for(int j = 0; j < mps_cnt; j++){
        Serial.print(MPGEN[i][j]);
        Serial.print(F("; "));
      }
      Serial.println();
    }
  #endif
}


// ----------------------------------------------------------------------------------------------------------------------- 
void RBrain::dispMPSEL()
{
  #ifdef BRN_REPORT_MODE
    Serial.println(F("Data array MPSEL: "));
    for(int i = 0; i < mpp_cnt; i++){
      for(int j = 0; j < mps_cnt; j++){
        Serial.print(MPSEL[i][j]);
        Serial.print(F("; "));
      }
      Serial.println();
    }
  #endif    
  
}


// ----------------------------------------------------------------------------------------------------------------------- 
void RBrain::dispBRN()
{
  // Description:
  //  - 
  //
  // Purpose/Function:
  //  - display all RBrain object information on serial monitor
  //
  // Arguments:
  //  - N/A
  //
  // Return:
  //  - N/A
  // 
  #ifdef BRN_REPORT_MODE
    Serial.println();
    Serial.println(F("----------------"));
    Serial.println(F("dispBRN() start"));
    Serial.print(F("x_cnt = "));
    Serial.println(x_cnt);
    Serial.print(F("y_cnt = "));
    Serial.println(y_cnt);
    Serial.print(F("s_cnt = "));
    Serial.println(s_cnt);
    Serial.print(F("mpp_cnt = "));
    Serial.println(mpp_cnt);
    Serial.print(F("mps_cnt = "));
    Serial.println(mps_cnt);
    Serial.print(F("eval_score_thr_min = "));
    Serial.println(eval_score_thr_min);
    Serial.print(F("eval_score_thr_max = "));
    Serial.println(eval_score_thr_max);
    Serial.print(F("att_cnt = "));
    Serial.println(att_cnt);
    Serial.print(F("c_cnt = "));
    Serial.println(c_cnt);

    RBrain::dispX();
    RBrain::dispV();
    RBrain::dispY();
    RBrain::dispS();
    RBrain::dispM();
    RBrain::dispC();
    RBrain::dispMPGEN();
    RBrain::dispMPSEL();

    Serial.println(F("dispBRN() end"));
    Serial.println(F("----------------"));
    Serial.println();    
  #endif 
}
