#include "KB_Odometer.h"
#include <Arduino.h>

// Initializes counters and flags.  The digit array is allocated by initOdometer().
// -----------------------------------------------------------------------------------------------------------------------
KB_Odometer::KB_Odometer(){

  carry_index = 0;
  places_cnt = 0;
  digit_min_val = 0;
  digit_max_val = 0;
  is_odometer_max_val_reached = false;

  Idx = NULL;
  //Digits = NULL;

}

// Releases storage allocated for the digit-place array.
// -----------------------------------------------------------------------------------------------------------------------
KB_Odometer::~KB_Odometer(){

  delete[] Idx;

}


// Stores the fixed number of places used for generated combinations.
// -----------------------------------------------------------------------------------------------------------------------
void KB_Odometer::setPlacesCnt(int cnt){

  places_cnt = cnt;
}


// Stores the first valid value for every digit place.
// -----------------------------------------------------------------------------------------------------------------------
void KB_Odometer::setDigitMinVal(int min_val){

  digit_min_val = min_val;
}


// Stores the last valid value for every digit place.
// -----------------------------------------------------------------------------------------------------------------------
void KB_Odometer::setDigitMaxVal(int max_val){

  digit_max_val = max_val;
}


// Allocates the place offsets and starts each place at the minimum value.
// -----------------------------------------------------------------------------------------------------------------------
void KB_Odometer::initOdometer(){

  Idx = new int[places_cnt];

  for(int i = 0; i < places_cnt; i++){

    Idx[i] = 0;
  }
}


// Converts a zero-based place offset to the configured digit value.
// -----------------------------------------------------------------------------------------------------------------------
int KB_Odometer::getDigit(int i){

  return digit_min_val + Idx[i];
}


// Reports whether the odometer has wrapped past its maximum combination.
bool KB_Odometer::getIsMaxValReached(){

  return is_odometer_max_val_reached;
}

// Returns the configured place count.
int KB_Odometer::getPlacesCnt(){

  return places_cnt;
}

// Increment the least-significant place, and carry left when its range is exceeded.
// For example, with range 0-9, [0, 9] advances to [1, 0].
// Once every place wraps through zero, the maximum state flag is set.
// -----------------------------------------------------------------------------------------------------------------------
void KB_Odometer::incrementOdometer(){


  carry_index = 0;

  while(carry_index < places_cnt){

    Idx[carry_index] = Idx[carry_index] + 1;

    // The offset range is 0 through (digit_max_val - digit_min_val).
    if(Idx[carry_index] <= (digit_max_val - digit_min_val)){
      // No further carry is needed.
      break;
    }


    // This place wrapped, so reset it and advance to the next place.
    Idx[carry_index] = 0;
    carry_index++;

    if(carry_index == places_cnt){
      // Every place wrapped after the final combination was generated.
      is_odometer_max_val_reached = true;
      break;
    }
  }


}


// Restores the initial combination and clears the maximum-state flag.
// -----------------------------------------------------------------------------------------------------------------------
void KB_Odometer::resetOdometer(){

  carry_index = 0;
  is_odometer_max_val_reached = false;

  for(int i = 0; i < places_cnt; i++){

    Idx[i] = 0;
  }

}
