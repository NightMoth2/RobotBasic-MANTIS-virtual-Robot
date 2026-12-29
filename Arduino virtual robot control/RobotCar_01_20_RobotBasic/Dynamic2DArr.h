/*
 * Ver 2 - 2026-09-25
 * Added an empty constructor and init() method.
 * It is now possible to define an object globally but initialize it locally.
 * 
 * 2026-04-27
 * Class for dynamically allocated 2D arrays using double pointers.
 * Based on template functions, so any data type can be used.
 */


#ifndef DYNAMIC2DARR_H
#define DYNAMIC2DARR_H

#include <Arduino.h>

//#define DEBUG_MODE
//#define REPORT_MODE

// Copilot comment: This template stores each row in a separate T array.
// Copilot comment: Arr is the row-pointer array, rows_cnt is the row count,
// and cols_cnt is the column count.
template <typename T> 
class Dynamic2DArr
{
  private:
    int rows_cnt;
    int cols_cnt;

    // Copilot comment: Arr is equivalent to T* Arr[] or T** Arr.
    T** Arr;

  public:

    // Copilot comment: The empty constructor is used for global objects that
    // are initialized later with init().
    Dynamic2DArr();
    // Copilot comment: The sized constructor allocates storage and fills every
    // element with the default value 7.
    Dynamic2DArr(int rows_cnt, int cols_cnt);
    // Copilot comment: Because no copy constructor or copy-assignment operator
    // is declared, implicitly generated operations would copy pointer members
    // and could leave multiple objects sharing one allocation.
    // Copilot comment: This shallow-copy behavior can cause double deletion
    // during object destruction.
    ~Dynamic2DArr();

    // Copilot comment: Initializes an existing object and fills every element
    // with the default value 0.0.
    void init(int rows_cnt, int cols_cnt);
    int getRowsCnt();
    int getColsCnt();    
    void setVal(int row_idx, int col_idx, T val);
    T getVal(int row_idx, int col_idx);
    T** getArrPtr();   
     
    void dispArr();
};


template <typename T> 
Dynamic2DArr<T>::Dynamic2DArr(){

    rows_cnt = 0;
    cols_cnt = 0;

    // Copilot comment: This line appears to contain a typo: '-' is used instead
    // of '='. Because it is only an expression, Arr is not initialized in this
    // constructor, even though the intended value appears to be NULL.
    // Copilot comment: A possible mistake was found, but this code is left
    // unchanged to preserve behavior.
    // 2026-12-26 FIXED
    Arr = NULL;
}

template <typename T> 
Dynamic2DArr<T>::Dynamic2DArr(int rows_cnt, int cols_cnt)
{
  #ifdef DEBUG_MODE
    Serial.println(F("Constructor Dynamic2DAr::Dynamic2DArr() start"));
  #endif

  // Copilot comment: No dimension validation or bounds checking is performed.
  // Copilot comment: Negative dimensions can cause invalid allocation requests,
  // and zero dimensions produce an array with no data elements.
  
  this->rows_cnt = rows_cnt;
  this->cols_cnt = cols_cnt;

  // Copilot comment: Allocate one T array for each row.
  this->Arr = new T*[rows_cnt];  
  for(int row = 0; row <  this->rows_cnt; row++)
  {
    this->Arr[row] = new T[this->cols_cnt];
    
    #ifdef DEBUG_MODE
      Serial.print(F("row # "));
      Serial.print(row);
      Serial.print(F(" columns added "));
      Serial.println(this->cols_cnt);
    #endif
  }

  for(int row = 0; row <  this->rows_cnt; row++)
  {
    for(int col = 0; col <  this->cols_cnt; col++)
    {
      this->Arr[row][col] = 7;

      #ifdef DEBUG_MODE
        Serial.print(F("Arr["));
        Serial.print(row);
        Serial.print(F("]["));
        Serial.print(col);
        Serial.print(F("]="));
        Serial.print(this->Arr[row][col]);
        Serial.print(F(";"));
      #endif     
    }
    #ifdef DEBUG_MODE
      Serial.println();
    #endif
  }

  #ifdef DEBUG_MODE
    Serial.println(F("Constructor Dynamic2DAr::Dynamic2DArr() end"));
  #endif
}


template <typename T> 
Dynamic2DArr<T>::~Dynamic2DArr()
{
  #ifdef DEBUG_MODE
    Serial.println(F("Destructor Dynamic2DAr::~Dynamic2DArr() start"));
  #endif

  // Copilot comment: Each row allocation is released before the row-pointer
  // array itself is released.
  // Copilot comment: The empty-constructor initialization issue above can leave
  // Arr uninitialized, so deleting this object may inspect an invalid pointer.
  
  for(int row = 0; row < rows_cnt; row++)
  {
    delete[] this->Arr[row]; 
  }
  delete[] this->Arr;   
  this->Arr = NULL; 
  
  #ifdef DEBUG_MODE
    Serial.println(F("Destructor Dynamic2DAr::~Dynamic2DArr() end"));
  #endif
}

template <typename T> 
void Dynamic2DArr<T>::init(int rows_cnt, int cols_cnt){

  #ifdef DEBUG_MODE
    Serial.println(F("Constructor Dynamic2DAr::init() start"));
  #endif

  // Copilot comment: Calling init() after an object is already initialized
  // does not free the previous row allocations. This can leak memory.
  // Copilot comment: Reinitialization also has no rollback or allocation-failure
  // handling. The method's current behavior is left unchanged.
  
  this->rows_cnt = rows_cnt;
  this->cols_cnt = cols_cnt;

  this->Arr = new T*[rows_cnt];  
  for(int row = 0; row <  this->rows_cnt; row++)
  {
    this->Arr[row] = new T[this->cols_cnt];
  }

  for(int row = 0; row <  this->rows_cnt; row++)
  {
    for(int col = 0; col <  this->cols_cnt; col++)
    {
      this->Arr[row][col] = 0.0;  
    }
  }
}

template <typename T> 
int Dynamic2DArr<T>::getRowsCnt()
{
  return rows_cnt;
}


template <typename T> 
int Dynamic2DArr<T>::getColsCnt()
{
  return cols_cnt;
}


template <typename T> 
void Dynamic2DArr<T>::setVal(int row_idx, int col_idx, T val) 
{

  // Copilot comment: This method does not verify that row_idx and col_idx are
  // within the allocated range. An invalid index can cause memory corruption.
  this->Arr[row_idx][col_idx] = val;
  
  #ifdef DEBUG_MODE
    Serial.print(F("Dynamic2DAr::setVal() Arr["));
    Serial.print(row_idx);
    Serial.print(F("]["));
    Serial.print(col_idx);
    Serial.print(F("]="));
    Serial.print(Arr[row_idx][col_idx]);
    Serial.println(F(" Done;"));
  #endif     
}


template <typename T> 
T Dynamic2DArr<T>::getVal(int row_idx, int col_idx)
{
  // Copilot comment: This method also lacks bounds checking; out-of-range indices
  // result in undefined behavior.
  return this->Arr[row_idx][col_idx];
}


template <typename T> 
T** Dynamic2DArr<T>::getArrPtr()
{
  // Copilot comment: The returned pointer gives direct access to the allocation.
  // Copilot comment: Callers must keep the dimensions unchanged and must not
  // release or replace the returned pointer without coordinated lifetime rules.
  return this->Arr;
}


template <typename T> 
void Dynamic2DArr<T>::dispArr()
{

  // Copilot comment: These debug-message lines are disabled, but the print loop
  // below is always active.
  //#ifdef DEBUG_MODE
    //Serial.println(F("Dynamic2DAr::dispArr() start"));

    for(int row = 0; row < this->rows_cnt; row++)
    {
      for(int col = 0; col < this->cols_cnt; col++)
      {
        Serial.print(this->Arr[row][col]);
        Serial.print(F("; "));
      }
      Serial.println();
    }

    //Serial.println(F("Dynamic2DAr::dispArr() end"));
  //#endif
}

#endif
