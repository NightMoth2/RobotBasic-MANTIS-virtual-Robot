#ifndef KB_Odometer_H
#define KB_Odometer_H

// Generates successive numeric combinations with a fixed number of digit places.
class KB_Odometer{

  private:

    // Index of the place currently receiving an increment (least-significant first).
    int carry_index;
    // Number of digit places in the odometer.
    int places_cnt;
    // Lowest value accepted for each digit.
    int digit_min_val;
    // Highest value accepted for each digit.
    int digit_max_val;
    // Set after the final combination has been reached.
    bool is_odometer_max_val_reached;

    // Zero-based offsets from digit_min_val for each digit place.
    int* Idx;


  public:

    // Initializes the odometer to an empty, inactive state.
    KB_Odometer();
    // Releases the digit-place array.
    ~KB_Odometer();

    // Sets the number of digit places.
    void setPlacesCnt(int cnt);
    // Sets the inclusive minimum value for each digit.
    void setDigitMinVal(int min_val);
    // Sets the inclusive maximum value for each digit.
    void setDigitMaxVal(int max_val);
    // Allocates the places and initializes every digit to digit_min_val.
    void initOdometer();

    // Returns the value of place i in the range digit_min_val to digit_max_val.
    int getDigit(int i);
    // Returns the configured number of digit places.
    int getPlacesCnt();
    // Returns true once incrementing has passed the final combination.
    bool getIsMaxValReached();

    // Advances to the next combination, applying carry from right to left.
    void incrementOdometer();
    // Returns the odometer to its initial combination.
    // Copilot comment: The existing method name appears to misspell "odometer"; it is preserved to avoid changing the API.
    // 2026-12-26 Fixed
    void resetOdometer();

  
};


#endif
