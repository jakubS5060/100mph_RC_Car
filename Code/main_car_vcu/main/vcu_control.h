/*
 * vcu_control.h - the main code to do all VCU needed controls
 * This includes PWM interpretation and output, intepreting sensors
 * and other data from GPIOs, and any other function like lights and 
 * shutdown control
 * 
 * This is v1 providing mostly just definitions and a code frame. I am highkey not
 * a CS or CSE major so it I am not going to attempt to code this all myself
 * since it is not worth the time and is quite complicated for some functions
 * Claude will make fixes and actually implement more complicated areas that I didn't
 * even attempt to provide some input due again to complexity.
 */


#ifndef VCU_CONTROL_H
#define VCU_CONTROL_H

#include <cstdint>

#define TOF_I2C_WRITE_ADDRESS 0x52;  //Default address
#define TOF_I2C_READ_ADDRESS 0x53;
#define TOF_I2C_MAX_SPEED 400000 //Default operating frequency

#define MAX_BATTERY_TEMP              //Fault conditions
#define MAX_BATTERY_CURRENT
#define MAX_BATTERY_VOLTS
#define MAX_MOTOR_TEMP
#define MAX_DISTANCE

#define WARNING_BATTERY_TEMP          //Warning conditions
#define WARNING_BATTERY_CURRENT
#define WARNING_BATTERY_VOLTS
#define WARNING_MOTOR_TEMP
#define WARNING_DISTANCE


typedef struct { //not sure if im going about this right but this should
                 //hold all converted sensor output data with the idea of making 
                 //a struct in vcu_control.c and updating its values with each sensor
                 //function with each reading
    uint16_t battery_temp_data[2]; 
    uint16_t battery_current_data;
    uint16_t battery_voltage_data;
    uint16_t motor_temp_data;
    uint16_t speed_data;
    uint16_t distance_data;
}

typedef struct { // For ToF sensor 
    uint32_t tof_SCL; //Chosen I2C clock speed
    uint8_t tof_address; //Beginning I2C address
    uint2_t tof_Am; //Ackowlege bit VCU side
    uint2_t tof_Ac; //Acknowledge bit ToF side
    uint8_t tof_register; //8 bit index value for storing in register
    uint32_t tof_data; //Actual ToF distance data, not sure how to actually interpret this, I think with STM API
    //but idk how that works exactly
}

typedef struct { //Speaker output presets, not sure if this is the right way to do this
    
}

uint16_t get_speed(int HALL_EFFECT_GPIO);
//Used for calulating car speed from a hall effect sensor's digital input and converting to m/s

uint16_t get_distance(int tof_SCL_GPIO, int tof_SDA_GPIO);
//Used for getting distance data from ToF sensor in the front of car, might be worth making separate file
//for debugging and complexity

uint16_t get_motor_temp(int MOTOR_TEMP_GPIO);
//Used for getting motor temp ADC value and converting to celcius

uint16_t get_battery_temps(int BATT_TEMP_GPIO2, int BATT_TEMP2_GPIO2);
//Used for getting battery temp PWM values from BMS and converting to celcius

uint16_t get_battery_current(int BATT_CURRENT_GPIO);
//Used for getting battery current PWM value from BMS and converting to amps

uint16_t get_battery_voltage(int BATT_VOLTAGE_GPIO);
//Used for getting battery voltage PWM value from BMS and converting to volts



void PWM_output(int PWM_GPIO, uint16_t frequency, uint16_t duty_cycle, uint64_t duration);
//Used to output PWM from a PWM pin with a given frequency and duty cycle
//For motor, ESC, fan, buzzer, and any other PWM control

void sound_output(int mode[], uint8_t duration);
//Define the "modes" somewhere earlier, and the output will be to a piezo 
//buzzer and each mode has the parameters for the PWM output function
//which will be used, except for time, which can vary depending on purpose
//I think it makes sense to separate this function from PWM to do wanting
//to call if often for sake of debugging and providing audio cues things 
//are working correctly

void watchdog_check(int WATCHDOG_GPIO);
//Watchdog signal to be sent to watchdog timer, need to look into datasheet
//and configuration

void controller_to_esc(int ESC_PWM_GPIO, uint16_t steering, uint16_t throttle);
//Converts control stick movement into throttle and steering
//ch0 is right stick left/right, ch3 is left stick up/down for throttle
//ch1 and 2 will not be used as of now

void adjust_motor_fan(int MOTOR_FAN_PWM_GPIO, uint16_t motor_temp, 
 uint16_t throttle, uint16_t last_motor_temp, uint16_t last_throttle);
//Adjusts motor fan speed based on temperature sensor readings as needed
//Most likely going to do a linear change of some target temp values based
//on the current requested throttle, and use the last measured temperature as
//additional feedback so fan speed should be proportional to motor speed 
//(roughly equals throttle) and increase or decrease to try meeting the 
//target temp at that speed based on the last measured temp. Maybe easier just to
//do one constant target for all throttles though?

void check_faults(//all faults called in args here (get_x(x_GPIO)), or all x_GPIOs to 
                  //use get_x in this function.
);
//Checks all faults against max fault values and slows down car to stop, I think only
//condition shutdown circuit output will trip is if watchdog connection severs or emergency
//button is pressed, VCU itself will try to bring the car to a stop though. If the fault still doesn't clear
//after a while motor should lose power.
//Should skip checking warnings and go stay between condition_output and check_faults until fault no longer occurs
//by reseting power to the car or on laptop or smth

void check_warnings();
//same as faults but for warnings, need to put all warning params in header
//Both faults and warnings conditions should be stored in bools and displayed
//at the end of the loop to the user every n seconds the display for stuff on 
//serial monitor is to show

void condition_output();
//Should output all sensor values, and warnings with how close they are to fault condition, 
//and faults. If a fault occurs, the value of the fault condition should be clear
//and the car should be unable to move because VCU is making it brake (non-VCU fault),
//or the shutdown button or watchdog triggered (possible VCU communication loss).
//I think this would be final function in the loop and should probably display for the user between 1-2 seconds
//The data that would be displayed here perhaps can be broadcast over wifi or saved to a uSD for when 
//the car is live since this function is only for laptop testing. 







#endif