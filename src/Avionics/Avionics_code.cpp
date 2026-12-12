#include <Arduino.h>                            // The basic Arduino functions
#include <Wire.h>                               // Lets us talk to the MPU over I2C (2 wires)
#include <RF24.h>                               // Lets us use the nRF radio
#include <Servo.h>                              // Lets us move servos
#include <math.h>                               // Math functions, like atan2 and sqrt

/* PIN MAP (Arduino Nano)
 *
 * Servos / motor:
 *   D3  - Rudder servo
 *   D4  - Left aileron servo
 *   D5  - Right aileron servo
 *   D6  - Elevator servo
 *   D7  - Throttle (motor ESC signal)
 *
 * nRF24L01 radio (SPI):
 *   D9  - CE
 *   D10 - CSN
 *   D11 - MOSI
 *   D12 - MISO
 *   D13 - SCK
 *
 * MPU6050 (I2C):
 *   A4  - SDA
 *   A5  - SCL
 */

/* For this program, we'll be taking combining the gyroscope code as well as the accelerometer
 * code. The gyroscope is fairly accurate, but in the long run, it will drift. So we will apply
 * a complementary filter. We will trust the gyro 96% and the accelerometer 4%. Basically, the
 * accelerometer is there to keep the gyro in check.
 */


const int MPU = 0x68;                         // The address for the MPU
const int CALIBRATION_STEPS = 200;            // Amount of calibration steps
const float ACCELEROMETER_SENSITIVITY = 4096; // LSB per g (section 4.17 on the datasheet under Accelerometer measurements)
const float GYRO_SENSITIVITY = 16.4;          // LSB per degree/second at +/- 2000 degrees/second (datasheet register 27)
const unsigned long RADIO_TIMEOUT = 500000;   // If we don't receive input from the radio for 0.5 s, we turn off the throttle
const int MAX_FAILED_READS = 20;              // If we fail to read the IMU 20 times, we turn the throttle off for safety
const float base_angle = 90;                  // Add this to every response to get a proper servo angle

// SAMPLE_PERIOD_US is the amount of time (in us) between each sample, initially set it to
// 1000, but then update it depending on what dt prints when you run it.
const unsigned long SAMPLE_PERIOD_US = 2000;
const unsigned long PRINT_PERIOD_MS = 20;     // the amount of time in ms between each print onto the monitor


float roll, pitch, yaw; // The angles about the x, y, and z axis, respectively.
float prevGyroX, prevGyroY, prevGyroZ; // The previous values of the roll, pitch, and yaw, so that we can apply the trapezoidal rule

float gyroX, gyroY, gyroZ; // Angular rates for X, Y, Z axis (degrees/second)
float gyroErrorX, gyroErrorY, gyroErrorZ; // Error variables for gyro data (used to calibrate the sensor).

float accelX, accelY, accelZ; // Acceleration for X, Y, Z axis (g)
float accelAngleX, accelAngleY; //Accelerometer roll and pitch angles, respectively
float accelErrorX, accelErrorY, accelErrorZ; // Error variable s for accelerometer data (used to calibrate the sensor).

float dt; // Time between samples (seconds)
unsigned long currentTime, previousTime, radioTime; // Timestamps in microseconds
unsigned long lastPrintTime, lastPacketTime; // Timestamp of last Serial print in milliseconds
int c = 0; // Sample counter for calculate_IMU_error()

// Set up a fail safe, if we've failed to read the MPU a certain amount of times, we turn off the plane
bool Gyro_OK = true;                            // true means the last gyro read worked
bool Accel_OK = true;                           // true means the last accelerometer read worked
bool Gyro_test = true;
int failedReads = 0;                            // How many reads have failed in a row (a good read resets it)


// nRF variables


RF24 radio(9, 10); // Pins 9 and 10, connected to CE and CSN, respectively
const byte address[6] = "00001"; // Here we use 6 bytes, but we are only sending the first 5 bytes
                                 // When we use "00001", a string in C always has a hidden end marker (a null byte)
                                 // Alternatively, we could write:    const byte address[5] = {0,0,0,0,1};



// Values received from the nRF packages
// a struct is a box that holds several variables under one name
// Syntax: struct Packet{ variables}; then to name your packet, you do:
// cpp Packet packet_name;
// Alternatively, you could do struct{variables}pkt;
struct Packet{                                  // Everything the controller sends us in one go
    int16_t target_roll = 0;                     // The roll angle the pilot wants (int16_t is a whole number)
    int16_t target_pitch = 0;                    // The pitch angle the pilot wants
    int16_t target_throttle = 0;                       // How much motor power the pilot wants
};

// name the packet pkt
Packet pkt;


//PID

// PID Variables for roll
// Here, we set up a namespace, which basically a space where variables live,
// variables outside of this namespace with the same variable name as the variables
// inside of this namespace will not be called on when we call on this namespace.
namespace PID_roll{
    float error;                // this is the error term
    float prevError;            // the previous error value

    float prop_gain;            // The proportional gain
    float int_gain;             // Gain from the integral term
    float deriv_gain;           // Gain from the derivative term
    float prevDeriv_gain = 0;   // The previous derivative gain, we need this in order to apply the low pass filter

    float response;             // this is the PID's response to the error

    const float Kp = 0.5;                       // How hard we react to the error right now
    const float Ki = 0.1;                       // How hard we react to error that's been building up over time
    const float Kd = 0.5;                       // How hard we react to how fast the error is changing
}

//PID Variables for pitch
namespace PID_pitch{
    float error;                // this is the error term
    float prevError;            // the previous error value

    float prop_gain;            // The proportional gain
    float int_gain;             // Gain from the integral term
    float deriv_gain;           // Gain from the derivative term
    float prevDeriv_gain = 0;   // The previous derivative gain

    float response;             // this is the PID's response to the error

    const float Kp = 0.5;                       // How hard we react to the error right now
    const float Ki = 0.1;                       // How hard we react to error that's been building up over time
    const float Kd = 0.5;                       // How hard we react to how fast the error is changing
}

// Yaw Damper Kd Value

namespace Yaw_damper{
    const float Kd = 0.5;                       // How hard the rudder pushes back against yaw

    float response;     // This is the Yaw dampers response to movement about the z axis
}
//Setting up servo names and pins

const int rudder_pin = 3;                       // The pin the rudder servo is plugged into
const int left_aileron_pin = 4;                 // Pin for the left aileron
const int right_aileron_pin = 5;                // Pin for the right aileron
const int elevator_pin = 6;                     // Pin for the elevator
const int throttle_pin = 7;                     // Pin for the ESC (the thing that controls the motor)

Servo left_aileron;                             // Make a servo object for each moving part
Servo right_aileron;
Servo elevator;
Servo rudder;
Servo throttle;                                 // The motor's ESC takes the same kind of signal as a servo


// Function prototypes (definitions are below loop)
void readAccel();                               // Gets raw acceleration from the MPU
void readGyro();                                // Gets raw spin rate from the MPU
void calculate_IMU_ERROR();                     // Finds how wrong the sensors are at rest
void calculateAccel();                          // Turns acceleration into angles
void readIMU();                                 // Works out the plane's roll, pitch, and yaw
void readRadio();                               // Gets the pilot's commands
void throttle_control();                        // Runs the motor, with fail safes


void setup(){                                   // setup() runs once when the Arduino turns on
    // Set up the serial monitor
    Serial.begin (115200);                      // 115200 is the speed we send text to the computer at

    /* Start the I2C with the Arduino as the master, set the clock to 400kHz so we can read from the
     * MPU 4 times faster
     */
    Wire.begin();                               // Turn on I2C
    Wire.setClock(400000);                      // 400000 Hz

    // Wire.beginTransmission(address): starts a message to the I2C device at this address.
    // Wire.write(byte): queues a byte, the first one is the register and the next is the value for it.
    // Wire.endTransmission(stop): sends the queued bytes, true releases the bus.
    // delay(ms): pauses the program for this many milliseconds.

    // Set the MPU to wake mode, lock the clock to the Gyroscope's oscillator
    Wire.beginTransmission(MPU);                // Start a message to the MPU
    Wire.write(0x6B);                           // 0x6B is the power register (0x means it's in hexadecimal)
    Wire.write(0X01);                           // The value that wakes it up
    Wire.endTransmission(true);                 // Send it
    delay(100);                                 // Give the MPU 100 ms to wake up


    Wire.beginTransmission(MPU);                // Another message to the MPU
    Wire.write(0x1B); // Configure the gyro first
    Wire.write(0x18); // Set the gryo to full scale range of +/- 2000 degrees/second.
    Wire.endTransmission(true);                 // Send it

    Wire.beginTransmission(MPU);                // Another message to the MPU
    Wire.write(0x1C); // Configure the Accelerometer
    Wire.write(0x10); //Setting the full scale range of the accelerometer to +/- 8g.
    Wire.endTransmission(true);                 // Send it

    // Enable the LPF (Low Pass Filter) on the MPU, this will allow us to ignore noise from things like the
    // brushless motor or servos, etc.
    Wire.beginTransmission(MPU);                // Another message to the MPU
    Wire.write(0x1A); // Talk to the LPF (Low Pass Filter) register
    Wire.write(0x03); // Use the configuration for 0x03, you can find the values on the register map.
    Wire.endTransmission(true);                 // Send it


    // Run the calibration function
    calculate_IMU_ERROR();

    // readGyro(): reads the latest X, Y, Z angular rates from the MPU-6050 and stores them in
    // gyroX, gyroY, gyroZ in degrees/second. Defined below loop().
    // Seed the trapezoidal rule with a first bias-corrected sample so the first step is not a jump from 0.
    // prevGyroX/Y/Z hold omega_0, the initial angular RATE (deg/s).
    // The initial ANGLE, theta_0, is set below in roll, pitch, and yaw.
    readGyro();                                 // Take one gyro reading
    prevGyroX = gyroX - gyroErrorX;             // Save it (minus the error) as the "previous" X rate
    prevGyroY = gyroY - gyroErrorY;             // Same for Y
    prevGyroZ = gyroZ - gyroErrorZ;             // Same for Z

    // Initiallize roll, pitch, and yaw. Set roll and pitch to the calculated accelerometer angles so we
    // can account for the error.
    // These starting values are the theta_0 values in the trapezoidal rule:
    // theta_n = theta_0 + sum of (omega_prev + omega_now) * dt/2
    calculateAccel();                           // Find the angle we're starting at, using gravity
    roll = accelAngleX;                         // Starting roll
    pitch = accelAngleY;                        // Starting pitch
    yaw = 0;                                    // We call whatever direction we're facing now 0

    // micros(): returns the number of microseconds since the Arduino started (resolution of 4 us on the Nano).
    // Used for the 1 ms sample timing because millis() is too coarse to measure dt accurately.
    previousTime = micros();                    // Remember when we started timing

    // millis(): returns the number of milliseconds since the Arduino started. Used for the 20 ms print timing.
    lastPrintTime = millis();                   // Same idea, but for printing


    //nRF Setup

    // Attach the names to their corresponding Servo pins
    left_aileron.attach(left_aileron_pin);      // attach(pin): tells the code which pin this servo is on
    right_aileron.attach(right_aileron_pin);    // Right aileron
    elevator.attach(elevator_pin);              // Elevator
    rudder.attach(rudder_pin);                  // Rudder
    throttle.attach(throttle_pin);              // Motor ESC


    // Set all the Servos to 90 degrees, they need to be at 90 degrees when we install
    // them onto the plane
    // write(angle): moves the servo to that angle in degrees
    left_aileron.write(90);                     // Center the left aileron
    right_aileron.write(90);                    // Center the right aileron
    elevator.write(90);                         // Center the elevator
    rudder.write(90);                           // Center the rudder


    
    // Check if the radio "turns on", if it doesn't, print an error message
    if(radio.begin() == false){                 // radio.begin() returns false if it can't find the radio
        Serial.println("The radio could not be detected, please check your wiring and power.");  // Tell us what went wrong
        while(true){} // Here, we stop the program from continuing, true will always
                      // be true, so we we will never go to void loop unless the wiring or
                      // power is fixed.
    }

    radio.setPALevel(RF24_PA_LOW);  // Sets the transmission power, starting with low for a bench test
    radio.setDataRate(RF24_2MBPS);  // Sets the data rate, both radios much match.
    radio.setChannel(0x2F); // This part is optional, we're setting the channel to 47 (0x2F in Hexadecimal), both radios much match

    // Set up the radio to start receiving
    radio.openReadingPipe(1, address);          // Listen on pipe 1 for messages sent to our address
    radio.startListening(); // Sets the radio to Receiver mode


    // Grab a packet before loop() so we have target angles for the first prevError
    readRadio();                                // Check for a message

    // enclosing using curly brackets allows us to switch from namespace to namespace
    {
        using namespace PID_pitch;              // Use the pitch variables inside these brackets

        prevError = pkt.target_pitch - pitch;    // Error = where we want to be - where we are
    }

    {
        using namespace PID_roll;               // Now use the roll variables

        prevError = pkt.target_roll - roll;      // Same thing for roll
    }
}

void loop(){                                    // loop() runs over and over forever, after setup()
    currentTime = micros();                     // What time is it now
    if(currentTime - previousTime < SAMPLE_PERIOD_US){  // Has it been less than 2 ms since the last time
        return; // Restart void loop repeatedly until we reach 2ms (2000 microseconds)
    }

    dt = (currentTime - previousTime) / 1000000.0; //time between samples, dt.
    previousTime = currentTime;                 // Save this time for the next round

    // readIMU takes the gyroscope and accelerometer values from the MPU and converts them into angles
    // this tells us the attitude of the plane at any given moment
    readIMU();                                  // Find our angles
    readRadio();                                // Get the pilot's latest commands


    /* Here, we will take the throttle values we get from the controller and apply it to our ESC,
     * we will also add a fail safe, so if we don't receive a signal from the transmitter for longer than 0.5s,
     * the throttle turns off, we also turn the throttle off if we have more than 20 failed IMU readings
     */
    throttle_control();                         // Run the motor


    /* Below, we will be using PID concepts as well as its equation to calculate and update the servo angles
     * to move towards the target attitude. We will be using 2 PID loops, one for roll, and another for pitch.
     */


    // PID loop for Pitch
    // using namespace PID_pitch;
    {
        using namespace PID_pitch;              // Use the pitch variables


        error = pkt.target_pitch - pitch;        // Error = the pitch we want - the pitch we have
        prop_gain = Kp * error;                 // P: bigger error means bigger correction

        // constrain(value, low, high): keeps value between low and high
        // We use constrain here and choose values so that the integral
        // term does not go higher than 15 degrees and not lower than -10 degrees.
        // this ensures that we don't have any servo values that are insane.
        int_gain += Ki * (error) * dt;   // Apply the Riemann sum, we could alternatively use the Trapezoidal rule.
        int_gain = constrain(int_gain,-10,15);  // Cap it between -10 and 15
        deriv_gain = (0.80 * (prevDeriv_gain) + 0.20 * (Kd * (error - prevError) / dt));  // D: slows the correction down, 80% old value + 20% new so it isn't jumpy

        response = base_angle + (prop_gain + int_gain + deriv_gain);  // Add P, I, and D on top of center (90)
        response = constrain(response, base_angle - 27, base_angle + 17);  // Don't let the elevator move further than -27 and 17, these values are arbitrary

        elevator.write(response);               // Move the elevator

        Serial.print(" Pitch Error: ");
        Serial.print(error);

        prevError = error;                      // Save the error for next time
        prevDeriv_gain = deriv_gain;            // Save the D term for next time
    }

    // PID loop for Roll, the ailerons move opposite to each other (180 - response)
    {
        using namespace PID_roll;               // Use the roll variables

        // readIMU takes the gyroscope and accelerometer values from the MPU and converts them into angles
        // this tells us the attitude of the plane at any given moment


        error = pkt.target_roll - roll;          // Error = the roll we want - the roll we have
        prop_gain = Kp * error;                  // P: bigger error means bigger correction
        // We use constrain here and choose values so that the integral
        // term does not go higher than 8 degrees and not lower than -6 degrees.
        // this ensures that we don't have any servo values that are insane.
        // note that these max/min values are arbitrary and you just need to pick realistic values
        int_gain += Ki * (error) * dt;   // Apply the Riemann Summ
        int_gain = constrain(int_gain, -6, 8);  // Cap it between -6 and 8
        deriv_gain = (0.80 * (prevDeriv_gain) + 0.20 * (Kd * (error - prevError) / dt));  // D: same as pitch

        response = base_angle + (prop_gain + int_gain + deriv_gain);   // add the PID terms to the previous servo angle as the response
        response = constrain(response, base_angle - 14, base_angle + 20);  // Don't let the ailerons rotate past -14 and 20

        left_aileron.write(response);           // Move the left aileron
        right_aileron.write(180 - response);    // The right one goes the opposite way

        Serial.print(" Roll Error: ");
        Serial.println(error);

        prevError = error;                      // Save the error for next time
        prevDeriv_gain = deriv_gain;            // Save the D term for next time
    }

    // Yaw damper, pushes the rudder against the yaw so the nose doesn't keep wandering
    {
        using namespace Yaw_damper;             // Use the yaw damper variables

        response = - (Kd * gyroZ);                // The minus sign means we push the opposite way
        response = constrain(response, -20, 20);  // At most 20 degrees either way
        rudder.write(base_angle + response);    // Move the rudder, starting from center
    }
}


// Reads the accelerometer and stores the values in accelX, accelY, accelZ (g)
void readAccel(){
    Wire.beginTransmission(MPU);                // Start a message to the MPU
    Wire.write(0x3B);                           // 0x3B is where the accelerometer data starts
    Wire.endTransmission(false);                // false means keep the line open, we want to read next

    // Wire.requestFrom(address, quantity, stop): asks for this many bytes, returns how many we actually got
    if(Wire.requestFrom(MPU, 6, true)!= 6){     // Ask for 6 bytes (2 each for X, Y, Z), != 6 means something went wrong
        failedReads++;                          // Count the failure (++ adds 1)
        Accel_OK = false;                       // Mark this read as bad
        return;                                 // Leave the function early
    }

    else{                                       // We got all 6 bytes
        // Wire.read(): takes the next byte, high byte first, so we shift it 8 bits and add the low byte
        int16_t accel_rawX = Wire.read() << 8 | Wire.read();  // Raw X
        int16_t accel_rawY = Wire.read() << 8 | Wire.read();  // Raw Y
        int16_t accel_rawZ = Wire.read() << 8 | Wire.read();  // Raw Z

        accelX = accel_rawX / ACCELEROMETER_SENSITIVITY;  // Convert the raw number into g (1 g is gravity)
        accelY = accel_rawY / ACCELEROMETER_SENSITIVITY;  // Same for Y
        accelZ = accel_rawZ / ACCELEROMETER_SENSITIVITY;  // Same for Z

        Accel_OK = true;                        // Mark this read as good
        failedReads = 0;                        // Reset the failure count
    }
}

// Reads the gyro and stores the values in gyroX, gyroY, gyroZ (degrees/second)
void readGyro(){
    Wire.beginTransmission(MPU);                // Start a message to the MPU
    Wire.write(0x43);                           // 0x43 is where the gyro data starts
    Wire.endTransmission(false);                // Keep the line open so we can read

    if(Wire.requestFrom(MPU, 6, true) != 6){    // Ask for 6 bytes, did we get fewer
        failedReads++;                          // Count the failure
        Gyro_OK = false;                        // Mark this read as bad
    }
    else{                                       // We got all 6 bytes
        int16_t gyro_rawX = Wire.read() << 8 | Wire.read();  // Raw X
        int16_t gyro_rawY = Wire.read() << 8 | Wire.read();  // Raw Y
        int16_t gyro_rawZ = Wire.read() << 8 | Wire.read();  // Raw Z

        gyroX = gyro_rawX / GYRO_SENSITIVITY;   // Convert the raw number into degrees/second
        gyroY = gyro_rawY / GYRO_SENSITIVITY;   // Same for Y
        gyroZ = gyro_rawZ / GYRO_SENSITIVITY;   // Same for Z

        Gyro_OK = true;                         // Mark this read as good
        failedReads = 0;                        // Reset the failure count
    }
}

// Averages the readings while the plane sits flat and still, that average is the error we subtract later
void calculate_IMU_ERROR(){
    accelErrorX = 0;                            // Start every total at 0 before we add to it
    accelErrorY = 0;
    accelErrorZ = 0;

    gyroErrorX = 0;                             // Same for the gyro totals
    gyroErrorY = 0;
    gyroErrorZ = 0;

    // Calibrate the accelerometer
    for(c = 0; c < CALIBRATION_STEPS; c++){     // Repeat 200 times, c counts how many we've done
        readAccel();                            // Take a reading

        if(Accel_OK == false){                  // If it failed
            c--;                                // Redo this one (c-- takes 1 off the counter)
        }

        else{                                   // If it worked
            accelErrorX += accelX;              // Add it to the total (+= means add onto)
            accelErrorY += accelY;              // Same for Y
            accelErrorZ += accelZ;              // Same for Z
        }

        delay(2); // Wait 2ms before taking another sample (same as dt)
    }

    // Callibrate the gyroscope
    for(c = 0; c < CALIBRATION_STEPS; c++){     // Another 200, this time for the gyro
        readGyro();                             // Take a reading
        if(Gyro_OK == false){                   // If it failed
            c--;                                // Redo this one
        }

        else{                                   // If it worked
            gyroErrorX += gyroX;                // Add it to the total
            gyroErrorY += gyroY;                // Same for Y
            gyroErrorZ += gyroZ;                // Same for Z
        }

        delay(2); // Wait 2ms before taking another sample (same as dt)
    }

    accelErrorX /= CALIBRATION_STEPS;           // Total / 200 = average (/= means divide and save)
    accelErrorY /= CALIBRATION_STEPS;           // Same for Y
    accelErrorZ = accelErrorZ/CALIBRATION_STEPS - 1.0;  // Need to subtract one since the gyro sitting flat on a desk
                                                        // reads +1.0g, so we subtract 1.0 to get the proper error.

    gyroErrorX /= CALIBRATION_STEPS;            // Average gyro error for X
    gyroErrorY /= CALIBRATION_STEPS;            // Same for Y
    gyroErrorZ /= CALIBRATION_STEPS;            // Same for Z
}

// Reads the accelerometer, removes the error, then calculates the roll and pitch angles from gravity
void calculateAccel(){
    readAccel();                                // Take a reading
    if(Accel_OK == false){}                     // If it failed, do nothing and keep the old values
    else{
        accelX -= accelErrorX;                  // Take the error out of X
        accelY -= accelErrorY;                  // Same for Y
        accelZ -= accelErrorZ;                  // Same for Z
    }


    /* Why pitch has a minus sign but roll doesn't:
     *
     * The gyro decides which direction is "positive" using the right-hand rule: point your right
     * thumb along the axis arrow on the board, and the way your fingers curl is a positive rotation.
     * The accelerometer just measures which way is "up" (+1 g on whichever axis points at the ceiling).
     *
     * Roll (rotation about X):
     *   Thumb along the X arrow, curl your fingers -> the Y end of the board goes UP.
     *   Y pointing up makes accelY positive, so atan2(accelY, accelZ) is positive.
     *   Gyro says +, accelerometer says +  -> they agree, no minus needed.
     *
     * Pitch (rotation about Y):
     *   Thumb along the Y arrow, curl your fingers -> the X end of the board goes DOWN.
     *   X pointing toward the floor makes accelX negative, so atan2(accelX, ...) is negative.
     *   Gyro says +, accelerometer says -  -> they disagree, so we flip the accelerometer's sign.
     *
     * Neither sensor is wrong. For X the finger curl lifts Y, for Y the finger curl drops X, and the
     * complementary filter needs both sensors to agree on which way is positive.
     */
    // atan2(y, x): the angle in radians, we multiply by 180/PI to get degrees
    accelAngleX = atan2(accelY,accelZ) * 180 / PI;  // Roll, from how gravity splits between Y and Z
    accelAngleY = -atan2(accelX, sqrt(square(accelZ) + square(accelY))) * 180 / PI;  // Pitch, from how much gravity lands on X
}

// Reads the newest packet from the transmitter into pkt, if there is one
void readRadio(){
    radioTime = micros();                       // Note the time we checked

    // radio.available(): true if a packet is waiting to be read
    if(radio.available()){
    // radio.read(where, size): copies the packet into pkt, sizeof(pkt) is its size in bytes
        radio.read(&pkt, sizeof(pkt));          // The & means "put it here, in pkt"

        // Constrain these as a safety measure, someone might have a remote with the same address and it could bad packets
        // to our plane.
        pkt.target_pitch = constrain(pkt.target_pitch, -90, 90);
        pkt.target_roll = constrain(pkt.target_roll, -90, 90);
        pkt.target_throttle = constrain(pkt.target_throttle, 1000, 2000);

        lastPacketTime = radioTime;             // Remember when we last heard from the controller
    }

    /*  if(millis() - lastPrintTime >= PRINT_PERIOD_MS){  // Has it been 20 ms since the last print
        lastPrintTime = millis();               // Remember when we printed

        Serial.print("Target Pitch ");
        Serial.print(pkt.target_pitch);
        Serial.print(" Target roll: ");
        Serial.print(pkt.target_roll);
        Serial.print(" Target Throttle: ");
        Serial.println(pkt.target_throttle);
    }
    */

}

// Sends the throttle to the ESC, unless one of the fail safes kicks in
void throttle_control(){

    if(failedReads >= MAX_FAILED_READS){        // Too many failed sensor reads in a row
        throttle.writeMicroseconds(1000);       // This turns the motor off, for we use write microseconds here because
                                                // it is "finer", meaning we have more controll over the throttle
                                                // it starts at 1000 us instead of 0 because the esc needs to be able to 
                                                // tell the difference between 0 throttle and no signal at all.
    }

    // If we pass the first failsafe criteria then we check if we haven't heard from
    // the radio for 0.5s, if we haven't, then we turn off the throttle
    else if(radioTime - lastPacketTime >= RADIO_TIMEOUT && !radio.available()){  
        throttle.writeMicroseconds(1000);     
    }

    else{                                 
                        
        throttle.writeMicroseconds(pkt.target_throttle);                  // Set the remote to what we received from the remote asked for
    }
}

// Gets the roll, pitch, and yaw of the plane, and prints them every PRINT_PERIOD_MS
void readIMU(){
    // Calibrate the GyroX, Y, Z values to account for error
    readGyro();                                 // Take a gyro reading
    if(Gyro_OK == false){}                      // If it failed, skip the angle math this time
    else{
        gyroX -= gyroErrorX;                    // Take the error out of X
        gyroY -= gyroErrorY;                    // Same for Y
        gyroZ -= gyroErrorZ;                    // Same for Z


        // Calculate the angles that the accelerometer gives us
        calculateAccel();

        /* Use the trapezoidal rule + a complementary filter to calculate the Angles
         *
         *
         * The complementary filter can be calculated using this formula:
         * comp_filter = 0.5/(0.5 + dt); where the 1.00 - comp_filter is the value we multiply the
         * accelerometer by. Usually we use 0.96(Gyro) and 0.04(Accel), meaning we trust the Gyro 96%
         * and the Accelerometer 4%, here we trust the gyro a lot more so the accelerometer doesn't
         * pull our angle too often.
         *
         * We can only apply the complementary filter for pitch and roll.
         * We need to account for the fact that the roll is the gyroscope corrected by the accelerometer,
         * so we need to use the corrected roll rather than just the previous gyroscope angle.
         */

        float comp_filter = 0.5/(0.5 + dt);     // How much we trust the gyro (close to 1)

        roll = ((comp_filter) * (roll + (gyroX + prevGyroX) * (dt / float(2))))  // Old roll + how far we turned (rate x time),
             + (1.00 - comp_filter) * accelAngleX;  // plus a tiny nudge toward the accelerometer

        pitch = ((comp_filter) * (pitch + (gyroY + prevGyroY) * (dt / float(2))))  // Same thing for pitch,
              + (1.00-comp_filter) * accelAngleY;  // with the pitch angle from the accelerometer

        yaw += (dt / float(2)) * (prevGyroZ + gyroZ);  // Yaw is gyro only, gravity can't tell us which way we're facing

        prevGyroX = gyroX;                      // Save these rates for next time
        prevGyroY = gyroY;                      // Same for Y
        prevGyroZ = gyroZ;                      // Same for Z
    }
    
    

    // Gyro-Readings, Uncomment this section out when needed.
    /*


    // Only print every so often, printing every loop would slow everything down
    if(millis() - lastPrintTime >= PRINT_PERIOD_MS){  // Has it been 20 ms since the last print
    lastPrintTime = millis();               // Remember when we printed

        Serial.print("Roll: ");                 // print() writes text to the Serial Monitor
        Serial.print(roll);                     // Then the number
        Serial.print("   |Pitch: ");
        Serial.print(pitch);
        Serial.print("   |Yaw: ");
        Serial.println(yaw);                    // println() also starts a new line 
        
        Serial.print("dt: ");
         Serial.println(dt*1000000); use this to check for the sampling period
         

                 
    }

    */

    
    
}
