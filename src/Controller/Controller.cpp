/* Code: This is the program to remotely control the plane, Alatus. The main logic behind this code 
 * is to convert each joystick position to an attitude to send to the plane, we then package it 
 * and send it through a radio transmitter, the nRF24L01+PA+LNA. 
 * Author: Yishane Kao
 * Date: December 16, 2026
 */


#include <Arduino.h>
#include <math.h>
#include <RF24.h>

const long TRANSMISSION_TIME = 20000;    // Send a packet eveery 20000 us, (20ms), this value is arbitrary
const long PRINTING_PERIOD_MS = 200;     // Print the values sent every 200 ms
const long LED_DELAY_MS = 1000;          // Time between blinks when the autofly is on   

const int stickX_pin = A0;         // The pin that the X axis of the joystick is attached to
const int stickY_pin = A1;         // The pin that the Y axis of the joystick is attached to
const int pot_pin = A2;            // The pin that the potentiometer is attached to
const int button_pin = 3;          // This will be the pin for the button that auto orients the plane to fly straight
const int green_led = 4;           // This led will tell us whether or not we are in autofly
const int red_led = 5;             // This led will light up whenever we have any errors

namespace autofly{

    int16_t roll_angle = 0;
    int16_t pitch_angle = 15;
    int16_t throttle = 1500;

}

// Variables to keep track of time, and to check how long it takes to send each packet, using us, but converting to ms
unsigned long presentTime, lastSentTime;    
unsigned long lastPrintTime, startOfPress;    
unsigned long led_on_time;
bool is_startup = true;
bool button_state = HIGH;
bool led_state = LOW;
bool is_autofly = false;

RF24 radio(9, 10);
const byte address[6] = "00001";     // Set up the address for the nRF, this address needs to match the address on the plane


/* This is the packet that we will send to the plane, these values will continuously get updated as
 * the joystick and potentiometer move, they will stay the same if autofly is on. Basically when we use struct
 * we are storing the values of these variables in this EXACT order, so we need to have the exact same order 
 * of variables on the avionics side.
 */
struct Packet{

    int16_t roll_angle = 0;
    int16_t pitch_angle = 0;
    int16_t throttle = 1000;

};

// Name the packet
Packet pkt;     

// Function Declarations for a detailed explanation of what each function does, please look for the corresponding
// functions below loop()
void deadband();
void autoflying();


/* In the setup we:
 * - Turn on the Serial Monitor
 * - Set all the pinModes
 * - Check if the radio is properly connected
 * - Set up the Radio
 * - Start all the timers
 */
void setup(){   

    Serial.begin(115200);
    Serial.println("System is on");
    
    // Set up the button as an input, but with pullup we set it to be HIGH, 
    // this way, HIGH is means the button isn't being pressed and LOW it is
    pinMode(button_pin, INPUT_PULLUP); 
    pinMode(green_led, OUTPUT);
    pinMode(red_led, OUTPUT);

    // Check to see if the radio turned on
    if(!radio.begin()){

        Serial.println("Could not connect to radio, please check wiring and power");    // Print error message

        while(true){} // A loop that has a condition that is always true, so the program doesn't continue, this is what
                      // what we want since bad wiring or bad power could result in safety issues.

    }
    
    // Set up a writing pipe to the address, then set the radio to transmittion mode
    radio.openWritingPipe(address);
    radio.stopListening();

    // Radio settings. The data rate and channel MUST match the avionics side or the plane won't hear us.
    // setPALevel: how strong the transmit signal is, LOW is the weaker setting, which is enough for short range
    // setDataRate: how fast bits are sent over the air, 2MBPS is the fastest option
    // setChannel: the radio frequency we use, 0x2F is 47, which is 2.400 GHz + 47 MHz = 2.447 GHz
    radio.setPALevel(RF24_PA_LOW);
    radio.setDataRate(RF24_2MBPS);
    radio.setChannel(0x2F);

    // Start all of the timers
    lastSentTime = micros();
    lastPrintTime = millis();
    led_on_time = millis();

}

/* In the loop we:
 * - Read the joystick and the potentiometer, and convert them into the attitudes we send
 * - Apply the deadband, so a joystick near the center counts as centered
 * - Check the button to turn autofly on or off, and if it's on, replace the joystick values with the autofly values
 *   and blink the green led
 * - Make sure the potentiometer starts at zero before we allow anything to be sent
 * - Send a packet to the plane every 20ms, and print what we sent every 200ms
 * - Turn on the red led if the plane doesn't reply
 */
void loop(){

    int unmapped_roll = analogRead(stickX_pin);
    int unmapped_pitch = analogRead(stickY_pin);
    int unmapped_throttle = analogRead(pot_pin);


    pkt.pitch_angle = map(unmapped_pitch, 0, 1023, -90, 90);
    pkt.roll_angle = map(unmapped_roll, 0, 1023, -90, 90);
    pkt.throttle = map(unmapped_throttle, 0, 1023, 1000, 2000);

    // If the joy stick is near the center, then we "assume" that it's in the center
    deadband();
    autoflying();


    if(pkt.throttle >= 1050 && is_startup == true){

        Serial.print("Please Set your potentiometer to zero: ");
        Serial.println(pkt.throttle);
        digitalWrite(red_led, HIGH);
        digitalWrite(green_led, LOW);
        return;

    }

    else{


        is_startup = false; 
        


        presentTime = micros();

        // wait 20ms before sending a packet
        if(presentTime - lastSentTime >= TRANSMISSION_TIME){

            digitalWrite(red_led, LOW);

            if(radio.write(&pkt, sizeof(pkt))){

                // Print the values sent every 200 ms
                if(millis() - lastPrintTime >= PRINTING_PERIOD_MS){
                    
                        Serial.println("Sent: ");
                        Serial.print("Pitch: ");
                        Serial.print(pkt.pitch_angle);
                        Serial.print(", Roll:");
                        Serial.print(pkt.roll_angle);
                        Serial.print(", Throttle:");
                        Serial.println(pkt.throttle);

                        lastPrintTime = millis();
                }
            }

            else{

                Serial.println("Receiver did not reply");
                digitalWrite(red_led, HIGH);
                digitalWrite(green_led, LOW);

            }


                lastSentTime = presentTime;
        }
    }

}


/* In deadband we:
 * - Check if the roll is within 5 of the center, and if so set it to exactly 0
 * - Do the same for the pitch
 * This way, if the joystick is pretty much in the center, then we "assume" that it's in the center
 */
void deadband(){

    if(abs(pkt.roll_angle) <= 5){

        pkt.roll_angle = 0;     // Setting the roll angle to 0

    }
    
    if(abs(pkt.pitch_angle) <= 5){

        pkt.pitch_angle = 0;    // Setting the pitch angle to 0

    }
}

/* In autoflying we:
 * - Check if the button was pressed, and if it was a real press (at least 50ms), flip autofly on or off
 * - If autofly is on, replace the joystick values with the autofly values (the throttle only if it's already above 1010)
 * - If autofly is on, blink the green led every second
 * - If autofly is off (and startup is done), keep the green led solid
 */
void autoflying(){

    // If we press the button, we record the time of the last press, and
    // we indicate that the button has been pressed.
    if(digitalRead(button_pin) == LOW && button_state == HIGH){
    
        button_state = LOW;             // Indicate that the button has been pressed
        startOfPress = millis();        // Record the time of the last press

    }

    // If we release the button, and the button state was LOW, then we run this part
    else if(digitalRead(button_pin) == HIGH && button_state == LOW){

        // check that the button press was a real press, so that we don't accidentally use autofly without meaning to
        if(millis() - startOfPress >= 50){

            // If autofly was off, turn it on
            if(is_autofly == true){
                is_autofly = false;         
            }

            // If autofly was on, turn it off
            else{

                is_autofly = true;
            }

        }

        button_state = HIGH;   // Turn the button state back to HIGH. This makes it so that the button_state is
                               // alwasy HIGH unless the button has been pressed.

    }
    


    if(is_autofly){

        // Here, we use the namespace autofly
        using namespace autofly;

            // Set the values that we send to the plane to be the autofly values
            pkt.pitch_angle = pitch_angle;      
            pkt.roll_angle = roll_angle;
        
        // This is a safety measure, make sure that the plane is already "flying" before we can use autofly
        if(pkt.throttle > 1010){

            pkt.throttle = throttle;

        }

        if(millis() - led_on_time >= LED_DELAY_MS){
            
            if(led_state == LOW){
                led_state = HIGH;
                digitalWrite(green_led, led_state);
            }

            else if(led_state == HIGH){
                led_state = LOW;
                digitalWrite(green_led, led_state);
            }

            led_on_time = millis();

        }


    }

    else if(!is_autofly && is_startup == false){

        digitalWrite(green_led, HIGH);
    }

}