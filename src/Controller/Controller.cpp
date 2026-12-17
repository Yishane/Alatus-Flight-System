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

Packet pkt;


void deadband();
void autoflying();


void setup(){

    Serial.begin(115200);
    Serial.println("System is on");

    pinMode(button_pin, INPUT_PULLUP);
    pinMode(green_led, OUTPUT);
    pinMode(red_led, OUTPUT);

    if(!radio.begin()){

        Serial.println("Could not connect to radio, please check wiring and power");    // Print error message

        while(true){} // A loop that has a condition that is always true, so the program doesn't continue, this is what
                      // what we want since bad wiring or bad power could result in safety issues.

    }
    
    radio.openWritingPipe(address);
    radio.stopListening();
    
    radio.setPALevel(RF24_PA_LOW);
    radio.setDataRate(RF24_2MBPS);
    radio.setChannel(0x2F);

    lastSentTime = micros();
    lastPrintTime = millis();
    led_on_time = millis();

}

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


// If the joy stick is pretty much in the center, then we "assume" that it's in the center
void deadband(){

    if(abs(pkt.roll_angle) <= 5){

        pkt.roll_angle = 0;     // Setting the roll angle to 0

    }
    
    // Same here.
    if(abs(pkt.pitch_angle) <= 5){

        pkt.pitch_angle = 0;    // Setting the pitch angle to 0

    }
}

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