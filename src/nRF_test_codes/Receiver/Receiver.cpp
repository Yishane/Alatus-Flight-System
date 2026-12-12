#include <Arduino.h>
#include <RF24.h>


RF24 radio(9, 10); // Pins 9 and 10, connected to CE and CSN, respectively
const byte address[6] = "00001"; // Here we use a 6 byte bit, but we are only sending the first 5 bytes
                                 // When we use "00001", a string in C always has a hidden end marker (a null byte)
                                 // Alternatively, we could write:    const byte address[5] = {0,0,0,0,1};


void setup(){

    Serial.begin(115200);


    // Check if the radio "turns on", if it doesn't, print an error message
    if(radio.begin() == false){

        Serial.println("The radio could not be detected, please check your wiring and power.");
        while(true){} // Here, we stop the program from continuing, true will always
                      // be true, so we we will never go to void loop unless the wiring or
                      // power is fixed.
    }

    radio.setPALevel(RF24_PA_LOW);  // Sets the transmission power, starting with low for a bench test
    radio.setDataRate(RF24_2MBPS);  // Sets the data rate, both radios much match.
    radio.setChannel(0x2F); // This part is optional, we're setting the channel to 47 (0x2F in Hexadecimal), both radios much match

    // Set up the radio to start receiving
    radio.openReadingPipe(1, address);
    radio.startListening(); // Sets the radio to Receiver mode


}


// Waits for an angle from the transmitter and prints it
void loop(){

  int angle;

  if(radio.available()){

    radio.read(&angle, sizeof(angle));
    Serial.print("Received: ");
    Serial.println(angle);

  }


  delay(1000);

}
