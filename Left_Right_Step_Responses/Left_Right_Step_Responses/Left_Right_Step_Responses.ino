#include "arduino_secrets.h"

#include "Arduino.h"
#include "Servo.h"

Servo myservo;

int pos = 90;  // Start centered
const int mic1pin = A1;
const int mic2pin = A3;

int mic1;
int mic2;
const int baseline = 512;

int amplitude1;
int amplitude2;

const int threshold = 100;  // minimum amplitude for servo response
const unsigned long cooldownTime = 2000;  // 2 seconds
unsigned long lastTriggerTime = 0;

void setup() {
  myservo.attach(2);
  myservo.write(pos);  // starting position
  Serial.begin(9600);
}

void loop() {
  mic1 = analogRead(mic1pin);
  mic2 = analogRead(mic2pin);
  amplitude1 = abs(mic1 - baseline);
  amplitude2 = abs(mic2 - baseline);

  Serial.print("Mic1: ");
  Serial.print(amplitude1);
  Serial.print("  Mic2: ");
  Serial.println(amplitude2);

  unsigned long currentTime = millis();

  // This gives a cooldown until the next response
  if (currentTime - lastTriggerTime > cooldownTime) {

    // The if condition for moving left
    if (amplitude1 > amplitude2 && amplitude1 > threshold && pos > 0) {
      for (; pos > 0; pos -= 2) {
        myservo.write(pos);
        delay(15);
      }
      pos = 0;  // remember position
      lastTriggerTime = currentTime;
    }

    // Else if condition for moving right
    else if (amplitude2 > amplitude1 && amplitude2 > threshold && pos < 180) {
      for (; pos < 360; pos += 2) {
        myservo.write(pos);
        delay(15);
      }
      pos = 360;  // remember position
      lastTriggerTime = currentTime;
    }
  }
}
