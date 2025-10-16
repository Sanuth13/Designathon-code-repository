#include "arduino_secrets.h"

#include "Arduino.h"
#include "Servo.h"

Servo myservo;

// Pin locations for mics, servo and potentiometers for PID tuning 
const int MIC_L_PIN   = A1;   // left mic
const int MIC_R_PIN   = A3;   // right mic
const int KP_PIN = A0; //three potentiometers for proportional, integral and derivative gain respectively
const int KI_PIN = A2;
const int KD_PIN = A4;

// Sets the initial angle and target angles 
float pos           = 90;   
const int TARGET_LEFT  = 45;
const int TARGET_RIGHT = 135;
const int HARD_MIN     = 0;
const int HARD_MAX     = 180;


// Sets the baseline of 512 which is a reading of no noise, defines left and right mic and their amplitudes
const int baseline = 512;
int micL, micR;
int ampL, ampR;

// Sets variables for PID tuning
float Kp, Ki, Kd;
float error, prevError = 0;
float integral = 0;
float derivative;
unsigned long lastTime = 0;
float targetPos = 90;

// Sets constants for minimum amplitude for a response and a cooldown after the response 
const int threshold = 50;         // threshold which students can adjust 
const unsigned long cooldownTime = 5000; // cooldown time which students can also adjust 
unsigned long lastTriggerTime = 0;

void setup() {
  myservo.attach(2); //servo pin location
  myservo.write(pos);
  Serial.begin(9600);
}

void loop() {
  unsigned long currentTime = millis();

  // Takes mic readings and converts this to amplitudes
  micL = analogRead(MIC_L_PIN);
  micR = analogRead(MIC_R_PIN);
  ampL = abs(micL - baseline);
  ampR = abs(micR - baseline);

  // Reads the pot values 
  Kp = analogRead(KP_PIN) / 200.0;   // 0â5.0 range
  Ki = analogRead(KI_PIN) / 1000.0;  // 0â1.0 range
  Kd = analogRead(KD_PIN) / 10000.0;   // 0â5.0 range

  // Chooses a target after the cooldown and if amplitude is above the threshold
  if (currentTime - lastTriggerTime > cooldownTime) {
    if (ampL > ampR && ampL > threshold) {
      targetPos = TARGET_LEFT;
      lastTriggerTime = currentTime;
    } 
    else if (ampR > ampL && ampR > threshold) {
      targetPos = TARGET_RIGHT;
      lastTriggerTime = currentTime;
    }
  }

  // PID calculations
  float dt = (currentTime - lastTime) / 1000.0;
  if (dt <= 0) dt = 0.001;   
  if (dt > 0.05) dt = 0.05;  

  error = targetPos - pos;
  integral += error * dt;
  derivative = (error - prevError) / dt;
  float output = (Kp * error) + (Ki * integral) + (Kd * derivative);

  // Updates the servo position
  pos += output;
  pos = constrain(pos, HARD_MIN, HARD_MAX);
  myservo.write(pos);

  prevError = error;
  lastTime = currentTime;
char buffer[100];
sprintf(buffer,
        "L:%03d R:%03d | Kp:%.2f Ki:%.2f Kd:%.2f | Target:%.1f Pos:%.1f",
        ampL, ampR, Kp, Ki, Kd, targetPos, pos);
Serial.println(buffer);
  
  delay(50);
}

//As per category 2 of the UCL AI guidelines, ChatGPT was used in an assistive role to proofread our final code. 