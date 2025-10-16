#include "arduino_secrets.h"

#include "Arduino.h"
#include "Servo.h"

Servo myservo;

// Pin locations for mics, servo and potentiometers for feedback control
const int MIC_L_PIN   = A1;   // left mic 
const int MIC_R_PIN   = A3;   // right mic 
const int SERVO_PIN   = 2;    // servo

// 3 tunable potentiometers
const int POT_THRESH  = A0;   // amplitude threshold
const int POT_SPEED   = A2;   // speed of servo
const int POT_COOLDN  = A4;   // cooldown

// Sets the initial angle and target angles
int   pos              = 90;   // start centred
const int SOFT_LEFT    = 45;   // target when left is louder
const int SOFT_RIGHT   = 135;  // target when right is louder

// 
const int baseline     = 512;  // mid-ADC (simple bias)
int micL, micR;
int ampL, ampR;                // |mic - baseline|

// ---------- Tunables (live via pots) ----------
int   threshold        = 15;      // updated each loop from POT_THRESH
int   stepDegMin       = 1;        // base min step size
int   stepDegMax       = 8;        // base max step size (scaled by speed pot & amplitude)
int   stepDelayMinMs   = 5;        // min delay between steps
int   stepDelayMaxMs   = 25;       // max delay between steps
unsigned long cooldownTime = 1000; // updated each loop from POT_COOLDN

// ---------- Timing ----------
unsigned long lastTriggerTime = 0;

static inline int clampi(int x, int lo, int hi){ return (x<lo)?lo:((x>hi)?hi:x); }
static inline long mapl(long v, long inMin, long inMax, long outMin, long outMax){
  if (v < inMin) v = inMin; if (v > inMax) v = inMax;
  return outMin + (v - inMin) * (outMax - outMin) / (inMax - inMin);
}

void setup() {
  myservo.attach(SERVO_PIN);
  myservo.write(pos);
  Serial.begin(9600);
}

void loop() {
  // ---------- Read microphones ----------
  micL = analogRead(MIC_L_PIN);
  micR = analogRead(MIC_R_PIN);
  ampL = abs(micL - baseline);
  ampR = abs(micR - baseline);

  // ---------- Read pots & map to useful ranges ----------
  int pThresh  = analogRead(POT_THRESH);  // 0..1023
  int pSpeed   = analogRead(POT_SPEED);
  int pCooldn  = analogRead(POT_COOLDN);

  // Speed âaggressivenessâ base: affects step size & delay envelopes
  // We also scale by actual loudness later so amplitude still matters
  int speedScaleSteps = (int)mapl(pSpeed, 0,1023, 0, 5);   // extra degrees per step
  int speedScaleDelay = (int)mapl(pSpeed, 0,1023, 0, 10);  // reduces delay by up to 10 ms

  // ---------- Telemetry ----------
  Serial.print("L:"); Serial.print(ampL);
  Serial.print(" R:"); Serial.print(ampR);
  Serial.print(" thr:"); Serial.print(threshold);
  Serial.print(" cd(ms):"); Serial.print(cooldownTime);
  Serial.print(" pos:"); Serial.println(pos);

  unsigned long now = millis();

  // ---------- Only allow movement if cooldown expired ----------
  if (now - lastTriggerTime <= cooldownTime) return;

  // ---------- Decide direction: left vs right & strong enough ----------
  bool leftLouder  = (ampL > ampR);
  int  peakAmp     = max(ampL, ampR);
  int  diffAmp     = abs(ampL - ampR);

  // Require one side to be above threshold AND a clear difference
  // You can tighten this by using (peakAmp > threshold && diffAmp > threshold)
  if (!((peakAmp > threshold) && (diffAmp > threshold))) return;

  // ---------- Soft target (no hard constraint except 0..180 clamps) ----------
  int target = leftLouder ? SOFT_LEFT : SOFT_RIGHT;

  // ---------- Speed mapping: louder & more imbalanced => faster ----------
  // Normalize amplitude approximately to 0..1 using 800 as a rough âloudâ cap
  float loudNorm = (float)clampi(peakAmp, 0, 800) / 800.0f;
  float diffNorm = (float)clampi(diffAmp, 0, 800) / 800.0f;
  float drive    = 0.5f * (loudNorm + diffNorm);   // 0..1

  // Step size (degrees per step)
  int stepDeg = stepDegMin + (int)round((stepDegMax - stepDegMin) * drive) + speedScaleSteps;
  stepDeg = clampi(stepDeg, 1, 12);

  // Delay between steps (ms) â faster when louder & higher speed pot
  int stepDelay = stepDelayMaxMs - (int)round((stepDelayMaxMs - stepDelayMinMs) * drive) - speedScaleDelay;
  stepDelay = clampi(stepDelay, 2, 40);

  // ---------- Move once toward target (allow overshoot headroom, clamp 0..180) ----------
  if (pos > target) {
    while (pos > target) {
      pos -= stepDeg;
      if (pos < HARD_MIN) pos = HARD_MIN;   // hard safety
      myservo.write(pos);
      delay(stepDelay);
      if (pos == HARD_MIN) break;
    }
  } else if (pos < target) {
    while (pos < target) {
      pos += stepDeg;
      if (pos > HARD_MAX) pos = HARD_MAX;   // hard safety
      myservo.write(pos);
      delay(stepDelay);
      if (pos == HARD_MAX) break;
    }
  }

  lastTriggerTime = now; // start cooldown so servo noise doesn't contaminate readings
}