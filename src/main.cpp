/*
  Fully Interrupt-Driven Crank + Cam Simulator for Arduino Nano
  -------------------------------------------------------------
  Crank: 12 teeth/rev
  Cam: 3 teeth/720° (pattern: 0, 10, 12)
  Target RPM: up to 15,000
*/

#include "SoftwareSerial.h"
#include <Arduino.h>
#include <stdint.h>

const uint8_t CRANK_PIN = 8;
const uint8_t CAM_PIN = 9;

// Software Serial for UART bridge (pins 6=RX, 7=TX)
SoftwareSerial softSerial(6, 7); // RX, TX

// Configuration
const uint8_t CRANK_TEETH = 12;
const uint8_t CAM_TEETH = 3;
// Cam positions within 24-tooth cycle (720°): positions 0,
const uint8_t CAM_POSITIONS[CAM_TEETH] = {0, 10, 12};
const uint16_t CRANK_PULSE_WIDTH_US = 5000;
const uint16_t CAM_PULSE_WIDTH_US = 10000;

volatile double rpm = 100;

// State variables
volatile uint8_t crank_tooth_count = 0;
volatile uint32_t tooth_period_us = 0;
volatile bool crank_pulse_active = false;
volatile bool cam_pulse_active = false;
volatile uint32_t cam_pulse_start_time = 0;

/**
 * Calculate tooth period from RPM
 */
void updateToothPeriod() {
  double crank_rev_per_sec = rpm / 60.0;
  double crank_tooth_per_sec = crank_rev_per_sec * CRANK_TEETH;
  tooth_period_us = (uint32_t)(1000000.0 / crank_tooth_per_sec);
}

/**
 * Setup Timer1 for crank/cam pulse generation
 */
void setupTimer1() {
  noInterrupts();

  TCCR1A = 0; // normal mode
  TCCR1B = 0;

  // Prescaler = 8 → 16MHz/8 = 2 MHz → 0.5 us per tick
  TCCR1B |= (1 << WGM12); // CTC mode
  TCCR1B |= (1 << CS11);  // prescaler = 8

  OCR1A = (tooth_period_us * 2) - 1; // initial compare
  TIMSK1 |= (1 << OCIE1A);           // enable compare A interrupt

  interrupts();
}


void setup() {
  pinMode(CRANK_PIN, OUTPUT);
  pinMode(CAM_PIN, OUTPUT);
  digitalWrite(CRANK_PIN, HIGH);
  digitalWrite(CAM_PIN, HIGH);

  Serial.begin(115200);
  softSerial.begin(115200); // Initialize software serial at 9600 baud

  Serial.println("Crank/Cam Simulator with UART Bridge");
  Serial.println("Software Serial on pins 6(RX) and 7(TX)");

  updateToothPeriod();
  setupTimer1();
}

/**
 * Single timer interrupt-driven pulse generation
 */
ISR(TIMER1_COMPA_vect) {
  static bool crank_high = false;
  static uint32_t pulse_end_time = 0;
  static uint32_t current_time = 0;

  current_time = micros();

  if (!crank_high) {
    // Start crank pulse
    digitalWrite(CRANK_PIN, LOW);
    crank_high = true;
    pulse_end_time = current_time + CRANK_PULSE_WIDTH_US;

    // Check if we need to fire a cam pulse at this crank tooth position
    for (uint8_t i = 0; i < CAM_TEETH; i++) {
      if (crank_tooth_count == CAM_POSITIONS[i]) {
        digitalWrite(CAM_PIN, LOW);
        cam_pulse_active = true;
        cam_pulse_start_time = current_time;
        break;
      }
    }

    OCR1A = CRANK_PULSE_WIDTH_US * 2; // schedule pulse end
  } else {
    // End crank pulse
    digitalWrite(CRANK_PIN, HIGH);
    crank_high = false;

    // Advance crank tooth count (0-23 for full 720° cycle)
    crank_tooth_count++;
    if (crank_tooth_count >= (CRANK_TEETH * 2)) { // 24 teeth for 720°
      crank_tooth_count = 0;
    }

    // Schedule next crank tooth
    OCR1A = tooth_period_us * 2;
  }
}


void loop() {
  // Handle independent cam pulse width timing
  if (cam_pulse_active) {
    uint32_t current_time = micros();
    if ((current_time - cam_pulse_start_time) >= CAM_PULSE_WIDTH_US) {
      digitalWrite(CAM_PIN, HIGH);
      cam_pulse_active = false;
    }
  }

  // Bridge software serial to main serial (pins 6,7 -> USB serial)
  if (softSerial.available()) {
    while (softSerial.available()) {
      char incomingByte = softSerial.read();
      Serial.write(incomingByte);
    }
  }

  // Bridge main serial to software serial (USB serial -> pins 6,7)
  if (Serial.available()) {
    String inputString = Serial.readString();
    inputString.trim();

    // Check if it's a number (RPM adjustment)
    double new_rpm = inputString.toFloat();
    if (new_rpm > 0 && new_rpm <= 15000) {
      rpm = new_rpm;
      updateToothPeriod();
      Serial.print("RPM set to: ");
      Serial.println(rpm);
    } else {
      // Forward to software serial
      softSerial.print(inputString);
    }
  }
}
