#include <Wire.h>
#include "Adafruit_DRV2605.h"

Adafruit_DRV2605 haptic;

// Define clear proximity levels for your RPLIDAR C1 integration later
enum ProximityLevel {
  NONE = 0,
  FAR_WARNING = 1,    // 2 tiny, gentle pulses
  MEDIUM_WARNING = 2, // 2 stronger, longer pulses
  CRITICAL_CLOSE = 3  // 1 long, very strong continuous pulse
};

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("-------------------------------------");
  Serial.println("DRV2605L Proximity Haptic Test Start");
  Serial.println("-------------------------------------");

  // Initialize I2C communication on the ESP32 (SDA = 21, SCL = 22)
  Wire.begin();

  if (!haptic.begin()) {
    Serial.println("ERROR: Could not find DRV2605L chip!");
    Serial.println("Please double check your SDA/SCL and Power wiring.");
    while (1); // Halt execution if hardware isn't found
  }

  // Configure the driver for an ERM (Eccentric Rotating Mass) motor
  haptic.selectLibrary(1);              // Library #1 is standard ERM effects
  haptic.setMode(DRV2605_MODE_INTTRIG); // Internal Trigger Mode
  
  Serial.println("Success! Testing proximity levels...");
}

// Helper function to trigger vibrations based on proximity level
void triggerProximityAlert(ProximityLevel level) {
  switch (level) {
    
    case FAR_WARNING:
      // Level 1: 2 tiny, gentle pulses
      Serial.println("Level 1 (FAR): 2 tiny pulses");
      haptic.setWaveform(0, 3);         // Tiny pulse 1 (Light Click - 60%)
      haptic.setWaveform(1, 0x80 | 15); // 150ms pause so the 2 taps are distinct
      haptic.setWaveform(2, 3);         // Tiny pulse 2 (Light Click - 60%)
      haptic.setWaveform(3, 0);         // End of sequence
      haptic.go();
      break;

    case MEDIUM_WARNING:
      // Level 2: 2 stronger, longer pulses
      Serial.println("Level 2 (MEDIUM): 2 stronger, longer pulses");
      haptic.setWaveform(0, 14);        // Longer strong pulse 1 (Strong Buzz - 100%)
      haptic.setWaveform(1, 0x80 | 15); // 150ms pause between the two pulses
      haptic.setWaveform(2, 14);        // Longer strong pulse 2 (Strong Buzz - 100%)
      haptic.setWaveform(3, 0);         // End of sequence
      haptic.go();
      break;

    case CRITICAL_CLOSE:
      // Level 3: 1 long, very strong continuous pulse (no pauses)
      // Stacking 7 heavy buzzes in a row creates one solid, sustained vibration
      Serial.println("Level 3 (CRITICAL): 1 long, very strong continuous pulse!");
      haptic.setWaveform(0, 47); // Heavy Buzz (100%)
      haptic.setWaveform(1, 47);
      haptic.setWaveform(2, 47);
      haptic.setWaveform(3, 47);
      haptic.setWaveform(4, 47);
      haptic.setWaveform(5, 47);
      haptic.setWaveform(6, 47);
      haptic.setWaveform(7, 0);  // End of sequence (slot 7 is max)
      haptic.go();
      break;

    case NONE:
    default:
      // Do nothing when path is clear
      break;
  }
}

void loop() {
  // --- SIMULATION LOOP (Replace this with your RPLIDAR C1 logic later) ---
  
  // Simulate Level 1 (2 tiny pulses)
  triggerProximityAlert(FAR_WARNING);
  delay(2500);

  // Simulate Level 2 (2 stronger, longer pulses)
  triggerProximityAlert(MEDIUM_WARNING);
  delay(2500);

  // Simulate Level 3 (1 long, continuous strong pulse)
  triggerProximityAlert(CRITICAL_CLOSE);
  delay(3500); // Gives the long continuous buzz time to finish
}