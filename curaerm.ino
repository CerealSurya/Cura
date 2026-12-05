#include <SPI.h>
#include <Wire.h>
#include "Adafruit_DRV2605.h"
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include "proximity_protocol.h"

#define WRISTBAND_SIDE_LEFT  1
#define WRISTBAND_SIDE_RIGHT 2

// Set to WRISTBAND_SIDE_LEFT on the left band and WRISTBAND_SIDE_RIGHT on the right band.
#define WRISTBAND_SIDE WRISTBAND_SIDE_LEFT

Adafruit_DRV2605 haptic;
static QueueHandle_t distanceQueue;

struct ReceivedMeasurement {
  uint16_t sequence;
  uint16_t leftDistanceMm;
  uint16_t rightDistanceMm;
};

#if WRISTBAND_SIDE != WRISTBAND_SIDE_LEFT && \
    WRISTBAND_SIDE != WRISTBAND_SIDE_RIGHT
#error "WRISTBAND_SIDE must be WRISTBAND_SIDE_LEFT or WRISTBAND_SIDE_RIGHT"
#endif

enum ProximityLevel {
  NONE = 0,
  FAR_WARNING = 1,
  MEDIUM_WARNING = 2,
  CRITICAL_CLOSE = 3
};

static ProximityLevel levelForDistance(uint16_t distanceMm) {
  if (distanceMm == 0 || distanceMm > PROXIMITY_FAR_MAX_MM) {
    return NONE;
  }
  if (distanceMm <= PROXIMITY_CRITICAL_MAX_MM) {
    return CRITICAL_CLOSE;
  }
  if (distanceMm <= PROXIMITY_MEDIUM_MAX_MM) {
    return MEDIUM_WARNING;
  }
  return FAR_WARNING;
}

#if ESP_IDF_VERSION_MAJOR >= 5
static void onDataReceived(
    const esp_now_recv_info_t *info,
    const uint8_t *data,
    int dataLength)
#else
static void onDataReceived(
    const uint8_t *senderAddress,
    const uint8_t *data,
    int dataLength)
#endif
{
#if ESP_IDF_VERSION_MAJOR >= 5
  (void)info;
#else
  (void)senderAddress;
#endif

  if (dataLength < 0) {
    return;
  }

  ReceivedMeasurement measurement;
  if (!proximity_packet_decode(
          data,
          static_cast<size_t>(dataLength),
          &measurement.sequence,
          &measurement.leftDistanceMm,
          &measurement.rightDistanceMm)) {
    return;
  }

  xQueueOverwrite(distanceQueue, &measurement);
}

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

  distanceQueue = xQueueCreate(1, sizeof(ReceivedMeasurement));
  if (distanceQueue == nullptr) {
    Serial.println("ERROR: Could not create distance queue!");
    while (1) {
      delay(1000);
    }
  }

  if (!WiFi.mode(WIFI_STA)) {
    Serial.println("ERROR: Could not start Wi-Fi station mode!");
    while (1) {
      delay(1000);
    }
  }
  if (esp_wifi_set_channel(PROXIMITY_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
    Serial.println("ERROR: Could not set ESP-NOW Wi-Fi channel!");
    while (1) {
      delay(1000);
    }
  }

  if (esp_now_init() != ESP_OK) {
    Serial.println("ERROR: ESP-NOW initialization failed!");
    while (1) {
      delay(1000);
    }
  }

  if (esp_now_register_recv_cb(onDataReceived) != ESP_OK) {
    Serial.println("ERROR: Could not register ESP-NOW receiver!");
    while (1) {
      delay(1000);
    }
  }

  Serial.print("Ready for distance broadcasts on channel ");
  Serial.println(PROXIMITY_WIFI_CHANNEL);
  Serial.print("This band responds to the ");
#if WRISTBAND_SIDE == WRISTBAND_SIDE_LEFT
  Serial.println("left-side distance.");
#else
  Serial.println("right-side distance.");
#endif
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
  static ProximityLevel activeLevel = NONE;
  static uint32_t lastPacketAt = 0;
  static uint32_t lastAlertAt = 0;
  static bool hasMeasurement = false;
  static uint16_t currentDistanceMm = 0;

  ReceivedMeasurement measurement;
  uint32_t now = millis();
  if (xQueueReceive(distanceQueue, &measurement, 0) == pdTRUE) {
#if WRISTBAND_SIDE == WRISTBAND_SIDE_LEFT
    currentDistanceMm = measurement.leftDistanceMm;
#else
    currentDistanceMm = measurement.rightDistanceMm;
#endif
    lastPacketAt = now;
    hasMeasurement = true;
  }

  if (hasMeasurement && now - lastPacketAt > 1200U) {
    hasMeasurement = false;
    activeLevel = NONE;
  }

  if (hasMeasurement) {
    ProximityLevel newLevel = levelForDistance(currentDistanceMm);
    if (newLevel != activeLevel ||
        (newLevel != NONE && now - lastAlertAt >= 2000U)) {
      activeLevel = newLevel;
      if (newLevel != NONE) {
        Serial.print("Closest distance: ");
        Serial.print(currentDistanceMm);
        Serial.println(" mm");
        triggerProximityAlert(newLevel);
        lastAlertAt = now;
      }
    }
  }

  delay(10);
}
