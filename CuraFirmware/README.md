# Cura lidar firmware

The lidar ESP32 sends one ESP-NOW broadcast after each lidar scan. The payload
contains a version, sequence number, and separate closest nonzero left and
right distances (millimeters). Both wristband ESP32s receive the broadcast;
each uses only its assigned side's distance. No peer MAC addresses or Wi-Fi
router are needed.

The wristband sketch is `../curaerm.ino`. Install the Adafruit DRV2605 library
and upload the sketch to each band. Set `WRISTBAND_SIDE` to
`WRISTBAND_SIDE_LEFT` for the left wristband and `WRISTBAND_SIDE_RIGHT` for the
right wristband before uploading. Each receiver uses Wi-Fi channel 1 and
expects the same DRV2605L-based motor driver wiring as the test sketch.

The receiver maps distance to vibration as follows:

- 0 or greater than 2000 mm: no alert
- 1001–2000 mm: far warning
- 501–1000 mm: medium warning
- 1–500 mm: critical warning

These are initial thresholds; adjust them in `../proximity_protocol.h` for
testing and the desired operating range. The sender assigns the 45-degree
sectors in front of and behind the wearer to both bands; the remaining side
sectors are assigned to the corresponding band. Adjust
`PROXIMITY_FRONT_HALF_ANGLE_DEG` and `PROXIMITY_REAR_HALF_ANGLE_DEG` to widen or
narrow the shared zones. The zones are centered on
`PROXIMITY_LIDAR_FORWARD_ANGLE_DEG`; by default, increasing lidar angles from
that reference are treated as the left side. Calibrate the forward angle and
direction setting against the physical lidar mounting before relying on
directional alerts. All participating ESP32s must remain on the configured
ESP-NOW channel.
