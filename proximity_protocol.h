#ifndef PROXIMITY_PROTOCOL_H
#define PROXIMITY_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PROXIMITY_PACKET_SIZE       8U
#define PROXIMITY_PACKET_MAGIC      0xC1U
#define PROXIMITY_PACKET_VERSION    2U
#define PROXIMITY_WIFI_CHANNEL      1U

#define PROXIMITY_LIDAR_FORWARD_ANGLE_DEG 0U
#define PROXIMITY_LIDAR_INCREASING_ANGLE_IS_LEFT 1
#define PROXIMITY_FRONT_HALF_ANGLE_DEG 45U
#define PROXIMITY_REAR_HALF_ANGLE_DEG 45U

#define PROXIMITY_FAR_MAX_MM        2000U
#define PROXIMITY_MEDIUM_MAX_MM     1000U
#define PROXIMITY_CRITICAL_MAX_MM   500U

static inline void proximity_packet_encode(
    uint8_t packet[PROXIMITY_PACKET_SIZE],
    uint16_t sequence,
    uint16_t left_distance_mm,
    uint16_t right_distance_mm)
{
    packet[0] = PROXIMITY_PACKET_MAGIC;
    packet[1] = PROXIMITY_PACKET_VERSION;
    packet[2] = (uint8_t)(sequence & 0xFFU);
    packet[3] = (uint8_t)(sequence >> 8);
    packet[4] = (uint8_t)(left_distance_mm & 0xFFU);
    packet[5] = (uint8_t)(left_distance_mm >> 8);
    packet[6] = (uint8_t)(right_distance_mm & 0xFFU);
    packet[7] = (uint8_t)(right_distance_mm >> 8);
}

static inline bool proximity_packet_decode(
    const uint8_t *packet,
    size_t packet_size,
    uint16_t *sequence,
    uint16_t *left_distance_mm,
    uint16_t *right_distance_mm)
{
    if (packet == NULL ||
        sequence == NULL ||
        left_distance_mm == NULL ||
        right_distance_mm == NULL ||
        packet_size != PROXIMITY_PACKET_SIZE ||
        packet[0] != PROXIMITY_PACKET_MAGIC ||
        packet[1] != PROXIMITY_PACKET_VERSION) {
        return false;
    }

    *sequence = (uint16_t)packet[2] | ((uint16_t)packet[3] << 8);
    *left_distance_mm = (uint16_t)packet[4] | ((uint16_t)packet[5] << 8);
    *right_distance_mm = (uint16_t)packet[6] | ((uint16_t)packet[7] << 8);
    return true;
}

typedef enum {
    PROXIMITY_ANGLE_SHARED,
    PROXIMITY_ANGLE_LEFT,
    PROXIMITY_ANGLE_RIGHT
} proximity_angle_side_t;

static inline proximity_angle_side_t proximity_angle_side(uint16_t angle_deg)
{
    uint16_t relative_angle =
        (uint16_t)((angle_deg + 360U - PROXIMITY_LIDAR_FORWARD_ANGLE_DEG) % 360U);

    if (relative_angle <= PROXIMITY_FRONT_HALF_ANGLE_DEG ||
        relative_angle >= 360U - PROXIMITY_FRONT_HALF_ANGLE_DEG) {
        return PROXIMITY_ANGLE_SHARED;
    }

    uint16_t rear_start = 180U - PROXIMITY_REAR_HALF_ANGLE_DEG;
    uint16_t rear_end = 180U + PROXIMITY_REAR_HALF_ANGLE_DEG;
    if (relative_angle >= rear_start && relative_angle <= rear_end) {
        return PROXIMITY_ANGLE_SHARED;
    }

    bool increasing_side_is_left = relative_angle < 180U;
#if PROXIMITY_LIDAR_INCREASING_ANGLE_IS_LEFT
    return increasing_side_is_left ? PROXIMITY_ANGLE_LEFT : PROXIMITY_ANGLE_RIGHT;
#else
    return increasing_side_is_left ? PROXIMITY_ANGLE_RIGHT : PROXIMITY_ANGLE_LEFT;
#endif
}

#endif
