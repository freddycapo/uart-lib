#ifndef UART_MSGS
#define UART_MSGS

#include <assert.h>
#include <stdint.h>

typedef uint8_t msg_id_t;

/*
 * All multi-byte fields are little endian (native on both STM32 and Pi).
 * Timestamps are the STM32 32-bit 1 MHz timer, captured at sample time.
 */

/*
 * Wheel encoders: GA25-370 hall encoder, 11 pulses per motor revolution per
 * channel, x4 in quadrature (TIM encoder mode TI12).
 * The gear ratio depends on the motor variant: 34 is an ASSUMPTION, check it
 * by turning a wheel 10 times by hand and reading TIM2->CNT.
 * Only the Pi needs this (rad/s <-> ticks/s); the wire always carries ticks.
 */
#define ENCODER_PPR_MOTOR        11
#define ENCODER_QUADRATURE       4
#define ENCODER_GEAR_RATIO       34.0f
#define ENCODER_TICKS_PER_REV    (ENCODER_PPR_MOTOR * ENCODER_QUADRATURE * ENCODER_GEAR_RATIO)

#pragma pack(push, 1)

/* ---------------- STM -> Pi, telemetry (0x01 - 0x3F) ---------------- */

/* MPU6050 raw samples, 200 Hz */
typedef struct {
    uint32_t timestamp;
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
} ImuMsg;
static_assert(sizeof(ImuMsg) == 16, "ImuMsg wire size changed");

/* Wheel state, 100 Hz from the PID loop */
typedef struct {
    uint32_t timestamp;
    int32_t ticks_left;   // cumulative encoder ticks, never reset (wraps)
    int32_t ticks_right;
    int16_t duty_left;    // applied duty, signed permille (-1000..1000)
    int16_t duty_right;
} WheelMsg;
static_assert(sizeof(WheelMsg) == 16, "WheelMsg wire size changed");

/* VL53L0X ranges, all parallel to the ground */
enum {
    RANGE_LEFT = 0,
    RANGE_FRONT = 1,
    RANGE_RIGHT = 2,
    RANGE_COUNT = 3
};

typedef struct {
    uint32_t timestamp;
    uint16_t range_mm[RANGE_COUNT]; // indexed by RANGE_*
    uint8_t valid_mask;             // bit (1 << RANGE_*) set if that reading is valid
} RangeMsg;
static_assert(sizeof(RangeMsg) == 11, "RangeMsg wire size changed");

/* StatusMsg.flags bits */
enum {
    STATUS_ARMED = 1u << 0,            // motors enabled
    STATUS_WATCHDOG_TRIPPED = 1u << 1, // no DRIVE received in time, motors stopped
    STATUS_OBSTACLE_STOP = 1u << 2,    // local obstacle reflex is holding the motors
    STATUS_IMU_ERR = 1u << 3,
    STATUS_TOF_ERR = 1u << 4,
    STATUS_SERVO_ERR = 1u << 5
};

/* STM state and link health, 2 Hz and immediately when flags change */
typedef struct {
    uint32_t timestamp;
    uint16_t flags;        // STATUS_* bits
    uint16_t cobs_errors;  // counters of rejected frames, by frame_status_t
    uint16_t crc_errors;
    uint16_t id_errors;
    uint16_t len_errors;
    uint16_t rx_overruns;  // UART overrun / RX buffer full
} StatusMsg;
static_assert(sizeof(StatusMsg) == 16, "StatusMsg wire size changed");

/* ---------------- Pi -> STM, periodic (0x40 - 0x7F) ---------------- */

/*
 * Pan/tilt head, Feetech STS3215 on USART2.
 * The STM converts to servo steps: steps = 2048 + angle_cdeg * 4096 / 36000.
 * Limits are stored in the servos (tilt 1745..2335, pan 1481..2595).
 */
typedef struct {
    uint8_t servo_id;   // STS3215 bus ID: 1 = tilt, 2 = pan
    int16_t angle_cdeg; // hundredths of degree from center (e.g. -1250 = -12.50 deg)
} ServoMsg;
static_assert(sizeof(ServoMsg) == 3, "ServoMsg wire size changed");

/*
 * Wheel speed setpoints for the STM PID. Sent at a fixed rate (20-50 Hz), also
 * when stopped: it feeds the STM watchdog (~250 ms).
 */
typedef struct {
    int32_t speed_left;  // ticks/s
    int32_t speed_right; // ticks/s
} DriveMsg;
static_assert(sizeof(DriveMsg) == 8, "DriveMsg wire size changed");

/* ---------------- Pi -> STM, one-shot, ACKed (0x80 - 0xBF) ---------------- */

enum {
    MODE_DISARMED = 0, // motors off; state at boot and after a watchdog trip
    MODE_ARMED = 1     // motors follow DRIVE; also clears STATUS_WATCHDOG_TRIPPED
};

typedef struct {
    uint8_t mode; // MODE_*
} SetModeMsg;
static_assert(sizeof(SetModeMsg) == 1, "SetModeMsg wire size changed");

/* Speed PID gains, same for both wheels */
typedef struct {
    float kp, ki, kd;
    uint16_t duty_max_permille; // duty cap (6 V motors), 0..1000
} SetPidMsg;
static_assert(sizeof(SetPidMsg) == 14, "SetPidMsg wire size changed");

/* Local obstacle reflex on the front ToF */
typedef struct {
    uint16_t stop_mm; // stop forward motion below this front range
    uint8_t enabled;  // 0 = reflex off (bench tests)
} SetObstacleMsg;
static_assert(sizeof(SetObstacleMsg) == 3, "SetObstacleMsg wire size changed");

/* ---------------- System (0xF0 - 0xFF) ---------------- */

enum {
    ACK_OK = 0,
    ACK_ERR_VALUE = 1, // a field is out of range
    ACK_ERR_STATE = 2  // command not allowed in the current state
};

/* STM -> Pi, reply to every one-shot command */
typedef struct {
    msg_id_t acked_id;
    uint8_t acked_seq;
    uint8_t status; // ACK_*
} AckMsg;
static_assert(sizeof(AckMsg) == 3, "AckMsg wire size changed");

#pragma pack(pop)

/**
 * define a list of messages, with a name, the corresponding id byte, and the Msg struct.
 *
 * ID ranges:
 *   0x01 - 0x3F  STM -> Pi, telemetry
 *   0x40 - 0x7F  Pi -> STM, periodic commands
 *   0x80 - 0xBF  Pi -> STM, one-shot commands (ACKed)
 *   0xF0 - 0xFF  system (ACK)
 */
#define MSG_LIST(X)                          \
    X(IMU, 0x01, ImuMsg)                     \
    X(WHEEL, 0x02, WheelMsg)                 \
    X(RANGE, 0x03, RangeMsg)                 \
    X(STATUS, 0x04, StatusMsg)               \
    X(SERVO, 0x40, ServoMsg)                 \
    X(DRIVE, 0x41, DriveMsg)                 \
    X(SET_MODE, 0x80, SetModeMsg)            \
    X(SET_PID, 0x81, SetPidMsg)              \
    X(SET_OBSTACLE, 0x82, SetObstacleMsg)    \
    X(ACK, 0xF0, AckMsg)

/*
 * Message ID constants, one per entry of MSG_LIST. X generates:
 *     MSG_ID_IMU = 0x01,
 *     MSG_ID_SERVO = 0x40,
 * The values always fit in a msg_id_t (1 byte), which is what goes on the wire.
 */
enum {
#define X(name, id, type) MSG_ID_##name = id,
    MSG_LIST(X)
#undef X
};

/*
 * Returns the expected payload size (in bytes) of the message with the given
 * ID, or -1 if the ID is unknown. Used by the decoder to reject bad frames.
 *
 * For every entry of MSG_LIST, X generates one line:
 *     case 0x01: return (int)sizeof(ImuMsg);
 *     case 0x40: return (int)sizeof(ServoMsg);
 */
static inline int msg_payload_size(msg_id_t msg_id) {
    switch (msg_id) {

        #define X(name, id, type) \
            case id:              \
                return (int)sizeof(type);
                MSG_LIST(X) // chiamo la macro sopra definita, che ha come parametro la x che definisco ora.
        #undef X

        default:
            return -1;
    }
}

/*
 * Union with one member per message, each as large as that message's struct.
 * A union is as large as its biggest member, so its sizeof is the size of the
 * largest payload. Never used to store data, only to compute the size.
 *
 * For every entry of MSG_LIST, X generates one member:
 *     uint8_t IMU[sizeof(ImuMsg)];
 *     uint8_t SERVO[sizeof(ServoMsg)];
 */
typedef union {
#define X(name, id, type) uint8_t name[sizeof(type)];
    MSG_LIST(X)
#undef X
} msg_any_payload_t;

/* Size in bytes of the largest message payload, used to size the buffers */
#define MSG_MAX_PAYLOAD_SIZE sizeof(msg_any_payload_t)


#endif // UART_MSGS
