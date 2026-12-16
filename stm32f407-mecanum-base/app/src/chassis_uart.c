#include "permit.h"
#include "chassis_uart.h"
#include "battery.h"
#include "chassis.h"
#include "gamepad.h"
#include "usart.h"

#if RF4_BOARD_F4C26
#include "mpu6050.h"
#else
#include "qmi8658.h"
#endif

#include <stdio.h>
#include <string.h>

enum {
    FRAME_SYNC_FIRST = 0xAA,
    FRAME_SYNC_SECOND = 0x55,
    FRAME_END = 0x7D,
    FRAME_ESTOP_COMMAND = 0x51,
    FRAME_LEGACY_RESET_COMMAND = 0x6F,
    FRAME_MIN_SIZE = 5,
    FRAME_MAX_SIZE = 30,
    FEEDBACK_SIZE = 36,
    FEEDBACK_ADC_SENSE_OFFSET = 20,
    FEEDBACK_ADC_REFERENCE_OFFSET = 22,
    FEEDBACK_BATTERY_MV_OFFSET = 24,
    FEEDBACK_IMU_STATUS_OFFSET = 26,
    FEEDBACK_IMU_ID_LOW_OFFSET = 27,
    FEEDBACK_IMU_ID_HIGH_OFFSET = 28,
    FEEDBACK_BATTERY_OFFSET = 32,
    FEEDBACK_STATUS_OFFSET = 33,
    FEEDBACK_CHECKSUM_OFFSET = 34,
    FEEDBACK_IMU_VALID = 0x01,
    FEEDBACK_SERIAL_TIMED_OUT = 0x02,
    FEEDBACK_BATTERY_VALID = 0x04,
    FEEDBACK_ESTOP_LATCHED = 0x08,
    FEEDBACK_SERIAL_INHIBITED = 0x10,
    FEEDBACK_HAS_DIAGNOSTICS = 0x40,
    FEEDBACK_HAS_SERIAL_WATCHDOG = 0x80
};

typedef struct {
    UART_HandleTypeDef *uart;
    bool use_dma;
    uint8_t byte;
} ReceivePort;

/* USART2 accepts only binary frames in the permit lab. */
static ReceivePort receive_ports[] = {
    {&huart2, true, 0},
    {&huart1, true, 0},
    {&huart3, false, 0},
    {&huart4, false, 0},
    {&huart6, false, 0}
};

static uint8_t binary_frame[FRAME_MAX_SIZE];
static uint8_t binary_size;
static uint8_t binary_checksum;
static volatile bool emergency_stop_requested;
static char text_command[1024];
static const ReceivePort *text_owner;
static uint16_t text_size;
static bool text_from_primary;
static volatile bool text_ready;
static uint8_t feedback_frame[FEEDBACK_SIZE + PAD_TRAILER_SIZE] = {
    [0] = FRAME_SYNC_FIRST,
    [1] = FRAME_SYNC_SECOND,
    [FEEDBACK_SIZE - 1] = FRAME_END
};

static void start_receive(ReceivePort *port)
{
    if (port->use_dma)
        HAL_UART_Receive_DMA(port->uart, &port->byte, 1);
    else
        HAL_UART_Receive_IT(port->uart, &port->byte, 1);
}

void ChassisUart_StartPrimaryReceive(void)
{
    start_receive(&receive_ports[0]);
}

void ChassisUart_StartAuxiliaryReceive(void)
{
    for (unsigned int index = 1; index < sizeof(receive_ports) / sizeof(receive_ports[0]); ++index)
        start_receive(&receive_ports[index]);
}

bool ChassisUart_TakeEmergencyStopRequest(void)
{
    const uint32_t interrupt_state = __get_PRIMASK();
    __disable_irq();
    const bool requested = emergency_stop_requested;
    emergency_stop_requested = false;
    __set_PRIMASK(interrupt_state);
    return requested;
}

static void accept_binary_command(void)
{
    if (binary_frame[3] == FRAME_ESTOP_COMMAND && binary_frame[2] == FRAME_MIN_SIZE)
    {
        Permit_Revoke();
        emergency_stop_requested = true;
    }
    else if (binary_frame[3] == PERMIT_TYPE && binary_frame[2] == PERMIT_SIZE)
    {
        Permit_Receive(binary_frame);
    }
    else
    {
        Permit_Revoke();
        if (binary_frame[3] == FRAME_LEGACY_RESET_COMMAND
            && binary_frame[2] > FRAME_MIN_SIZE && binary_frame[4] == 100U)
            Chassis_SetTargetVelocity(0, 0, 0);
    }
}

static bool receive_binary_byte(uint8_t byte)
{
    static uint32_t last_byte_ms;
    const uint32_t now = HAL_GetTick();
    if (binary_size && now - last_byte_ms > 12U)
    {
        binary_size = 0U;
        Permit_Revoke();
    }
    last_byte_ms = now;
    if (binary_size < 2U)
    {
        const uint8_t sync = binary_size == 0U ? FRAME_SYNC_FIRST : FRAME_SYNC_SECOND;
        if (byte == sync)
        {
            binary_frame[binary_size++] = byte;
            return true;
        }

        Permit_Revoke();
        binary_size = (byte == FRAME_SYNC_FIRST) ? 1U : 0U;
        return binary_size != 0U;
    }

    if (binary_size == 2U)
    {
        if (byte < FRAME_MIN_SIZE || byte > FRAME_MAX_SIZE)
        {
            Permit_Revoke();
            binary_size = (byte == FRAME_SYNC_FIRST) ? 1U : 0U;
            return binary_size != 0U;
        }

        binary_frame[binary_size++] = byte;
        binary_checksum = (uint8_t)(FRAME_SYNC_FIRST + FRAME_SYNC_SECOND + byte);
        return true;
    }

    if (binary_size == binary_frame[2] - 1U)
    {
        if (byte == binary_checksum)
            accept_binary_command();
        else
            Permit_Revoke();

        binary_size = 0U;
        return true;
    }

    binary_frame[binary_size++] = byte;
    binary_checksum += byte;
    return true;
}

static void receive_text_byte(const ReceivePort *port, uint8_t byte)
{
    uint32_t interrupt_state = __get_PRIMASK();
    __disable_irq();

    if (!text_ready)
    {
        if (byte == '$')
        {
            text_owner = port;
            text_size = 0U;
        }
        if (text_owner == port)
        {
            if (text_size >= sizeof(text_command) - 1U)
            {
                text_owner = NULL;
                text_size = 0U;
            }
            else
            {
                text_command[text_size++] = (char)byte;
                if (byte == '!')
                {
                    text_command[text_size] = '\0';
                    text_owner = NULL;
                    text_from_primary = port->uart == &huart2;
                    text_ready = true;
                }
            }
        }
    }

    __set_PRIMASK(interrupt_state);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    for (unsigned int index = 0; index < sizeof(receive_ports) / sizeof(receive_ports[0]); ++index)
    {
        ReceivePort *port = &receive_ports[index];
        if (port->uart != uart)
            continue;

        const uint8_t byte = port->byte;
        if (uart == &huart2)
            (void)receive_binary_byte(byte);
        else
            receive_text_byte(port, byte);

        start_receive(port);
        return;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart2)
    {
        binary_size = 0U;
        Permit_Revoke();
        __HAL_UNLOCK(uart);
        HAL_UART_DMAStop(uart);
        ChassisUart_StartPrimaryReceive();
    }
}

static void set_text_velocity(ChassisVelocity speed, bool from_primary)
{
    Chassis_SetSerialVelocity(speed.forward_mm_s, speed.left_mm_s, speed.yaw_mrad_s, from_primary);
}

static void process_text_command(const char *command, bool from_primary)
{
    static const struct {
        const char *text;
        ChassisVelocity speed;
    } speed_commands[] = {
        {"$QJ!",  { 300,    0,     0}},
        {"$HT!",  {-300,    0,     0}},
        {"$ZPY!", {   0,  300,     0}},
        {"$YPY!", {   0, -300,     0}},
        {"$ZZ!",  {   0,    0,  1200}},
        {"$YZ!",  {   0,    0, -1200}},
        {"$TZ!",  {   0,    0,     0}},
        {"$DST!", {   0,    0,     0}}
    };

    HAL_UART_Transmit(&huart1, (const uint8_t *)command, (uint16_t)strlen(command), 1000);

    if (strcmp(command, "$DRS!") == 0)
    {
        static const uint8_t reply[10] = "hello";
        HAL_UART_Transmit(&huart1, reply, sizeof(reply), 1000);
    }
    else if (strcmp(command, "$START!") == 0)
    {
        Gamepad_ToggleDriveMode();
    }
    else if (strncmp(command, "$CAR:", 5) == 0)
    {
        int forward, left, yaw;
        if (sscanf(command, "$CAR:%d,%d,%d!", &forward, &left, &yaw) == 3
            && forward >= INT16_MIN && forward <= INT16_MAX
            && left >= INT16_MIN && left <= INT16_MAX
            && yaw >= INT16_MIN && yaw <= INT16_MAX)
        {
            const ChassisVelocity speed = {(int16_t)forward, (int16_t)left, (int16_t)yaw};
            set_text_velocity(speed, from_primary);
        }
    }
    else
    {
        for (unsigned int index = 0; index < sizeof(speed_commands) / sizeof(speed_commands[0]); ++index)
        {
            if (strcmp(command, speed_commands[index].text) == 0)
            {
                set_text_velocity(speed_commands[index].speed, from_primary);
                break;
            }
        }
    }
}

void ChassisUart_ProcessTextCommand(void)
{
    if (text_ready)
    {
        process_text_command(text_command, text_from_primary);
        text_ready = false;
    }
}

static void write_big_endian_i16(uint8_t *bytes, int16_t value)
{
    uint16_t bits = (uint16_t)value;
    bytes[0] = (uint8_t)(bits >> 8);
    bytes[1] = (uint8_t)bits;
}

void ChassisUart_PublishFeedback(void)
{
    /* USART2 has a single DMA transmit buffer. Leave it alone while busy. */
    if (huart2.gState != HAL_UART_STATE_READY)
        return;

    uint8_t status = FEEDBACK_HAS_SERIAL_WATCHDOG | FEEDBACK_HAS_DIAGNOSTICS;
#if RF4_BOARD_F4C26
    Mpu6050Sample imu = {{0, 0, 0}, {0, 0, 0}};
    Mpu6050Diagnostics diagnostics;
    if (Mpu6050_GetSample(&imu, &diagnostics))
        status |= FEEDBACK_IMU_VALID;
    feedback_frame[FEEDBACK_IMU_STATUS_OFFSET] = (uint8_t)diagnostics.status;
    feedback_frame[FEEDBACK_IMU_ID_LOW_OFFSET] = diagnostics.id[0];
    feedback_frame[FEEDBACK_IMU_ID_HIGH_OFFSET] = diagnostics.id[1];
    for (unsigned int axis = 0; axis < 3U; ++axis)
    {
        write_big_endian_i16(&feedback_frame[2U + 2U * axis], imu.acceleration_mm_s2[axis]);
        write_big_endian_i16(&feedback_frame[8U + 2U * axis], imu.angular_velocity_mrad_s[axis]);
    }
#else
    feedback_frame[FEEDBACK_IMU_STATUS_OFFSET] = 0xFFU;
    feedback_frame[FEEDBACK_IMU_ID_LOW_OFFSET] = 0xFFU;
    feedback_frame[FEEDBACK_IMU_ID_HIGH_OFFSET] = 0xFFU;
    float acceleration[3], angular_velocity[3];
    qmi8658_read_xyz(acceleration, angular_velocity);
    const unsigned int axis_order[] = {1, 0, 2};
    for (unsigned int axis = 0; axis < 3U; ++axis)
    {
        write_big_endian_i16(&feedback_frame[2U + 2U * axis], (int16_t)(acceleration[axis_order[axis]] * 1000));
        write_big_endian_i16(&feedback_frame[8U + 2U * axis], (int16_t)(angular_velocity[axis_order[axis]] * 1000));
    }
#endif
    const ChassisVelocity speed = Chassis_GetMeasuredVelocity();
    write_big_endian_i16(&feedback_frame[14], speed.forward_mm_s);
    write_big_endian_i16(&feedback_frame[16], speed.left_mm_s);
    write_big_endian_i16(&feedback_frame[18], speed.yaw_mrad_s);
    if (Chassis_SerialTimedOut())
        status |= FEEDBACK_SERIAL_TIMED_OUT;
    const ChassisMotionState motion_state = Chassis_GetMotionState();
    if (motion_state == CHASSIS_MOTION_LOCKED)
        status |= FEEDBACK_ESTOP_LATCHED;
    if (motion_state != CHASSIS_MOTION_SERIAL_ALLOWED)
        status |= FEEDBACK_SERIAL_INHIBITED;

    const BatterySample battery = Battery_GetSample();
    write_big_endian_i16(&feedback_frame[FEEDBACK_ADC_SENSE_OFFSET], (int16_t)battery.sense_raw);
    write_big_endian_i16(&feedback_frame[FEEDBACK_ADC_REFERENCE_OFFSET], (int16_t)battery.reference_raw);
    write_big_endian_i16(&feedback_frame[FEEDBACK_BATTERY_MV_OFFSET], (int16_t)battery.voltage_mv);
    if (battery.valid)
        status |= FEEDBACK_BATTERY_VALID;
    feedback_frame[FEEDBACK_BATTERY_OFFSET] = battery.percent;
    Permit_Issue(&feedback_frame[29], &feedback_frame[FEEDBACK_SIZE]);
    feedback_frame[FEEDBACK_STATUS_OFFSET] = status | PERMIT_CAPABLE;
    unsigned int checksum = 0;
    for (unsigned int index = 0; index < FEEDBACK_CHECKSUM_OFFSET; ++index)
        checksum += feedback_frame[index];
    feedback_frame[FEEDBACK_CHECKSUM_OFFSET] = (uint8_t)checksum;

    const uint16_t record_crc = Permit_Crc16(feedback_frame, sizeof(feedback_frame) - 2U);
    feedback_frame[sizeof(feedback_frame) - 2U] = (uint8_t)(record_crc >> 8);
    feedback_frame[sizeof(feedback_frame) - 1U] = (uint8_t)record_crc;
    if (HAL_UART_Transmit_DMA(&huart2, feedback_frame, sizeof(feedback_frame)) != HAL_OK)
        Permit_Revoke();
}

#ifndef C26_HOST_STUB
int fputc(int character, FILE *stream)
{
    (void)stream;
    uint8_t byte = (uint8_t)character;
    HAL_UART_Transmit(&huart1, &byte, 1, 1);
    return character;
}

int fgetc(FILE *stream)
{
    (void)stream;
    uint8_t byte;
    return HAL_UART_Receive(&huart1, &byte, 1, 1) == HAL_OK ? byte : EOF;
}

#endif
