#include "stm32f1xx_hal.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define MPU6050_ADDR       (0x68U << 1)
#define SSD1306_ADDR       (0x3CU << 1)
#define MPU6050_WHO_AM_I   0x75U
#define MPU6050_PWR_MGMT_1 0x6BU
#define MPU6050_ACCEL_XOUT 0x3BU
#define MPU6050_CONFIG     0x1AU
#define MPU6050_GYRO_CONFIG 0x1BU
#define MPU6050_ACCEL_CONFIG 0x1CU
#define COMPLEMENTARY_ALPHA 0.98f
#define GYRO_LSB_PER_DPS   131.0f
#define ACCEL_LSB_PER_G    16384.0f
#define RAD_TO_DEG         57.2957795f
#define VIEW_HALF_ANGLE    45.0f
#define BALL_RADIUS        6
#define VIEW_CENTER        32
#define CENTER_MARK_ARM    6
#define CENTER_MARK_GAP    2
#define BUTTON_DEBOUNCE_MS 25U
#define POPUP_DURATION_MS  1200U
#define CONTROL_FRAME_HEAD 0xA5U
#define CONTROL_FRAME_TAIL 0x5AU

I2C_HandleTypeDef hi2c1;
ADC_HandleTypeDef hadc1;
UART_HandleTypeDef huart1;
static uint8_t oled_buffer[128U * 64U / 8U];
static char popup_text[12];
static uint32_t popup_until;

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    GPIO_PinState last_raw;
    uint32_t raw_changed_at;
    uint8_t pressed;
} Button_t;

static Button_t button_power = {GPIOB, GPIO_PIN_12, GPIO_PIN_SET, 0U, 0U};
static Button_t button_mode = {GPIOB, GPIO_PIN_13, GPIO_PIN_SET, 0U, 0U};
static Button_t button_forward = {GPIOB, GPIO_PIN_14, GPIO_PIN_SET, 0U, 0U};
static Button_t button_backward = {GPIOB, GPIO_PIN_15, GPIO_PIN_SET, 0U, 0U};
static Button_t button_joystick = {GPIOA, GPIO_PIN_8, GPIO_PIN_SET, 0U, 0U};

static void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_ADC1_Init(void);
static void MX_USART1_UART_Init(void);
static HAL_StatusTypeDef ADC_ReadJoystick(uint16_t *x_value, uint16_t *y_value);
static int16_t Joystick_Map12Bit(uint16_t raw);
static uint8_t Button_PressedEvent(Button_t *button, uint32_t now);
static void ShowPopup(const char *text);
static void Error_Display(const char *message);

static HAL_StatusTypeDef I2C_Write(uint16_t address, uint8_t reg, const uint8_t *data, uint16_t length)
{
    uint8_t packet[17];
    if (length > 16U) return HAL_ERROR;
    packet[0] = reg;
    memcpy(&packet[1], data, length);
    return HAL_I2C_Master_Transmit(&hi2c1, address, packet, (uint16_t)(length + 1U), 100U);
}

static HAL_StatusTypeDef I2C_Read(uint16_t address, uint8_t reg, uint8_t *data, uint16_t length)
{
    HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(&hi2c1, address, &reg, 1U, 100U);
    if (status != HAL_OK) return status;
    return HAL_I2C_Master_Receive(&hi2c1, address, data, length, 100U);
}

static void OLED_Command(uint8_t command)
{
    uint8_t data[2] = {0x00U, command};
    (void)HAL_I2C_Master_Transmit(&hi2c1, SSD1306_ADDR, data, 2U, 100U);
}

static void OLED_Init(void)
{
    HAL_Delay(100U);
    const uint8_t init[] = {0xAE,0xD5,0x80,0xA8,0x3F,0xD3,0x00,0x40,0x8D,0x14,0x20,0x00,
                            0xA1,0xC8,0xDA,0x12,0x81,0x7F,0xD9,0xF1,0xDB,0x40,0xA4,0xA6,0xAF};
    for (uint32_t i = 0U; i < sizeof(init); ++i) OLED_Command(init[i]);
    memset(oled_buffer, 0, sizeof(oled_buffer));
}

static void OLED_Update(void)
{
    uint8_t packet[129];
    packet[0] = 0x40U;
    for (uint8_t page = 0U; page < 8U; ++page) {
        OLED_Command((uint8_t)(0xB0U | page));
        OLED_Command(0x00U);
        OLED_Command(0x10U);
        memcpy(&packet[1], &oled_buffer[(uint16_t)page * 128U], 128U);
        (void)HAL_I2C_Master_Transmit(&hi2c1, SSD1306_ADDR, packet, sizeof(packet), 100U);
    }
}

static void OLED_SetPixel(uint8_t x, uint8_t y)
{
    if (x < 128U && y < 64U) {
        oled_buffer[(uint16_t)(y / 8U) * 128U + x] |= (uint8_t)(1U << (y % 8U));
    }
}

static void OLED_ClearPixel(uint8_t x, uint8_t y)
{
    if (x < 128U && y < 64U) {
        oled_buffer[(uint16_t)(y / 8U) * 128U + x] &= (uint8_t)~(1U << (y % 8U));
    }
}

static const uint8_t popup_font[26][5] = {
    {0x7E,0x11,0x11,0x11,0x7E}, {0x7F,0x49,0x49,0x49,0x36}, {0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x22,0x1C}, {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x09,0x01},
    {0x3E,0x41,0x49,0x49,0x7A}, {0x7F,0x08,0x08,0x08,0x7F}, {0x00,0x41,0x7F,0x41,0x00},
    {0x20,0x40,0x41,0x3F,0x01}, {0x7F,0x08,0x14,0x22,0x41}, {0x7F,0x40,0x40,0x40,0x40},
    {0x7F,0x02,0x04,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F}, {0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06}, {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46},
    {0x46,0x49,0x49,0x49,0x31}, {0x01,0x01,0x7F,0x01,0x01}, {0x3F,0x40,0x40,0x40,0x3F},
    {0x1F,0x20,0x40,0x20,0x1F}, {0x3F,0x40,0x38,0x40,0x3F}, {0x63,0x14,0x08,0x14,0x63},
    {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43}
};

static void OLED_DrawPopup(void)
{
    uint32_t now = HAL_GetTick();
    size_t length = strlen(popup_text);
    uint8_t width, x0, y0 = 22U;

    if (length == 0U || (int32_t)(popup_until - now) <= 0) return;
    width = (uint8_t)(length * 6U + 8U);
    x0 = (uint8_t)((128U - width) / 2U);

    /* Clear the panel area so it floats above both live indicators. */
    for (uint8_t y = y0; y < (uint8_t)(y0 + 20U); ++y)
        for (uint8_t x = x0; x < (uint8_t)(x0 + width); ++x)
            OLED_ClearPixel(x, y);

    for (uint8_t x = x0; x < (uint8_t)(x0 + width); ++x) {
        OLED_SetPixel(x, y0);
        OLED_SetPixel(x, (uint8_t)(y0 + 19U));
    }
    for (uint8_t y = y0; y < (uint8_t)(y0 + 20U); ++y) {
        OLED_SetPixel(x0, y);
        OLED_SetPixel((uint8_t)(x0 + width - 1U), y);
    }

    for (size_t i = 0U; i < length; ++i) {
        char c = popup_text[i];
        if (c >= 'A' && c <= 'Z') {
            const uint8_t *glyph = popup_font[(uint8_t)(c - 'A')];
            for (uint8_t column = 0U; column < 5U; ++column)
                for (uint8_t row = 0U; row < 7U; ++row)
                    if ((glyph[column] & (uint8_t)(1U << row)) != 0U)
                        OLED_SetPixel((uint8_t)(x0 + 4U + i * 6U + column), (uint8_t)(y0 + 6U + row));
        }
    }
}

static void ShowPopup(const char *text)
{
    (void)snprintf(popup_text, sizeof(popup_text), "%s", text);
    popup_until = HAL_GetTick() + POPUP_DURATION_MS;
}

static void OLED_DrawBall(int16_t center_x, int16_t center_y)
{
    for (int16_t dy = -BALL_RADIUS; dy <= BALL_RADIUS; ++dy) {
        for (int16_t dx = -BALL_RADIUS; dx <= BALL_RADIUS; ++dx) {
            if ((dx * dx + dy * dy) <= (BALL_RADIUS * BALL_RADIUS)) {
                OLED_SetPixel((uint8_t)(center_x + dx), (uint8_t)(center_y + dy));
            }
        }
    }
}

static void OLED_DrawCenterMark(uint8_t center_x)
{
    for (int16_t offset = CENTER_MARK_GAP; offset <= CENTER_MARK_ARM; ++offset) {
        OLED_SetPixel((uint8_t)(center_x - offset), VIEW_CENTER);
        OLED_SetPixel((uint8_t)(center_x + offset), VIEW_CENTER);
        OLED_SetPixel(center_x, (uint8_t)(VIEW_CENTER - offset));
        OLED_SetPixel(center_x, (uint8_t)(VIEW_CENTER + offset));
    }
}

static void OLED_DrawTiltView(float pitch_deg, float roll_deg)
{
    const int16_t edge = 63;
    int16_t x, y;
    memset(oled_buffer, 0, sizeof(oled_buffer));

    /* 64 x 64 viewing area on the left; the rest of the OLED stays blank. */
    for (uint8_t i = 0U; i < 64U; ++i) {
        OLED_SetPixel(i, 0U);
        OLED_SetPixel(i, 63U);
        OLED_SetPixel(0U, i);
        OLED_SetPixel(63U, i);
    }

    if (roll_deg > VIEW_HALF_ANGLE) roll_deg = VIEW_HALF_ANGLE;
    if (roll_deg < -VIEW_HALF_ANGLE) roll_deg = -VIEW_HALF_ANGLE;
    if (pitch_deg > VIEW_HALF_ANGLE) pitch_deg = VIEW_HALF_ANGLE;
    if (pitch_deg < -VIEW_HALF_ANGLE) pitch_deg = -VIEW_HALF_ANGLE;

    x = (int16_t)((float)VIEW_CENTER + roll_deg * (float)(edge - 2 * BALL_RADIUS) / (2.0f * VIEW_HALF_ANGLE));
    y = (int16_t)((float)VIEW_CENTER - pitch_deg * (float)(edge - 2 * BALL_RADIUS) / (2.0f * VIEW_HALF_ANGLE));
    if (x < (1 + BALL_RADIUS)) x = (1 + BALL_RADIUS);
    if (x > (edge - 1 - BALL_RADIUS)) x = (edge - 1 - BALL_RADIUS);
    if (y < (1 + BALL_RADIUS)) y = (1 + BALL_RADIUS);
    if (y > (edge - 1 - BALL_RADIUS)) y = (edge - 1 - BALL_RADIUS);
    OLED_DrawBall(x, y);
    OLED_DrawCenterMark(VIEW_CENTER);
}

static void OLED_DrawJoystickView(int16_t x_value, int16_t y_value)
{
    const int16_t origin_x = 64;
    const int16_t edge = 63;
    const uint8_t center_x = (uint8_t)(origin_x + VIEW_CENTER);
    int16_t x, y;

    for (uint8_t i = 0U; i < 64U; ++i) {
        OLED_SetPixel((uint8_t)(origin_x + i), 0U);
        OLED_SetPixel((uint8_t)(origin_x + i), 63U);
        OLED_SetPixel((uint8_t)origin_x, i);
        OLED_SetPixel((uint8_t)(origin_x + edge), i);
    }

    x = (int16_t)(center_x + (x_value * (edge - 2 * BALL_RADIUS)) / 255);
    y = (int16_t)(VIEW_CENTER - (y_value * (edge - 2 * BALL_RADIUS)) / 255);
    if (x < (origin_x + 1 + BALL_RADIUS)) x = (origin_x + 1 + BALL_RADIUS);
    if (x > (origin_x + edge - 1 - BALL_RADIUS)) x = (origin_x + edge - 1 - BALL_RADIUS);
    if (y < (1 + BALL_RADIUS)) y = (1 + BALL_RADIUS);
    if (y > (edge - 1 - BALL_RADIUS)) y = (edge - 1 - BALL_RADIUS);
    OLED_DrawBall(x, y);
    OLED_DrawCenterMark(center_x);
}

static int16_t Joystick_Map12Bit(uint16_t raw)
{
    if (raw > 4095U) raw = 4095U;
    return (int16_t)((int32_t)(((uint32_t)raw * 255U) / 4095U) - 127);
}

static HAL_StatusTypeDef ADC_ReadJoystick(uint16_t *x_value, uint16_t *y_value)
{
    HAL_StatusTypeDef status;

    status = HAL_ADC_Start(&hadc1);
    if (status != HAL_OK) return status;
    status = HAL_ADC_PollForConversion(&hadc1, 10U);
    if (status == HAL_OK) *x_value = (uint16_t)HAL_ADC_GetValue(&hadc1);
    if (status == HAL_OK) status = HAL_ADC_PollForConversion(&hadc1, 10U);
    if (status == HAL_OK) *y_value = (uint16_t)HAL_ADC_GetValue(&hadc1);
    (void)HAL_ADC_Stop(&hadc1);
    return status;
}

static uint8_t Button_PressedEvent(Button_t *button, uint32_t now)
{
    GPIO_PinState raw = HAL_GPIO_ReadPin(button->port, button->pin);
    if (raw != button->last_raw) {
        button->last_raw = raw;
        button->raw_changed_at = now;
    }
    if ((uint32_t)(now - button->raw_changed_at) >= BUTTON_DEBOUNCE_MS) {
        uint8_t is_pressed = (raw == GPIO_PIN_RESET) ? 1U : 0U;
        if (is_pressed != button->pressed) {
            button->pressed = is_pressed;
            return is_pressed;
        }
    }
    return 0U;
}

static int8_t ClampInt8(int16_t value)
{
    if (value > 127) value = 127;
    if (value < -128) value = -128;
    return (int8_t)value;
}

static int8_t AngleToControl(float angle_deg)
{
    if (angle_deg > VIEW_HALF_ANGLE) angle_deg = VIEW_HALF_ANGLE;
    if (angle_deg < -VIEW_HALF_ANGLE) angle_deg = -VIEW_HALF_ANGLE;
    return ClampInt8((int16_t)(angle_deg * (127.0f / VIEW_HALF_ANGLE)));
}

static HAL_StatusTypeDef UART_SendControlFrame(uint8_t control, int8_t forward, int8_t turn)
{
    uint8_t frame[6];
    frame[0] = CONTROL_FRAME_HEAD;
    frame[1] = control;
    frame[2] = (uint8_t)forward;
    frame[3] = (uint8_t)turn;
    frame[4] = (uint8_t)(frame[1] + frame[2] + frame[3]);
    frame[5] = CONTROL_FRAME_TAIL;
    return HAL_UART_Transmit(&huart1, frame, sizeof(frame), 20U);
}

static void Error_Display(const char *message)
{
    (void)message;
    memset(oled_buffer, 0, sizeof(oled_buffer));
    OLED_Update();
    while (1) { HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); HAL_Delay(250U); }
}

int main(void)
{
    uint8_t who_am_i;
    uint8_t raw[14];
    int16_t accel[3], gyro[3];
    uint16_t joystick_x_raw, joystick_y_raw;
    float pitch_deg, roll_deg, accel_pitch_deg, accel_roll_deg;
    float gyro_pitch_dps, gyro_roll_dps, dt;
    uint32_t previous_tick;
    uint8_t system_on = 0U, automatic_mode = 0U, gyro_source = 0U;
    uint8_t forward_pulse_pending = 0U, backward_pulse_pending = 0U;
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_I2C1_Init();
    MX_ADC1_Init();
    MX_USART1_UART_Init();
    OLED_Init();
    if (HAL_I2C_IsDeviceReady(&hi2c1, MPU6050_ADDR, 3U, 100U) != HAL_OK) Error_Display("MPU ERROR");
    if (HAL_I2C_IsDeviceReady(&hi2c1, SSD1306_ADDR, 3U, 100U) != HAL_OK) Error_Display("OLED ERROR");
    if (I2C_Read(MPU6050_ADDR, MPU6050_WHO_AM_I, &who_am_i, 1U) != HAL_OK || (who_am_i & 0x7EU) != 0x68U) Error_Display("MPU ID ERROR");
    { const uint8_t wake = 0x00U; if (I2C_Write(MPU6050_ADDR, MPU6050_PWR_MGMT_1, &wake, 1U) != HAL_OK) Error_Display("MPU INIT ERROR"); }
    {
        const uint8_t dlpf = 0x03U;       /* 44 Hz accel / 42 Hz gyro bandwidth */
        const uint8_t full_scale = 0x00U; /* +/- 250 dps and +/- 2 g */
        if (I2C_Write(MPU6050_ADDR, MPU6050_CONFIG, &dlpf, 1U) != HAL_OK ||
            I2C_Write(MPU6050_ADDR, MPU6050_GYRO_CONFIG, &full_scale, 1U) != HAL_OK ||
            I2C_Write(MPU6050_ADDR, MPU6050_ACCEL_CONFIG, &full_scale, 1U) != HAL_OK) {
            Error_Display("MPU CONFIG ERROR");
        }
    }

    if (I2C_Read(MPU6050_ADDR, MPU6050_ACCEL_XOUT, raw, sizeof(raw)) != HAL_OK) Error_Display("MPU READ ERROR");
    for (uint8_t i = 0U; i < 3U; ++i) accel[i] = (int16_t)((raw[i * 2U] << 8) | raw[i * 2U + 1U]);
    accel_pitch_deg = atan2f(-(float)accel[0], sqrtf((float)accel[1] * (float)accel[1] + (float)accel[2] * (float)accel[2])) * RAD_TO_DEG;
    accel_roll_deg = atan2f((float)accel[1], (float)accel[2]) * RAD_TO_DEG;
    pitch_deg = accel_pitch_deg;
    roll_deg = accel_roll_deg;
    previous_tick = HAL_GetTick();
    ShowPopup("POWER OFF");

    for (;;) {
        if (I2C_Read(MPU6050_ADDR, MPU6050_ACCEL_XOUT, raw, sizeof(raw)) != HAL_OK) Error_Display("MPU READ ERROR");
        for (uint8_t i = 0U; i < 3U; ++i) accel[i] = (int16_t)((raw[i * 2U] << 8) | raw[i * 2U + 1U]);
        for (uint8_t i = 0U; i < 3U; ++i) gyro[i] = (int16_t)((raw[8U + i * 2U] << 8) | raw[9U + i * 2U]);
        {
            const uint32_t now = HAL_GetTick();
            dt = (float)(now - previous_tick) * 0.001f;
            previous_tick = now;
        }
        if (dt <= 0.0f || dt > 0.25f) dt = 0.02f;

        accel_pitch_deg = atan2f(-(float)accel[0], sqrtf((float)accel[1] * (float)accel[1] + (float)accel[2] * (float)accel[2])) * RAD_TO_DEG;
        accel_roll_deg = atan2f((float)accel[1], (float)accel[2]) * RAD_TO_DEG;
        gyro_pitch_dps = (float)gyro[1] / GYRO_LSB_PER_DPS;
        gyro_roll_dps = (float)gyro[0] / GYRO_LSB_PER_DPS;
        pitch_deg = COMPLEMENTARY_ALPHA * (pitch_deg + gyro_pitch_dps * dt) + (1.0f - COMPLEMENTARY_ALPHA) * accel_pitch_deg;
        roll_deg = COMPLEMENTARY_ALPHA * (roll_deg + gyro_roll_dps * dt) + (1.0f - COMPLEMENTARY_ALPHA) * accel_roll_deg;
        if (ADC_ReadJoystick(&joystick_x_raw, &joystick_y_raw) != HAL_OK) {
            Error_Display("ADC ERROR");
        }

        {
            const uint32_t now = HAL_GetTick();
            const uint8_t power_event = Button_PressedEvent(&button_power, now);
            const uint8_t mode_event = Button_PressedEvent(&button_mode, now);
            const uint8_t forward_event = Button_PressedEvent(&button_forward, now);
            const uint8_t backward_event = Button_PressedEvent(&button_backward, now);
            const uint8_t joystick_event = Button_PressedEvent(&button_joystick, now);

            if (power_event != 0U) {
                system_on ^= 1U;
                ShowPopup(system_on != 0U ? "POWER ON" : "POWER OFF");
                if (system_on == 0U) {
                    forward_pulse_pending = 0U;
                    backward_pulse_pending = 0U;
                }
            }
            if (mode_event != 0U) {
                automatic_mode ^= 1U;
                ShowPopup(automatic_mode != 0U ? "AUTO MODE" : "MANUAL");
            }
            if (joystick_event != 0U && automatic_mode == 0U) {
                gyro_source ^= 1U;
                ShowPopup(gyro_source != 0U ? "GYRO" : "JOYSTICK");
            }
            if (system_on != 0U && forward_event != 0U) forward_pulse_pending = 1U;
            if (system_on != 0U && backward_event != 0U) backward_pulse_pending = 1U;
        }

        OLED_DrawTiltView(pitch_deg, roll_deg);
        /* Reverse X in software so physical left/right matches screen movement. */
        OLED_DrawJoystickView(Joystick_Map12Bit((uint16_t)(4095U - joystick_x_raw)),
                              Joystick_Map12Bit(joystick_y_raw));
        OLED_DrawPopup();
        OLED_Update();

        {
            int8_t forward = 0, turn = 0;
            uint8_t control = 0U;
            if (system_on != 0U) {
                control |= 0x01U;
                if (automatic_mode != 0U) control |= 0x02U;
                if (forward_pulse_pending != 0U) control |= 0x04U;
                if (backward_pulse_pending != 0U) control |= 0x08U;

                if (gyro_source != 0U) {
                    forward = AngleToControl(pitch_deg);
                    turn = AngleToControl(roll_deg);
                } else {
                    /* Screen-right is positive turn; screen-up is positive forward. */
                    forward = ClampInt8(Joystick_Map12Bit(joystick_y_raw));
                    turn = ClampInt8(Joystick_Map12Bit((uint16_t)(4095U - joystick_x_raw)));
                }
            }

            if (UART_SendControlFrame(control, forward, turn) == HAL_OK) {
                forward_pulse_pending = 0U;
                backward_pulse_pending = 0U;
            }
        }
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        HAL_Delay(10U);
    }
}

static void MX_ADC1_Init(void)
{
    __HAL_RCC_ADC_CONFIG(RCC_ADCPCLK2_DIV6);
    hadc1.Instance = ADC1;
    hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.NbrOfDiscConversion = 1U;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion = 2U;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) {
        Error_Display("ADC INIT ERROR");
    }
    {
        ADC_ChannelConfTypeDef config = {0};
        config.SamplingTime = ADC_SAMPLETIME_55CYCLES_5;
        config.Channel = ADC_CHANNEL_0;
        config.Rank = ADC_REGULAR_RANK_1;
        if (HAL_ADC_ConfigChannel(&hadc1, &config) != HAL_OK) Error_Display("ADC CH0 ERROR");
        config.Channel = ADC_CHANNEL_1;
        config.Rank = ADC_REGULAR_RANK_2;
        if (HAL_ADC_ConfigChannel(&hadc1, &config) != HAL_OK) Error_Display("ADC CH1 ERROR");
    }
    if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK) {
        Error_Display("ADC INIT ERROR");
    }
}

static void MX_I2C1_Init(void)
{
    hi2c1.Instance = I2C1; hi2c1.Init.ClockSpeed = 400000U; hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1 = 0U; hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE; hi2c1.Init.OwnAddress2 = 0U;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE; hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) Error_Display("I2C INIT ERROR");
}

static void MX_USART1_UART_Init(void)
{
    huart1.Instance = USART1;
    huart1.Init.BaudRate = 115200U;
    huart1.Init.WordLength = UART_WORDLENGTH_8B;
    huart1.Init.StopBits = UART_STOPBITS_1;
    huart1.Init.Parity = UART_PARITY_NONE;
    huart1.Init.Mode = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart1) != HAL_OK) Error_Display("UART INIT ERROR");
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_GPIOC_CLK_ENABLE(); __HAL_RCC_AFIO_CLK_ENABLE();
    /* Keep SWD (PA13/PA14) enabled while releasing the JTAG-only pins. */
    __HAL_AFIO_REMAP_SWJ_NOJTAG();
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    gpio.Pin = GPIO_PIN_13; gpio.Mode = GPIO_MODE_OUTPUT_PP; gpio.Speed = GPIO_SPEED_FREQ_LOW; HAL_GPIO_Init(GPIOC, &gpio);
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7; gpio.Mode = GPIO_MODE_AF_OD; gpio.Speed = GPIO_SPEED_FREQ_HIGH; HAL_GPIO_Init(GPIOB, &gpio);

    gpio.Pin = GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
    gpio.Mode = GPIO_MODE_INPUT; gpio.Pull = GPIO_PULLUP; HAL_GPIO_Init(GPIOB, &gpio);
    gpio.Pin = GPIO_PIN_8; gpio.Mode = GPIO_MODE_INPUT; gpio.Pull = GPIO_PULLUP; HAL_GPIO_Init(GPIOA, &gpio);
}

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0}; RCC_ClkInitTypeDef clk = {0};
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE; osc.HSEState = RCC_HSE_ON; osc.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    osc.PLL.PLLState = RCC_PLL_ON; osc.PLL.PLLSource = RCC_PLLSOURCE_HSE; osc.PLL.PLLMUL = RCC_PLL_MUL9;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) while (1) {}
    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK; clk.AHBCLKDivider = RCC_SYSCLK_DIV1; clk.APB1CLKDivider = RCC_HCLK_DIV2; clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK) while (1) {}
}

void HAL_I2C_MspInit(I2C_HandleTypeDef *handle)
{
    if (handle->Instance == I2C1) {
        GPIO_InitTypeDef gpio = {0};
        __HAL_RCC_I2C1_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();
        gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
        gpio.Mode = GPIO_MODE_AF_OD;
        gpio.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(GPIOB, &gpio);
    }
}

void HAL_ADC_MspInit(ADC_HandleTypeDef *handle)
{
    if (handle->Instance == ADC1) {
        GPIO_InitTypeDef gpio = {0};
        __HAL_RCC_ADC1_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();
        gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1;
        gpio.Mode = GPIO_MODE_ANALOG;
        HAL_GPIO_Init(GPIOA, &gpio);
    }
}

void HAL_UART_MspInit(UART_HandleTypeDef *handle)
{
    if (handle->Instance == USART1) {
        GPIO_InitTypeDef gpio = {0};
        __HAL_RCC_USART1_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();
        gpio.Pin = GPIO_PIN_9;
        gpio.Mode = GPIO_MODE_AF_PP;
        gpio.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(GPIOA, &gpio);
        gpio.Pin = GPIO_PIN_10;
        gpio.Mode = GPIO_MODE_INPUT;
        gpio.Pull = GPIO_PULLUP;
        HAL_GPIO_Init(GPIOA, &gpio);
    }
}

void SysTick_Handler(void) { HAL_IncTick(); }
