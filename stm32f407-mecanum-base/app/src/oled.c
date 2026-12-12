#include "oled.h"
#include "main.h"

#include <string.h>

enum {
    OLED_ADDRESS_DEFAULT = 0x3C,
    OLED_ADDRESS_ALTERNATE = 0x3D,
    OLED_COMMAND = 0x00,
    OLED_DATA = 0x40,
    OLED_WIDTH = 128,
    OLED_PAGE_COUNT = 8,
    LOGO_COLUMN = 33,
    LOGO_FIRST_PAGE = 2,
    LOGO_PAGE_COUNT = 4,
    LOGO_WIDTH = 64
};

/* The four 16x32 glyphs from the F4C26 startup screen, in page order. */
static const uint8_t startup_logo[LOGO_PAGE_COUNT][LOGO_WIDTH] = {
    {
        0x00, 0x00, 0x00, 0x00, 0x00, 0x1E, 0x1E, 0x1E, 0x1E, 0x1E, 0x1E, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x1E, 0x1E, 0x1E, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC0, 0xF0, 0x3C, 0x0E, 0x00, 0x00,
        0x00, 0x00, 0x1E, 0x1E, 0x1E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1E, 0x1E, 0x1E, 0x00, 0x00,
        0x00, 0x00, 0x1E, 0x1E, 0x1E, 0x1E, 0x1C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1E, 0x1E, 0x1E, 0x00
    },
    {
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0xC0, 0xF8, 0x3F, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0x00, 0x00,
        0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0x00
    },
    {
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0xFF, 0xFF, 0x00, 0x3E, 0xFF, 0xC1, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0x00, 0x00,
        0x00, 0x00, 0x00, 0xFF, 0xFF, 0x01, 0x0F, 0x7E, 0xF8, 0xE0, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0x00
    },
    {
        0x00, 0x00, 0x00, 0x00, 0x00, 0x3C, 0x3C, 0x3C, 0x3C, 0x3C, 0x3C, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x3C, 0x3C, 0x3C, 0x00, 0x00, 0x00, 0x01, 0x07, 0x1F, 0x3E, 0x38, 0x20, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x07, 0x1F, 0x3C, 0x38, 0x38, 0x38, 0x3C, 0x1F, 0x07, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x3C, 0x3C, 0x3C, 0x00, 0x00, 0x00, 0x01, 0x07, 0x1F, 0x3E, 0x3C, 0x3C, 0x3C, 0x00
    }
};

static uint8_t display_address;

static void bus_delay(void)
{
    /* At least 5 us of core cycles. Higher-priority control tasks and interrupts can preempt it. */
    const uint32_t cycles = SystemCoreClock / 200000U;
    for (uint32_t i = 0; i < cycles; ++i)
        __NOP();
}

static bool release_clock(void)
{
    HAL_GPIO_WritePin(OLED_SCL_GPIO_Port, OLED_SCL_Pin, GPIO_PIN_SET);
    bus_delay();
    return HAL_GPIO_ReadPin(OLED_SCL_GPIO_Port, OLED_SCL_Pin) == GPIO_PIN_SET;
}

static bool bus_start(void)
{
    HAL_GPIO_WritePin(OLED_SDA_GPIO_Port, OLED_SDA_Pin, GPIO_PIN_SET);
    if (!release_clock() || HAL_GPIO_ReadPin(OLED_SDA_GPIO_Port, OLED_SDA_Pin) != GPIO_PIN_SET)
        return false;

    HAL_GPIO_WritePin(OLED_SDA_GPIO_Port, OLED_SDA_Pin, GPIO_PIN_RESET);
    bus_delay();
    HAL_GPIO_WritePin(OLED_SCL_GPIO_Port, OLED_SCL_Pin, GPIO_PIN_RESET);
    return true;
}

static void bus_stop(void)
{
    HAL_GPIO_WritePin(OLED_SCL_GPIO_Port, OLED_SCL_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(OLED_SDA_GPIO_Port, OLED_SDA_Pin, GPIO_PIN_RESET);
    bus_delay();
    (void)release_clock();
    HAL_GPIO_WritePin(OLED_SDA_GPIO_Port, OLED_SDA_Pin, GPIO_PIN_SET);
    bus_delay();
}

static bool write_byte(uint8_t byte)
{
    for (uint8_t mask = 0x80; mask != 0U; mask >>= 1)
    {
        HAL_GPIO_WritePin(OLED_SDA_GPIO_Port, OLED_SDA_Pin,
                          (byte & mask) != 0U ? GPIO_PIN_SET : GPIO_PIN_RESET);
        bus_delay();
        if (!release_clock())
            return false;
        HAL_GPIO_WritePin(OLED_SCL_GPIO_Port, OLED_SCL_Pin, GPIO_PIN_RESET);
    }

    HAL_GPIO_WritePin(OLED_SDA_GPIO_Port, OLED_SDA_Pin, GPIO_PIN_SET);
    bus_delay();
    const bool acknowledged = release_clock()
        && HAL_GPIO_ReadPin(OLED_SDA_GPIO_Port, OLED_SDA_Pin) == GPIO_PIN_RESET;
    HAL_GPIO_WritePin(OLED_SCL_GPIO_Port, OLED_SCL_Pin, GPIO_PIN_RESET);
    return acknowledged;
}

static bool write_packet(uint8_t address, const uint8_t *bytes, size_t count)
{
    if (!bus_start())
        return false;

    bool ok = write_byte((uint8_t)(address << 1));
    for (size_t i = 0; ok && i < count; ++i)
        ok = write_byte(bytes[i]);
    bus_stop();
    return ok;
}

static bool initialize_display(uint8_t address)
{
    /* Match the original F4C26 module's panel and charge-pump settings. */
    static const uint8_t configure[] = {
        OLED_COMMAND,
        0xAE,             /* Display off while drawing. */
        0x00, 0x10, 0x40, /* Start column and line. */
        0x81, 0xCF,       /* Contrast. */
        0xA1, 0xC8, 0xA6, /* Scan direction and normal pixels. */
        0xA8, 0x3F,       /* 64 multiplexed rows. */
        0xD3, 0x00,       /* Display offset. */
        0xD5, 0x80,       /* Display clock. */
        0xD9, 0xF1,       /* Precharge. */
        0xDA, 0x12,       /* COM pin settings. */
        0xDB, 0x40,       /* VCOM deselect. */
        0x20, 0x02,       /* Page addressing. */
        0x8D, 0x14,       /* Internal charge pump on. */
        0xA4              /* Display RAM. */
    };
    static const uint8_t display_on[] = {OLED_COMMAND, 0xAF};
    if (!write_packet(address, configure, sizeof(configure)))
        return false;

    for (uint8_t page = 0; page < OLED_PAGE_COUNT; ++page)
    {
        const uint8_t start_page[] = {OLED_COMMAND, (uint8_t)(0xB0U | page), 0x00, 0x10};
        uint8_t data[1U + OLED_WIDTH] = {OLED_DATA};
        if (page >= LOGO_FIRST_PAGE && page < LOGO_FIRST_PAGE + LOGO_PAGE_COUNT)
            memcpy(&data[1U + LOGO_COLUMN], startup_logo[page - LOGO_FIRST_PAGE], LOGO_WIDTH);

        if (!write_packet(address, start_page, sizeof(start_page)) || !write_packet(address, data, sizeof(data)))
            return false;
    }

    return write_packet(address, display_on, sizeof(display_on));
}

bool Oled_ShowStartupScreen(void)
{
    static const uint8_t addresses[] = {OLED_ADDRESS_DEFAULT, OLED_ADDRESS_ALTERNATE};
    display_address = 0U;
    for (size_t i = 0; i < sizeof(addresses); ++i)
    {
        if (initialize_display(addresses[i]))
        {
            display_address = addresses[i];
            return true;
        }
    }
    return false;
}

bool Oled_IsConnected(void)
{
    return display_address != 0U && write_packet(display_address, NULL, 0U);
}
