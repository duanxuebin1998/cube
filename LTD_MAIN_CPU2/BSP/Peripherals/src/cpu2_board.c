#include "cpu2_board.h"

#include "main.h"
#include <stddef.h>

#define BOARD_ID_PIN GPIO_PIN_3

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
} RelayPin;

typedef struct {
    RelayPin drive;
    RelayPin released;
    RelayPin operated;
} RelayChannelPins;

static const RelayChannelPins legacy_pins[CPU2_BOARD_RELAY_COUNT] = {
    {{RELAY1_GPIO_Port, RELAY1_Pin},
     {RELAY1_NC_GPIO_Port, RELAY1_NC_Pin}, {RELAY1_NO_GPIO_Port, RELAY1_NO_Pin}},
    {{RELAY2_GPIO_Port, RELAY2_Pin},
     {RELAY2_NC_GPIO_Port, RELAY2_NC_Pin}, {RELAY2_NO_GPIO_Port, RELAY2_NO_Pin}},
    {{RELAY3_GPIO_Port, RELAY3_Pin},
     {RELAY3_NC_GPIO_Port, RELAY3_NC_Pin}, {RELAY3_NO_GPIO_Port, RELAY3_NO_Pin}},
    {{RELAY4_GPIO_Port, RELAY4_Pin},
     {RELAY4_NC_GPIO_Port, RELAY4_NC_Pin}, {RELAY4_NO_GPIO_Port, RELAY4_NO_Pin}}
};

/* P10 order is drive, KI (released high), ZT (operated low) per channel. */
static const RelayChannelPins expansion_pins[CPU2_BOARD_RELAY_COUNT] = {
    {{GPIOC, GPIO_PIN_8},   {GPIOC, GPIO_PIN_9},  {GPIOA, GPIO_PIN_8}},
    {{GPIOA, GPIO_PIN_15},  {GPIOC, GPIO_PIN_10}, {GPIOC, GPIO_PIN_11}},
    {{GPIOG, GPIO_PIN_9},   {GPIOG, GPIO_PIN_10}, {GPIOG, GPIO_PIN_11}},
    {{GPIOE, GPIO_PIN_2},   {GPIOE, GPIO_PIN_3},  {GPIOE, GPIO_PIN_4}}
};

static Cpu2BoardRevision board_revision = CPU2_BOARD_UNKNOWN;
static const RelayChannelPins *relay_pins;

static void ConfigureRelayPin(const RelayPin *pin, uint32_t mode)
{
    GPIO_InitTypeDef gpio = {
        .Pin = pin->pin,
        .Mode = mode,
        .Pull = GPIO_NOPULL,
        .Speed = GPIO_SPEED_FREQ_LOW
    };
    HAL_GPIO_Init(pin->port, &gpio);
}

static void ParkPinMap(const RelayChannelPins *pins)
{
    for (uint32_t channel = 0U; channel < CPU2_BOARD_RELAY_COUNT; ++channel) {
        ConfigureRelayPin(&pins[channel].drive, GPIO_MODE_INPUT);
        ConfigureRelayPin(&pins[channel].released, GPIO_MODE_INPUT);
        ConfigureRelayPin(&pins[channel].operated, GPIO_MODE_INPUT);
    }
}

void Cpu2Board_ParkRelayPins(void)
{
    GPIO_InitTypeDef id_gpio = {
        .Pin = BOARD_ID_PIN, .Mode = GPIO_MODE_INPUT, .Pull = GPIO_PULLUP
    };

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();

    /* Several legacy outputs are active feedback lines on the expansion board. */
    ParkPinMap(legacy_pins);
    ParkPinMap(expansion_pins);
    HAL_GPIO_Init(GPIOG, &id_gpio);
}

Cpu2BoardRevision Cpu2Board_Init(void)
{
    const RelayChannelPins *selected;
    Cpu2BoardRevision revision;

    if (board_revision != CPU2_BOARD_UNKNOWN) {
        return board_revision;
    }

    if (HAL_GPIO_ReadPin(GPIOG, BOARD_ID_PIN) == GPIO_PIN_SET) {
        selected = legacy_pins;
        revision = CPU2_BOARD_LEGACY;
    } else {
        selected = expansion_pins;
        revision = CPU2_BOARD_RELAY_EXPANSION;
    }

    /* Preload the de-energized level before enabling each output driver. */
    for (uint32_t channel = 0U; channel < CPU2_BOARD_RELAY_COUNT; ++channel) {
        const RelayPin *drive = &selected[channel].drive;
        HAL_GPIO_WritePin(drive->port, drive->pin, GPIO_PIN_RESET);
        ConfigureRelayPin(drive, GPIO_MODE_OUTPUT_PP);
    }

    relay_pins = selected;
    board_revision = revision;
    return board_revision;
}

Cpu2BoardRevision Cpu2Board_GetRevision(void)
{
    return board_revision;
}

void Cpu2Board_WriteRelay(uint32_t channel, uint8_t energize)
{
    if ((relay_pins != NULL) && (channel < CPU2_BOARD_RELAY_COUNT)) {
        const RelayPin *drive = &relay_pins[channel].drive;
        HAL_GPIO_WritePin(drive->port, drive->pin,
                          (energize != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}

Cpu2BoardRelayFeedback Cpu2Board_ReadRelayFeedback(uint32_t channel)
{
    Cpu2BoardRelayFeedback feedback = {0U, 0U};

    if ((board_revision == CPU2_BOARD_RELAY_EXPANSION) && (channel < CPU2_BOARD_RELAY_COUNT)) {
        const RelayChannelPins *pins = &expansion_pins[channel];
        feedback.released_high =
            (HAL_GPIO_ReadPin(pins->released.port, pins->released.pin) == GPIO_PIN_SET) ? 1U : 0U;
        feedback.operated_high =
            (HAL_GPIO_ReadPin(pins->operated.port, pins->operated.pin) == GPIO_PIN_RESET) ? 1U : 0U;
    }

    return feedback;
}
