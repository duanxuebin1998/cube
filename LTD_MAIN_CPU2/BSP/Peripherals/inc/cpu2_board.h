#ifndef CPU2_BOARD_H_
#define CPU2_BOARD_H_

#include <stdint.h>

#define CPU2_BOARD_RELAY_COUNT 4U

typedef enum {
    CPU2_BOARD_UNKNOWN = 0,
    CPU2_BOARD_LEGACY,
    CPU2_BOARD_RELAY_EXPANSION
} Cpu2BoardRevision;

typedef struct {
    uint8_t released_high;
    uint8_t operated_high;
} Cpu2BoardRelayFeedback;

/* Park both relay pin maps and bias PG3 at the beginning of reset startup. */
void Cpu2Board_ParkRelayPins(void);
/* After common peripheral initialization, read PG3 once and latch the board. */
Cpu2BoardRevision Cpu2Board_Init(void);
Cpu2BoardRevision Cpu2Board_GetRevision(void);
void Cpu2Board_WriteRelay(uint32_t channel, uint8_t energize);
/* Read independent KI and ZT indications on V2. Other reads return zero indications. */
Cpu2BoardRelayFeedback Cpu2Board_ReadRelayFeedback(uint32_t channel);

#endif
