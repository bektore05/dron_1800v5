#ifndef INC_IBUS_H_
#define INC_IBUS_H_

#include "stm32h7xx_hal.h"
#include <stdbool.h>

#define IBUS_MAX_CHANNELS 14

// The final, clean data structure for your application to use
typedef struct {
    uint16_t channels[IBUS_MAX_CHANNELS];
    bool     failsafe;
} ibus_data_t;


// --- Public Functions ---

/**
 * @brief Initializes the iBus receiver system.
 * @param huart: The UART_HandleTypeDef for the iBus connection (e.g., &huart2).
 */
void ibus_init(UART_HandleTypeDef* huart);

/**
 * @brief Checks for new data and processes it. MUST BE CALLED in your main while(1) loop.
 */
void ibus_process(void);

/**
 * @brief  Retrieves the latest processed iBus data.
 * @return A constant pointer to the internal ibus_data_t struct.
 */
const ibus_data_t* ibus_get_data(void);

#endif /* INC_IBUS_H_ */
