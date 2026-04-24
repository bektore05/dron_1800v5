#include "ibus.h"

// --- Private Library Variables ---

static UART_HandleTypeDef* ibus_huart;
static ibus_data_t         ibus_data_final;
static uint32_t            last_valid_packet_time;

// --- The Ping-Pong Buffer System ---

// Buffer 1: The DMA hardware writes to this buffer.
// It is placed in non-cached RAM to prevent all cache/stall issues.
__attribute__((section(".sram2_bss"))) static volatile uint8_t dma_buffer[32];

// Buffer 2: The interrupt copies data here for the main loop to process safely.
static volatile uint8_t processing_buffer[32];

// A flag to signal when a new packet has been copied to the processing buffer.
static volatile bool new_packet_is_ready = false;


// --- Public Functions ---

void ibus_init(UART_HandleTypeDef* huart) {
    ibus_huart = huart;

    // Manually initialize the final data structure
    ibus_data_final.failsafe = true;
    for (int i = 0; i < IBUS_MAX_CHANNELS; i++) {
        ibus_data_final.channels[i] = 0;
    }

    // Start the DMA to listen for a single, 32-byte iBus packet.
    HAL_UART_Receive_DMA(ibus_huart, (uint8_t*)dma_buffer, 32);
}

// This function MUST be called from the main while(1) loop.
void ibus_process(void) {
    // Check for failsafe by timeout first
    if (HAL_GetTick() - last_valid_packet_time > 500) {
        ibus_data_final.failsafe = true;
    }

    // Check if the interrupt has signaled that a new packet is ready for processing
    if (new_packet_is_ready) {

        // We make a local, non-volatile copy to ensure data consistency during processing
        uint8_t temp_buffer[32];
        for(int i=0; i<32; i++) {
            temp_buffer[i] = processing_buffer[i];
        }

        // Now we can clear the flag, allowing the interrupt to deliver a new packet
        new_packet_is_ready = false;

        // --- Start Parsing Logic ---

        // 1. Check Headers
        if (temp_buffer[0] == 0x20 && temp_buffer[1] == 0x40) {

            // 2. Verify Checksum
            uint16_t checksum_packet = (temp_buffer[31] << 8) | temp_buffer[30];
            uint16_t checksum_calculated = 0xFFFF;
            for (int i = 0; i < 30; i++) {
                checksum_calculated -= temp_buffer[i];
            }

            if (checksum_calculated == checksum_packet) {
                // 3. Data is valid! Update everything.
                ibus_data_final.failsafe = false;
                last_valid_packet_time = HAL_GetTick();

                // 4. Manually parse channels
                for (int i = 0; i < IBUS_MAX_CHANNELS; i++) {
                    uint16_t offset = 2 + (i * 2);
                    ibus_data_final.channels[i] = (uint16_t)(temp_buffer[offset + 1] << 8) | temp_buffer[offset];
                }
            }
        }
    }
}

const ibus_data_t* ibus_get_data(void) {
    return &ibus_data_final;
}


// --- HAL DMA Complete Callback ---
// This is the entry point from the hardware interrupt. It does the bare minimum.
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == ibus_huart->Instance) {

        // The ONLY job of the interrupt is to:
        // 1. Quickly copy the raw data from the DMA buffer to our processing buffer.
        for(int i=0; i<32; i++){
            processing_buffer[i] = dma_buffer[i];
        }

        // 2. Set the flag to tell the main loop there's work to do.
        new_packet_is_ready = true;

        // 3. Re-arm the DMA for the next packet.
        HAL_UART_Receive_DMA(ibus_huart, (uint8_t*)dma_buffer, 32);
    }
}
