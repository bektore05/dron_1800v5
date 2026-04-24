/* Core/Src/bmp3_interface.c */

#include "bmp3_interface.h"
#include "main.h"
#include <string.h>

extern SPI_HandleTypeDef hspi2;

#define CS_PORT GPIOA
#define CS_PIN  GPIO_PIN_1

void select_sensor_bmp3(void) {
    HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_RESET);
}
void deselect_sensor_bmp3(void) {
    HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_SET);
}

/**
 * @brief  This is the corrected SPI read function for the BMP388.
 *         It now correctly handles the required "dummy byte".
 */
//int8_t bmp3_spi_read(uint8_t reg_addr, uint8_t *data, uint32_t len, void *intf_ptr) {
//    (void)intf_ptr;
//    int8_t rslt = BMP3_OK;
//
//    // The BMP388 requires the MSB of the register address to be set for a read.
//    uint8_t reg_addr_spi = reg_addr | 0x80;
//
//    // A dummy byte must be transmitted to clock out the first byte of data from the sensor.
//    uint8_t dummy_tx = 0x00;
//
//    select_sensor();
//
//    // Step 1: Transmit the register address to read from.
//    if (HAL_SPI_Transmit(&hspi2, &reg_addr_spi, 1, 100) != HAL_OK) {
//        rslt = BMP3_E_COMM_FAIL;
//    }
//
//    // Step 2: Receive the data. The HAL_SPI_Receive function automatically sends
//    //         dummy bytes to generate the clock, which satisfies the sensor's requirement.
//    if (rslt == BMP3_OK && HAL_SPI_Receive(&hspi2, data, len, 100) != HAL_OK) {
//        rslt = BMP3_E_COMM_FAIL;
//    }
//
//    deselect_sensor();
//    return rslt;
//}

int8_t bmp3_spi_write(uint8_t reg_addr, const uint8_t *data, uint32_t len, void *intf_ptr) {
    (void)intf_ptr;
    int8_t rslt = BMP3_OK;
    uint8_t reg_addr_spi = reg_addr & 0x7F; // Clear MSB for write

    select_sensor_bmp3();

    // Transmit the register address first
    if (HAL_SPI_Transmit(&hspi2, &reg_addr_spi, 1, 100) != HAL_OK) {
        rslt = BMP3_E_COMM_FAIL;
    }

    // Then transmit the data
    if (rslt == BMP3_OK && HAL_SPI_Transmit(&hspi2, (uint8_t*)data, len, 100) != HAL_OK) {
        rslt = BMP3_E_COMM_FAIL;
    }

    deselect_sensor_bmp3();
    return rslt;
}

void bmp3_delay_us(uint32_t period, void *intf_ptr) {
    (void)intf_ptr;

    // Enable the DWT cycle counter if it's not already running
    if (!(CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk)) {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }

    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = period * (SystemCoreClock / 1000000); // Ticks per microsecond

    while ((DWT->CYCCNT - start) < cycles);
}

// A more robust version of bmp3_spi_read
int8_t bmp3_spi_read(uint8_t reg_addr, uint8_t *data, uint32_t len, void *intf_ptr) {
    (void)intf_ptr; // Unused in this context

    // We need a transmit buffer and a receive buffer that are both large enough
    // for the entire transaction: 1 address byte + 'len' data bytes.
    // Using a dynamically-sized array on the stack is fine for this.
    uint8_t tx_buffer[len + 1];
    uint8_t rx_buffer[len + 1];

    // The first byte we send is the register address with the read bit set.
    tx_buffer[0] = reg_addr | 0x80;

    // The rest of the bytes we send are dummy bytes (can be anything).
    // memset is a clean way to set them to zero.
    memset(&tx_buffer[1], 0, len);

    select_sensor_bmp3(); // Pull CS LOW

    // Perform the entire transaction in a single, atomic HAL call.
    // This sends the address and dummy bytes while simultaneously receiving
    // the dummy byte and the real data.
    if (HAL_SPI_TransmitReceive(&hspi2, tx_buffer, rx_buffer, len + 1, 100) != HAL_OK) {
        deselect_sensor_bmp3();
        return BMP3_E_COMM_FAIL;
    }

    deselect_sensor_bmp3(); // Pull CS HIGH

    // The first byte in rx_buffer is the dummy byte, which we ignore.
    // The real data starts at index 1.
    // Copy the real data into the user's output buffer.
    memcpy(data, &rx_buffer[1], len);

    return BMP3_OK;
}
