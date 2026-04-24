/* Core/Src/bmi160_interface.c */

#include "bmi160_interface.h"
#include "main.h"

extern SPI_HandleTypeDef hspi1;

#define SPI_CS_PORT GPIOA
#define SPI_CS_PIN  GPIO_PIN_4

// These functions are static as they are only used by the public functions in this file.
void select_sensor_bmi160(void) {
    HAL_GPIO_WritePin(SPI_CS_PORT, SPI_CS_PIN, GPIO_PIN_RESET);
}
void deselect_sensor_bmi160(void) {
    HAL_GPIO_WritePin(SPI_CS_PORT, SPI_CS_PIN, GPIO_PIN_SET);
}

void bmi160_interface_init(void) {
    deselect_sensor_bmi160();
}

int8_t bmi160_spi_read(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len) {
    (void)dev_addr;
    uint8_t reg_addr_with_read_bit = reg_addr | 0x80;
    select_sensor_bmi160();
    if (HAL_SPI_Transmit(&hspi1, &reg_addr_with_read_bit, 1, 100) != HAL_OK) {
        deselect_sensor_bmi160(); return BMI160_E_COM_FAIL;
    }
    if (HAL_SPI_Receive(&hspi1, data, len, 100) != HAL_OK) {
        deselect_sensor_bmi160(); return BMI160_E_COM_FAIL;
    }
    deselect_sensor_bmi160();
    return BMI160_OK;
}

int8_t bmi160_spi_write(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint16_t len) {
    (void)dev_addr;
    uint8_t reg_addr_without_read_bit = reg_addr & 0x7F;
    select_sensor_bmi160();
    if (HAL_SPI_Transmit(&hspi1, &reg_addr_without_read_bit, 1, 100) != HAL_OK) {
        deselect_sensor_bmi160(); return BMI160_E_COM_FAIL;
    }
    if (HAL_SPI_Transmit(&hspi1, data, len, 100) != HAL_OK) {
        deselect_sensor_bmi160(); return BMI160_E_COM_FAIL;
    }
    deselect_sensor_bmi160();
    return BMI160_OK;
}

void bmi160_delay_ms(uint32_t period) {
    HAL_Delay(period);
}
