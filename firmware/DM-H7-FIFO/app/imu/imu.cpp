/**
 * IMU 模块 — BMI088 via SPI2, JD Protocol uplink
 * CS: PC0(ACC), PC3(GYRO)  INT: PE10(ACC), PE12(GYRO)
 */
#include "app/imu/imu.hpp"
#include "app/usb/uplink.hpp"
#include "app/usb/field.hpp"
#include "main.h"

extern SPI_HandleTypeDef hspi2;

namespace app {

static Imu* g_imu_instance = nullptr;

#define ACC_CS_PORT  GPIOC
#define ACC_CS_PIN   GPIO_PIN_0
#define GYRO_CS_PORT GPIOC
#define GYRO_CS_PIN  GPIO_PIN_3

void Imu::init() {
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {};
    gpio.Pin = ACC_CS_PIN | GYRO_CS_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &gpio);
    HAL_GPIO_WritePin(GPIOC, ACC_CS_PIN | GYRO_CS_PIN, GPIO_PIN_SET);

    gpio.Pin = GPIO_PIN_10 | GPIO_PIN_12;
    gpio.Mode = GPIO_MODE_IT_RISING;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOE, &gpio);

    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
    g_imu_instance = this;
    initialized_ = true;

    // ── BMI088 Accelerometer Init ──
    // ACC_PWR_CONF: active mode (0x00 → active for reading register 0x12)
    uint8_t cmd[2];
    HAL_GPIO_WritePin(ACC_CS_PORT, ACC_CS_PIN, GPIO_PIN_RESET);
    cmd[0] = 0x7C; cmd[1] = 0x00; // ACC_PWR_CONF: active mode
    HAL_SPI_Transmit(&hspi2, cmd, 2, 10);
    HAL_GPIO_WritePin(ACC_CS_PORT, ACC_CS_PIN, GPIO_PIN_SET);
    HAL_Delay(10);

    HAL_GPIO_WritePin(ACC_CS_PORT, ACC_CS_PIN, GPIO_PIN_RESET);
    cmd[0] = 0x7D; cmd[1] = 0x04; // ACC_PWR_CTRL: enable
    HAL_SPI_Transmit(&hspi2, cmd, 2, 10);
    HAL_GPIO_WritePin(ACC_CS_PORT, ACC_CS_PIN, GPIO_PIN_SET);
    HAL_Delay(10);

    // ACC_RANGE: ±24g
    HAL_GPIO_WritePin(ACC_CS_PORT, ACC_CS_PIN, GPIO_PIN_RESET);
    cmd[0] = 0x40; cmd[1] = 0x03;
    HAL_SPI_Transmit(&hspi2, cmd, 2, 10);
    HAL_GPIO_WritePin(ACC_CS_PORT, ACC_CS_PIN, GPIO_PIN_SET);

    // ── BMI088 Gyroscope Init ──
    // GYRO_RANGE: ±2000dps
    HAL_GPIO_WritePin(GYRO_CS_PORT, GYRO_CS_PIN, GPIO_PIN_RESET);
    cmd[0] = 0x0F; cmd[1] = 0x00;
    HAL_SPI_Transmit(&hspi2, cmd, 2, 10);
    HAL_GPIO_WritePin(GYRO_CS_PORT, GYRO_CS_PIN, GPIO_PIN_SET);

    // GYRO_BW: 116Hz (ODR=2kHz)
    HAL_GPIO_WritePin(GYRO_CS_PORT, GYRO_CS_PIN, GPIO_PIN_RESET);
    cmd[0] = 0x10; cmd[1] = 0x02;
    HAL_SPI_Transmit(&hspi2, cmd, 2, 10);
    HAL_GPIO_WritePin(GYRO_CS_PORT, GYRO_CS_PIN, GPIO_PIN_SET);
}

void Imu::process() {
    int16_t ax, ay, az, gx, gy, gz;

    if (get_accel_data(ax, ay, az)) {
        uint8_t buf[6];
        buf[0] = (uint8_t)(ax & 0xFF);
        buf[1] = (uint8_t)((ax >> 8) & 0xFF);
        buf[2] = (uint8_t)(ay & 0xFF);
        buf[3] = (uint8_t)((ay >> 8) & 0xFF);
        buf[4] = (uint8_t)(az & 0xFF);
        buf[5] = (uint8_t)((az >> 8) & 0xFF);
        UplinkWriter::write_frame((uint8_t)field::Type::IMU_ACC, 0x00, buf, 6);
    }

    if (get_gyro_data(gx, gy, gz)) {
        uint8_t buf[6];
        buf[0] = (uint8_t)(gx & 0xFF);
        buf[1] = (uint8_t)((gx >> 8) & 0xFF);
        buf[2] = (uint8_t)(gy & 0xFF);
        buf[3] = (uint8_t)((gy >> 8) & 0xFF);
        buf[4] = (uint8_t)(gz & 0xFF);
        buf[5] = (uint8_t)((gz >> 8) & 0xFF);
        UplinkWriter::write_frame((uint8_t)field::Type::IMU_GYRO, 0x00, buf, 6);
    }
}

bool Imu::get_accel_data(int16_t& x, int16_t& y, int16_t& z) {
    uint8_t buf[7];
    HAL_GPIO_WritePin(ACC_CS_PORT, ACC_CS_PIN, GPIO_PIN_RESET);
    bool ok = spi_read(0x12, buf, 7);
    HAL_GPIO_WritePin(ACC_CS_PORT, ACC_CS_PIN, GPIO_PIN_SET);
    if (ok) {
        x = (int16_t)((buf[1] << 8) | buf[0]);
        y = (int16_t)((buf[3] << 8) | buf[2]);
        z = (int16_t)((buf[5] << 8) | buf[4]);
    }
    return ok;
}

bool Imu::get_gyro_data(int16_t& x, int16_t& y, int16_t& z) {
    uint8_t buf[7];
    HAL_GPIO_WritePin(GYRO_CS_PORT, GYRO_CS_PIN, GPIO_PIN_RESET);
    bool ok = spi_read(0x02, buf, 7);
    HAL_GPIO_WritePin(GYRO_CS_PORT, GYRO_CS_PIN, GPIO_PIN_SET);
    if (ok) {
        x = (int16_t)((buf[1] << 8) | buf[0]);
        y = (int16_t)((buf[3] << 8) | buf[2]);
        z = (int16_t)((buf[5] << 8) | buf[4]);
    }
    return ok;
}

bool Imu::spi_read(uint8_t reg, uint8_t* rx, uint16_t len) {
    uint8_t tx = reg | 0x80;
    HAL_SPI_Transmit(&hspi2, &tx, 1, 10);
    return HAL_SPI_Receive(&hspi2, rx, len, 10) == HAL_OK;
}

} // namespace app
