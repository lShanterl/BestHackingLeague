#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"

#define I2C_PORT i2c0
#define MPU_ADDR 0x68

void mpu6050_init() {
    uint8_t buf[] = {0x6B, 0x00}; // Wybudzenie MPU-6050 z trybu sleep
    i2c_write_blocking(I2C_PORT, MPU_ADDR, buf, 2, false);
}

void mpu6050_read_accel(int16_t accel[3]) {
    uint8_t val = 0x3B;
    uint8_t buffer[6];

    // Ustaw rejestr startowy na 0x3B (ACCEL_XOUT_H)
    i2c_write_blocking(I2C_PORT, MPU_ADDR, &val, 1, true);
    i2c_read_blocking(I2C_PORT, MPU_ADDR, buffer, 6, false);

    for (int i = 0; i < 3; i++) {
        accel[i] = (buffer[i * 2] << 8) | buffer[(i * 2) + 1];
    }
}

