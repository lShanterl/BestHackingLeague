#pragma once

#include <cstdint>
#include <cstdio>

#define I2C_PORT i2c0
#define MPU_ADDR 0x68

void mpu6050_init();

void mpu6050_read_accel(int16_t accel[3]);