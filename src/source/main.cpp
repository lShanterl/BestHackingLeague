#include <cmath>
#include <cstdio>

#include "hardware/i2c.h"
#include "pico/cyw43_arch.h"
#include "pico/stdlib.h"

#include "../include/position.hpp"

int main() {
    stdio_init_all();

    // Inicjalizacja I2C na GP4 (SDA) i GP5 (SCL)
    i2c_init(I2C_PORT, 400 * 1000);
    gpio_set_function(4, GPIO_FUNC_I2C);
    gpio_set_function(5, GPIO_FUNC_I2C);
    gpio_pull_up(4);
    gpio_pull_up(5);

    mpu6050_init();

    int16_t accel[3];
    const float PROG_KROKU = 1.35f; // w g

    while (true) {
        mpu6050_read_accel(accel);

        // Konwersja na jednostki 'g' (dla domyślnego zakresu +/- 2g)
        float ax = accel[0] / 16384.0f;
        float ay = accel[1] / 16384.0f;
        float az = accel[2] / 16384.0f;

        // Wypadkowy wektor przyspieszenia 3D
        float wypadkowa = sqrtf(ax * ax + ay * ay + az * az);

        if (wypadkowa > PROG_KROKU) {
            printf("Wykryto krok! Przyspieszenie: %.2f g\n", wypadkowa);
            sleep_ms(300); // Debounce
        }
    }
}