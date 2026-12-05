#include <cstdio>

#include "pico/cyw43_arch.h"
#include "pico/stdlib.h"

int main() {
    stdio_init_all();

    cyw43_arch_init();

    while (true) {
        sleep_ms(200);
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, true);
        sleep_ms(200);
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, false);
    }
}