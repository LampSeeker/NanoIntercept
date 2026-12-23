#include <cstdio>
#include <array>
#include <span>
#include "precision.hpp"
#include <cstring>
#include "driver/uart.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifndef CONFIG_IDF_TARGET_ESP32S3
#error This self-test requires the ESP32-S3 target.
#endif

static constexpr int sum(std::span<const int> values) {
    int total = 0;
    for (int value : values) total += value;
    return total;
}

static void board_link() {
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 256, 0, 0, nullptr, 0));
    std::puts("LAB READY");
    std::fflush(stdout);
    char line[16]{};
    std::size_t length = 0;
    bool overflow = false;
    char byte;
    while (true) {
        if (uart_read_bytes(UART_NUM_0, &byte, 1, portMAX_DELAY) != 1) continue;
        if (byte == '\n') {
            line[length] = '\0';
            const char* state = "ERROR";
            if (!overflow && std::strlen(line) == length) {
                if (std::strcmp(line, "SEA") == 0) state = "SEA";
                if (std::strcmp(line, "DECK") == 0) state = "DECK";
                if (std::strcmp(line, "NONE") == 0) state = "NONE";
            }
            std::printf("LAB %s\n", state);
            std::fflush(stdout);
            length = 0;
            overflow = false;
        } else if (length < sizeof(line) - 1) {
            line[length++] = byte;
        } else {
            overflow = true;
        }
    }
}

extern "C" void app_main() {
    constexpr std::array values{8, 5, 3};
    static_assert(sum(values) == 16);
    std::printf("XIAO self-test | ESP32-S3 | IDF %s | sum=%d\n",
                esp_get_idf_version(), sum(values));
    const auto precision_stack_before = uxTaskGetStackHighWaterMark(nullptr);
    precision::run();
    const auto precision_stack_after = uxTaskGetStackHighWaterMark(nullptr);
    std::printf("precision_stack before_B=%u after_B=%u\n",
                static_cast<unsigned>(precision_stack_before),
                static_cast<unsigned>(precision_stack_after));
    constexpr auto caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    for (unsigned i = 0; i < 5; ++i) {
        multi_heap_info_t info{};
        heap_caps_get_info(&info, caps);
        std::printf("sample=%u internal_free_B=%zu min_free_B=%zu largest_B=%zu stack_margin_B=%u\n",
                    i + 1, info.total_free_bytes, info.minimum_free_bytes,
                    info.largest_free_block,
                    static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr)));
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    std::puts("XIAO self-test complete");
    std::fflush(stdout);
    board_link();
}
