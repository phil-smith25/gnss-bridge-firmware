#include <stdio.h>

extern "C" {
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
}
#include "nvs_flash.h"

#include "BridgeConfig.h"
#include "Bridge.h"
#include "BaseStation.h"
#include "RoleConfig.h"

// Dedicated task handle
TaskHandle_t xBridgeTaskHandle = nullptr;

// Dedicated FreeRTOS task for the bridge coordinator
void bridge_task(void *pvParameters)
{
    printf("[Bridge Task] Thread spawned. Beginning setup...\r\n");
    fflush(stdout);

    Bridge* bridge = static_cast<Bridge*>(pvParameters);

    // Initialize the bridge from within the task context so BLE can spin up properly
    if (!bridge->begin())
    {
        printf("[Bridge Task] Bridge initialization FAILED!\r\n");
        fflush(stdout);
        vTaskDelete(NULL); // Terminate this task safely if initialization fails
        return;
    }

    printf("[Bridge Task] Bridge initialized. Running engine...\r\n");
    fflush(stdout);

    while (true)
    {
        bridge->update();
        
        // Yield execution to make sure low-priority background events execute smoothly
        vTaskDelay(pdMS_TO_TICKS(1)); 
    }
}

// Base-station role: F9P RTCM -> Wi-Fi -> NTRIP caster
void base_task(void *pvParameters)
{
    BaseStation* base = static_cast<BaseStation*>(pvParameters);
    if (!base->begin())
    {
        printf("[Base Task] Base station initialization FAILED!\r\n");
        fflush(stdout);
        vTaskDelete(NULL);
        return;
    }
    while (true)
    {
        base->update();
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

extern "C" void app_main(void)
{
    // Wait for power grid / UART lines on the ELK kit to settle completely
    vTaskDelay(pdMS_TO_TICKS(2000));
    // Role and settings come from the `bridgecfg` partition (RoleConfig.h).
    static RoleConfig config = RoleConfig::load();
    printf("GNSS ELK-F9P Bridge [%s] v%s starting...\r\n", config.roleName(), FIRMWARE_VERSION);
    fflush(stdout);

    // 1. Initialize NVS (Required for WiFi/Bluetooth RF calibration storage)
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        // If NVS partition was truncated or had a version mismatch, erase and retry
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    if (config.role == BridgeRole::Base)
    {
        static BaseStation base(config);
        xTaskCreate(base_task, "base_task", BASE_TASK_STACK, &base, BRIDGE_TASK_PRIORITY, nullptr);
        return;
    }

    // Static lifetime ensures this continues to run after app_main exits
    static Bridge bridge;

    printf("Creating operational task...\r\n");
    fflush(stdout);

    // We spawn the task FIRST. The initialization (bridge.begin()) will execute
    // safely inside the task context where NimBLE is ready to handle event queues.
    xTaskCreate(
        bridge_task,                // Task function
        "bridge_task",              // Name of task
        BRIDGE_TASK_STACK,          // Stack size (4096+ bytes)
        &bridge,                    // Parameter passed into the task
        BRIDGE_TASK_PRIORITY,       // Priority
        &xBridgeTaskHandle          // Task handle
    );
}