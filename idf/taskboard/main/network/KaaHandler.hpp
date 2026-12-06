/**
 * Robothon Task Board Firmware
 */

#pragma once

#include <network/JSONHandler.hpp>
#include <hal/TaskBoardDriver.hpp>
#include <task/TaskExecutor.hpp>
#include <task/TrialRecord.hpp>

#include <esp_mac.h>
#include <esp_log.h>

/**
 * @struct KaaHandler
 *
 * @brief Helper class for handling communication with Kaa IoT platform
 */
struct KaaHandler
{
    const char* TAG = "KaaHandler"; ///< Logging tag

    /**
     * @brief Constructs a new KaaHandler object
     *
     * @param task_board_driver Task board driver
     */
    KaaHandler(
            TaskBoardDriver& task_board_driver,
            TaskExecutor& task_executor)
        : task_board_driver_(task_board_driver)
        , task_executor_(task_executor)
    {
        uint8_t mac[6];
        esp_read_mac(mac, ESP_MAC_WIFI_STA);

        char KAA_URI[80];
        
        sprintf(KAA_URI, "http://cloud.kaaiot.com/kpc/kp1/c1v9jqmgul2l1s47m6bg-v0/dcx/task_board_%01X%02X/json", (mac[4] & 0x0F), mac[5]);

        // Make HTTP request to get latest release
        esp_http_client_config_t config = {};
        config.url = KAA_URI;
        config.method = HTTP_METHOD_POST;
        config.buffer_size = 512;
        config.crt_bundle_attach = esp_crt_bundle_attach;
        config.is_async = false;
        config.timeout_ms = 1000;

        client_ = esp_http_client_init(&config);

        esp_http_client_set_header(client_, "Content-Type", "application/json");
    }

    /**
     * @brief Destructor
     */
    ~KaaHandler()
    {
        esp_http_client_cleanup(client_);
    }

    /**
     * @brief Sends Kaa telemetry
     */
    void send_telemetry()
    {
        JSONHandler json_handler;
        json_handler.add_taskboard_status_kaaiot(task_board_driver_);

        TrialRecord trial;
        bool has_trial = false;
        bool trial_active = false;

        // Read task state while holding the executor lock, as the executor updates it from another thread
        task_executor_.execute_operation_on_task(pdMS_TO_TICKS(100), [&](Task* current, Task* precondition)
                {
                    // A trial is running once its precondition is met
                    if (current != nullptr && precondition == nullptr)
                    {
                        trial = TrialRecord::from_task(*current);
                        has_trial = true;
                        trial_active = true;
                    }

                    // Add current task status using the task board driver's default task
                    Task& default_task = task_board_driver_.get_default_task();
                    Task& default_precondition = task_board_driver_.get_default_task_precondition();
                    json_handler.add_task_status(default_task, &default_precondition);
                });

        // Otherwise report the last finished or cancelled trial
        if (!has_trial)
        {
            has_trial = task_executor_.get_last_trial(trial);
        }

        json_handler.add_trial_attempt_kaaiot(
            task_board_driver_.get_unique_id(),
            task_executor_.trial_attempt_count(),
            has_trial ? &trial : nullptr,
            trial_active);

        // Per-subtask time series: one data point per finished/cancelled trial, so charts are not
        // flooded with the same values every telemetry period
        const bool send_subtask_series = has_trial && !trial_active && trial.trial_id != last_reported_trial_id_;

        if (send_subtask_series)
        {
            json_handler.add_trial_subtask_series_kaaiot(trial);
        }

        const char* status = json_handler.get_json_string();

        esp_http_client_set_post_field(client_, status, strlen(status));

        // Best effort approach, do not complain on failure
        const esp_err_t err = esp_http_client_perform(client_);

        // Retry the subtask series in the next packet until Kaa accepts it
        if (send_subtask_series && ESP_OK == err)
        {
            const int code = esp_http_client_get_status_code(client_);

            if (code >= 200 && code < 300)
            {
                last_reported_trial_id_ = trial.trial_id;
                ESP_LOGI(TAG, "Reported subtask times of trial #%lu to Kaa", (unsigned long)trial.attempt_number);
            }
        }
    }

private:

    esp_http_client_handle_t client_;           ///< HTTP client handle
    TaskBoardDriver& task_board_driver_;  ///< Task board driver
    TaskExecutor& task_executor_;         ///< Task executor, source of trial attempt data
    std::string last_reported_trial_id_;  ///< Trial whose subtask time series was last accepted by Kaa
};