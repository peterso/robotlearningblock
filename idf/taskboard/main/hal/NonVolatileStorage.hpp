/**
 * Robothon Task Board Firmware
 */

#pragma once

#include <task/Task.hpp>

#include <esp_spiffs.h>
#include <esp_log.h>
#include <nvs_flash.h>

#include <algorithm>
#include <cstring>

/**
 * @struct NonVolatileStorage
 *
 * @brief Manages persistent storage of task execution data using SPIFFS
 */
struct NonVolatileStorage
{
    const char* TAG = "NonVolatileStorage";   ///< Logging tag

    /**
     * @brief Constructs a new NonVolatileStorage object
     * @details Initializes SPIFFS filesystem and creates/validates the CSV log file
     *
     * @param device_id Unique identifier for the device
     */
    NonVolatileStorage(
            const std::string& device_id)
        : device_id_(device_id)
    {
        ESP_LOGI(TAG, "Initializing SPIFFS");

        esp_vfs_spiffs_conf_t conf = {
            .base_path = "/spiffs",
            .partition_label = NULL,
            .max_files = 5,
            .format_if_mount_failed = true
        };

        esp_err_t ret = esp_vfs_spiffs_register(&conf);

        if (ret != ESP_OK)
        {
            if (ret == ESP_FAIL)
            {
                ESP_LOGE(TAG, "Failed to mount or format filesystem");
            }
            else if (ret == ESP_ERR_NOT_FOUND)
            {
                ESP_LOGE(TAG, "Failed to find SPIFFS partition");
            }
            else
            {
                ESP_LOGE(TAG, "Failed to initialize SPIFFS (%s)", esp_err_to_name(ret));
            }

            return;
        }

        size_t total = 0, used = 0;
        ret = esp_spiffs_info(NULL, &total, &used);

        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to get SPIFFS partition information (%s)", esp_err_to_name(ret));
        }
        else
        {
            ESP_LOGI(TAG, "Partition size: total: %d, used: %d", total, used);
        }

        initialize_csv_file();

        // Load the per-board trial attempt counter (NVS must already be initialized by app_main)
        if (ESP_OK == nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_handle_))
        {
            nvs_ok_ = true;

            if (ESP_OK != nvs_get_u32(nvs_handle_, NVS_TRIAL_COUNT_KEY, &trial_attempt_count_))
            {
                trial_attempt_count_ = 0;
            }

            ESP_LOGI(TAG, "Trial attempt counter: %lu", (unsigned long)trial_attempt_count_);
        }
        else
        {
            ESP_LOGE(TAG, "Failed to open NVS, trial attempt counter will not persist across reboots");
        }
    }

    /**
     * @brief Destructor that cleanly unmounts SPIFFS
     */
    ~NonVolatileStorage()
    {
        if (nvs_ok_)
        {
            nvs_close(nvs_handle_);
        }

        esp_vfs_spiffs_unregister(NULL);
        ESP_LOGI(TAG, "SPIFFS unmounted");
    }

    /**
     * @brief Adds a new task execution record to the log file
     * @details Creates a CSV entry with task name, execution time, and execution mode
     *
     * @param task Reference to completed task
     * @param is_human true if executed by human, false if by robot
     */
    void add_new_register(
            const Task& task,
            bool is_human)
    {
        FILE* file = fopen(NonVolatileStorage::log_file().c_str(), "a");

        if (file == NULL)
        {
            ESP_LOGE(TAG, "File not properly initialized");

            return;
        }

        // Write CSV line: protocol name, protocol time, protocol score, is_human, protocol id,
        // [step times], [subtask times], [subtask names]
        fprintf(file, "%s,%lld,%f,%d,%s,",
                task.name().c_str(),
                task.total_task_time(),
                task.final_score(),
                is_human ? 1 : 0,
                task.unique_id().c_str());

        // Write a vector with the time completion of each Task Step
        fprintf(file, "[");

        for (size_t i = 0; i < task.total_steps(); i++)
        {
            int64_t step_time = task.step_done_time(i);

            fprintf(file, "%lld", step_time);

            if (i < task.total_steps() - 1)
            {
                fprintf(file, ",");
            }
        }

        fprintf(file, "]");

        // Write a vector with the execution time of each subtask (empty if the task defines no subtasks)
        const auto& subtasks = task.subtasks();

        fprintf(file, ",[");

        for (size_t i = 0; i < subtasks.size(); i++)
        {
            fprintf(file, "%s%lld", i > 0 ? "," : "", task.subtask_time(i));
        }

        // Write the matching subtask names so the dashboard can label the times
        fprintf(file, "],[");

        for (size_t i = 0; i < subtasks.size(); i++)
        {
            std::string name = subtasks[i].name;
            std::replace(name.begin(), name.end(), '"', '\'');
            fprintf(file, "%s\"%s\"", i > 0 ? "," : "", name.c_str());
        }

        fprintf(file, "]\n");

        // Ensure data is written to file
        fflush(file);

        ESP_LOGI(TAG, "Added new register: %s, %lld, %f, %d",
                task.name().c_str(), task.total_task_time(), task.final_score(), is_human ? 1 : 0);

        fclose(file);
    }

    /**
     * @brief Increments and persists the per-board trial attempt counter
     *
     * @details The counter is monotonic: it survives reboots and is not reset when the leaderboard is cleared.
     *
     * @return The new attempt number (first attempt is 1)
     */
    uint32_t next_trial_attempt()
    {
        trial_attempt_count_++;

        if (nvs_ok_)
        {
            if (ESP_OK != nvs_set_u32(nvs_handle_, NVS_TRIAL_COUNT_KEY, trial_attempt_count_) ||
                    ESP_OK != nvs_commit(nvs_handle_))
            {
                ESP_LOGE(TAG, "Failed to persist trial attempt counter");
            }
        }

        return trial_attempt_count_;
    }

    /**
     * @brief Gets the current value of the per-board trial attempt counter
     *
     * @return Number of trial attempts started on this board
     */
    uint32_t trial_attempt_count() const
    {
        return trial_attempt_count_;
    }

    /**
     * @brief Gets the path to the log file
     * @return Reference to log file path string
     */
    static const std::string& log_file()
    {
        static const std::string log_file = "/spiffs/taskboard.csv";

        return log_file;
    }

    /**
     * @brief Clears all records from the log file
     * @details Reinitializes the file with headers while maintaining device ID
     */
    void clear_log()
    {
        FILE* file = fopen(NonVolatileStorage::log_file().c_str(), "w");

        if (file == NULL)
        {
            ESP_LOGE(TAG, "Failed to open file for clearing");

            return;
        }

        write_header(file);

        fflush(file);
        fclose(file);
    }

private:

    /**
     * @brief Initializes or validates the CSV log file
     *
     * @details Creates a new file with headers if it doesn't exist or has incorrect format.
     *          Otherwise opens existing file in append mode.
     */
    void initialize_csv_file()
    {
        // First try to open file for reading to check if it exists and has header
        FILE* file = fopen(NonVolatileStorage::log_file().c_str(), "r");
        bool create_new_file = false;

        if (file == NULL)
        {
            // File doesn't exist, need to create new
            create_new_file = true;
            ESP_LOGI(TAG, "File doesn't exist");
        }
        else
        {
            // Check if file has correct header
            char first_line[64];

            if (fgets(first_line, sizeof(first_line), file) == NULL)
            {
                create_new_file = true; // File is empty
                ESP_LOGI(TAG, "File is empty");
            }
            else
            {
                if (strncmp(first_line, "# DEVICE_ID=", 12) != 0)
                {
                    create_new_file = true; // Incorrect header
                    ESP_LOGI(TAG, "Incorrect header");
                }
            }

            fclose(file);
        }

        // Open file in appropriate mode
        if (create_new_file)
        {
            ESP_LOGI(TAG, "Creating new CSV file");
            file = fopen(NonVolatileStorage::log_file().c_str(), "w"); // New file with write mode

            if (file == NULL)
            {
                ESP_LOGE(TAG, "Failed to create new file");

                return;
            }

            write_header(file);
        }
        else
        {
            ESP_LOGI(TAG, "Opening existing CSV file for append");
            file = fopen(NonVolatileStorage::log_file().c_str(), "a"); // Append mode for existing file

            if (file == NULL)
            {
                ESP_LOGE(TAG, "Failed to open existing file for append");

                return;
            }
        }

        fflush(file);
        fclose(file);
    }

    /**
     * @brief Write header
     *
     * @param file File to write header
     */
    void write_header(
            FILE* file)
    {
        fprintf(file, "# DEVICE_ID=%s\n", device_id_.c_str());
        fprintf(file, "task_name,total_time_us,score,is_human,task_uuid,step_times_us,subtask_times_us,subtask_names\n");
    }

    static constexpr const char* NVS_NAMESPACE = "taskboard";          ///< NVS namespace
    static constexpr const char* NVS_TRIAL_COUNT_KEY = "trial_count";  ///< NVS key for the trial attempt counter

    const std::string& device_id_;    ///< Reference to device's unique identifier
    nvs_handle_t nvs_handle_ = 0;     ///< NVS handle for persistent counters
    bool nvs_ok_ = false;             ///< True if NVS was opened successfully
    uint32_t trial_attempt_count_ = 0;    ///< Per-board trial attempt counter
};
