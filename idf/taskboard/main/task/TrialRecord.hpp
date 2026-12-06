/**
 * Robothon Task Board Firmware
 */

#pragma once

#include <task/Task.hpp>

#include <cstdint>
#include <string>
#include <vector>

/**
 * @struct TrialRecord
 *
 * @brief Self-contained snapshot of a trial attempt
 *
 * @details Copies everything needed to report a trial, so it stays valid after the Task object
 *          is restarted or deleted (e.g. micro-ROS tasks are freed when they finish).
 */
struct TrialRecord
{
    std::string task_name;                      ///< Name of the task
    std::string trial_id;                       ///< Unique identifier of the trial attempt (task UUID)
    uint32_t attempt_number = 0;                ///< Per-board trial attempt counter (0 = no attempt yet)
    bool is_human = false;                      ///< Executed by a human
    bool completed = false;                     ///< True if all steps were completed
    int64_t total_time = -1;                    ///< Total counted time in microseconds
    std::vector<int64_t> subtask_times;         ///< Subtask times in microseconds (-1 if not completed)
    std::vector<std::string> subtask_names;     ///< Subtask names, same order as subtask_times

    /**
     * @brief Creates a snapshot of a task
     *
     * @param task Task to snapshot
     *
     * @return Trial record
     */
    static TrialRecord from_task(
            const Task& task)
    {
        TrialRecord record;
        record.task_name = task.name();
        record.trial_id = task.unique_id();
        record.attempt_number = task.attempt_number();
        record.is_human = task.is_human_task();
        record.completed = task.done();
        record.total_time = task.total_task_time();

        const auto& subtasks = task.subtasks();

        for (size_t i = 0; i < subtasks.size(); i++)
        {
            record.subtask_names.push_back(subtasks[i].name);
            record.subtask_times.push_back(task.subtask_time(i));
        }

        return record;
    }
};
