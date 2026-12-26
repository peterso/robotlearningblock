// The class TaskStepEqualToRandom of the firmware, compiled for the PC: how often is the
// random slider target already reached when the step begins?
#include <cstdio>
#include <vector>
#include <task/TaskStepEqualToRandom.hpp>

static double free_steps(float slider, float tolerance, int draws)
{
    Sensor fader("FADER", [slider]() { return SensorMeasurement(slider); });
    TaskStepEqualToRandom step(fader, tolerance);
    int reached = 0;
    for (int i = 0; i < draws; i++)
    {
        step.initialize_step();   // called when the previous step is done
        reached += step.success();
    }
    return 100.0 * reached / draws;
}

int main()
{
    const float middle = 2047.0f / 4095.0f;
    std::printf("tolerance 0.05, 100000 draws, slider at 0.45: %.2f %%, 0.50: %.2f %%, 0.55: %.2f %%\n",
                free_steps(0.451f, 0.05f, 100000), free_steps(middle, 0.05f, 100000),
                free_steps(0.549f, 0.05f, 100000));
    std::printf("tolerance 2 (every target is reached), 1000 draws: %.0f %%\n", free_steps(middle, 2.0f, 1000));
    return 0;
}
