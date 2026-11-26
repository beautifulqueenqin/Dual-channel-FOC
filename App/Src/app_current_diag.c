/* Application-level current-sampling diagnostics. */
#include "app_current_diag.h"

#include "bsp_current.h"
#include "bsp_pwm.h"
#include "bsp_safety.h"
#include "main.h"

#define APP_CURRENT_DIAGNOSTIC_PERIOD_MS (20U)
#define APP_DRV_ENABLE_SETTLE_MS         (10U)

volatile AppCurrentDiagnostic_t
    app_current_diagnostic[MOTOR_ID_COUNT];

static bool app_current_diagnostic_started;

bool AppCurrentDiagnostic_Start(void)
{
    if (app_current_diagnostic_started)
    {
        return true;
    }

    /* Start ADC first so the timer trigger cannot arrive too early. */
    if (!BspCurrent_Start())
    {
        return false;
    }

    /* Keep gate outputs disabled; only timer updates are needed for ADC. */
    if (!BspPwm_StartAdcTriggerOnly())
    {
        BspCurrent_Stop();
        return false;
    }

    /* Enable the DRV8301 current amplifiers after the outputs are inactive. */
    if (!BspSafety_TryEnablePowerStage())
    {
        BspPwm_Stop();
        BspCurrent_Stop();
        return false;
    }

    HAL_Delay(APP_DRV_ENABLE_SETTLE_MS);

    if (BspSafety_IsFaultLatched() ||
        BspSafety_IsFaultInputActive())
    {
        BspSafety_DisablePowerStage();
        BspPwm_Stop();
        BspCurrent_Stop();
        return false;
    }

    app_current_diagnostic_started = true;
    return true;
}

void AppCurrentDiagnostic_Run(void)
{
    static uint32_t previous_tick;
    static bool scheduler_initialized;
    MotorId_t motor_id;
    uint32_t current_tick;

    if (!app_current_diagnostic_started)
    {
        return;
    }

    current_tick = HAL_GetTick();

    if (!scheduler_initialized)
    {
        scheduler_initialized = true;
        previous_tick = current_tick;
    }

    if ((current_tick - previous_tick) <
        APP_CURRENT_DIAGNOSTIC_PERIOD_MS)
    {
        return;
    }

    previous_tick = current_tick;

    for (motor_id = MOTOR_ID_0;
         motor_id < MOTOR_ID_COUNT;
         motor_id++)
    {
        PhaseCurrent_t phase_current;
        volatile AppCurrentDiagnostic_t *diagnostic;

        diagnostic = &app_current_diagnostic[motor_id];

        if (!BspCurrent_GetPhaseCurrent(
                motor_id,
                &phase_current))
        {
            diagnostic->sample_valid = false;
            diagnostic->invalid_sample_count++;
            continue;
        }

        diagnostic->phase_current = phase_current;
        diagnostic->phase_sum_A =
            phase_current.phase_a_A +
            phase_current.phase_b_A +
            phase_current.phase_c_A;
        diagnostic->sample_count++;
        diagnostic->sample_valid = true;
    }
}
