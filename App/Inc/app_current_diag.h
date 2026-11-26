#ifndef APP_CURRENT_DIAG_H_
#define APP_CURRENT_DIAG_H_

#include <stdbool.h>
#include <stdint.h>

#include "motor_types.h"

/**
 * @brief Runtime current-sampling values used during board bring-up.
 *
 * The structure is intentionally public so it can be inspected in a
 * debugger without adding a transport or command protocol first.
 */
typedef struct
{
    PhaseCurrent_t phase_current;
    float phase_sum_A;
    uint32_t sample_count;
    uint32_t invalid_sample_count;
    bool sample_valid;
} AppCurrentDiagnostic_t;

/**
 * @brief Current diagnostics for every motor channel.
 */
extern volatile AppCurrentDiagnostic_t
    app_current_diagnostic[MOTOR_ID_COUNT];

/**
 * @brief Start ADC sampling and the safe timer-only trigger source.
 *
 * @return True when both ADC channels and both timer triggers start.
 * @note EN_GATE is enabled only after the safety checks pass. No PWM output
 *       channel is started by this diagnostic path.
 */
bool AppCurrentDiagnostic_Start(void);

/**
 * @brief Run one non-blocking current-diagnostic update.
 */
void AppCurrentDiagnostic_Run(void);

#endif /* APP_CURRENT_DIAG_H_ */
