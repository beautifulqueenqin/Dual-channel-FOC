# Dual-Channel FOC

Firmware project for an STM32F405-based dual-channel field-oriented control (FOC) motor driver.

## Development Log

### 2026-11-08 — Project Foundation and FOC Mathematics

- Created the STM32F405 dual-channel FOC firmware project, CMake build presets, STM32CubeMX configuration, and debugger launch configuration.
- Added shared motor-control data types for phase current, alpha-beta current and voltage, d-q current and voltage, PWM duty, motor identifiers, and sine/cosine values.
- Added a reusable discrete PI controller with output limiting and conditional-integration anti-windup.
- Added the portable FOC mathematics module: Clarke, Park, inverse Park, electrical-angle sine/cosine, value clamping, and bus-voltage-limited min-max SVPWM.
- Kept the control algorithms independent of STM32 HAL and peripheral registers.
- Updated the `nFAULT` GPIO configuration to use an internal pull-up on the falling-edge interrupt input.
- Verified the PI and FOC mathematics source files with strict C syntax checks.

### 2026-11-12 — Dual-Motor Runtime and Host Tests

- Added the reusable single-motor FOC state and the dual-motor coordinator.
- Added motor configuration, initialization state, enable/disable handling, and software fault transition support.
- Added host-side tests for the FOC motor and dual-motor modules.
- Added the corresponding CMake test targets and kept the motor-control modules portable outside the STM32 target.

### 2026-11-16 — BSP Bring-Up and Encoder Diagnostics

- Added the board-support layers for PWM, injected ADC current sensing, SPI encoder sampling, DRV8301 safety control, and application configuration.
- Added zero-current ADC offset calibration and reconstructed three-phase current access.
- Added `EN_GATE` control, active-low `nFAULT` fault handling, a software fault latch, and safe power-stage shutdown.
- Added encoder diagnostics for raw-angle validity, wrap-aware continuity, large-step detection, direction detection, mechanical-angle conversion, and electrical-angle conversion.
- Kept encoder and safety diagnostic values visible to the debugger for board bring-up.

### 2026-11-26 — ADC Trigger Bring-Up and Current Diagnostics

- Added `BspPwm_StartAdcTriggerOnly()` to start timer update events without enabling any PWM output channel.
- Changed both injected ADC groups to use the verified `TIM1_TRGO` trigger path instead of the unverified independent `TIM1_CC4`/`TIM8_CC4` path.
- Added the non-blocking `AppCurrentDiagnostic` module with debugger-visible sample counters, invalid-sample counters, validity flags, and reconstructed phase currents.
- Added a safe startup order: ADC first, timer-only trigger second, safety-gated `EN_GATE` enable third, settling delay, then calibration/diagnostics.
- Verified on hardware that the injected ADC sample counters can increase continuously on both motor channels.
- Hardware power-stage validation remains open: with `PVDD1` and `EN_GATE` present, the DRV8301 internal `AVDD`, `DVDD`, and `GVDD` rails still require confirmation at the actual device pins.

## Current Scope

The project now contains the first STM32F405 bring-up path in addition to the portable FOC building blocks:

- dual-motor configuration and initialization;
- SPI encoder sampling, mechanical-to-electrical angle conversion, wrapped-angle continuity checks, and direction diagnostics;
- DRV8301 safety control through `EN_GATE` and the active-low `nFAULT` interrupt;
- dual injected-ADC current sampling with offset calibration;
- timer-only ADC trigger mode, which starts timer update events without enabling any PWM output channel;
- debugger-visible current and encoder diagnostic state for board bring-up.

The real-time FOC current controller, SVPWM command path, and closed-loop motor rotation are not enabled yet.

## ADC and Current-Sense Bring-Up

The current-sense path is intentionally staged to keep the power stage safe:

1. Start the injected ADC conversions.
2. Start the timer bases in `BspPwm_StartAdcTriggerOnly()`; no PWM compare output is enabled.
3. Enable the DRV8301 gate through `BspSafety_TryEnablePowerStage()` only if no fault is latched.
4. Wait for the DRV8301 analog blocks to leave standby.
5. Collect zero-current samples and calculate the two-channel offsets.
6. Disable `EN_GATE` and stop the ADC/timer activity after calibration.

For the current hardware configuration, both ADC injected groups use `TIM1_TRGO` as the trigger source. This is the verified bring-up route; the original independent `TIM1_CC4`/`TIM8_CC4` route is not currently used.

The debugger-visible values are exposed through `app_current_diagnostic[]`, including `sample_count`, `invalid_sample_count`, `sample_valid`, and the reconstructed phase currents.

## Hardware Bring-Up Checklist

Perform the following checks with the motor disconnected and a current-limited DC bus:

- Confirm `PVDD1` is approximately 12 V and `VDD_SPI` is 3.3 V at the DRV8301 pins.
- With `EN_GATE` low, confirm the gate driver remains disabled.
- With `EN_GATE` high, verify that the DRV8301 internal `AVDD`, `DVDD`, and `GVDD` rails become non-zero.
- Confirm the exposed PowerPad/GND is soldered to the power ground plane.
- Confirm the CP1/CP2 capacitor, GVDD/DVDD/AVDD bypass capacitors, REF connection, and SO1/SO2 RC filters match the schematic.
- Verify the `nFAULT` and `nOCTW` inputs have a valid pull-up, either externally or through the configured MCU pull-up.

Do not connect the motor or apply PWM commands until the ADC sample counters increase continuously, current offsets are stable, and no safety fault is latched.

## Build and Test

Build the firmware with:

```bash
cmake --build --preset Debug
```

The host-side tests are in `Tests/`. The embedded bring-up diagnostics are intended to be inspected with the STM32 debugger before enabling closed-loop control.

## Planned Next Steps

1. Resolve any remaining DRV8301 power-stage or assembly faults on hardware.
2. Validate current polarity, ADC scaling, and offset stability on both motor channels.
3. Validate encoder direction and the mechanical-to-electrical angle mapping while turning the shaft by hand.
4. Connect one motor's current loop to the verified ADC/PWM timing path.
5. Extend the validated loop to coordinated dual-motor control.
