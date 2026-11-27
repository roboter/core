#ifndef _DRIVER_H_
#define _DRIVER_H_

#include "MCIMX6X_M4.h"
#include "my_machine.h"
#include "hal.h"

/* Place time-critical stepper ISRs in zero-wait-state TCML */
#define TCM_CODE __attribute__((section(".tcm_code")))

/*
 * Protoneer Arduino CNC Shield v3 -> UDOO Neo M4 GPIO Mapping
 * (Verified from UDOO Neo arduinoToMqx_Pin table)
 *
 * D2  -> GPIO4_IO08 : X_STEP
 * D3  -> GPIO5_IO15 : Y_STEP
 * D4  -> GPIO5_IO14 : Z_STEP
 * D5  -> GPIO5_IO13 : X_DIR
 * D6  -> GPIO5_IO12 : Y_DIR
 * D7  -> GPIO5_IO21 : Z_DIR
 * D8  -> GPIO4_IO09 : STEPPERS_DISABLE (EN, active LOW)
 * D9  -> GPIO5_IO20 : X_LIMIT
 * D10 -> GPIO5_IO18 : Y_LIMIT
 * D11 -> GPIO5_IO19 : Z_LIMIT
 * D12 -> GPIO4_IO04 : SPINDLE_ENABLE
 * D13 -> GPIO4_IO06 : SPINDLE_DIRECTION / Status LED
 */

#define X_STEP_PORT     GPIO4
#define X_STEP_PIN      8u
#define Y_STEP_PORT     GPIO5
#define Y_STEP_PIN      15u
#define Z_STEP_PORT     GPIO5
#define Z_STEP_PIN      14u

#define X_DIR_PORT      GPIO5
#define X_DIR_PIN       13u
#define Y_DIR_PORT      GPIO5
#define Y_DIR_PIN       12u
#define Z_DIR_PORT      GPIO5
#define Z_DIR_PIN       21u

#define STEP_EN_PORT    GPIO4
#define STEP_EN_PIN     9u

#define X_LIMIT_PORT    GPIO5
#define X_LIMIT_PIN     20u
#define Y_LIMIT_PORT    GPIO5
#define Y_LIMIT_PIN     18u
#define Z_LIMIT_PORT    GPIO5
#define Z_LIMIT_PIN     19u

#define SPINDLE_EN_PORT GPIO4
#define SPINDLE_EN_PIN  4u
#define SPINDLE_DIR_PORT GPIO4
#define SPINDLE_DIR_PIN 6u

#endif /* _DRIVER_H_ */
