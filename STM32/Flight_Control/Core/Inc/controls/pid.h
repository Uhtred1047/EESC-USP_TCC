/*
 * pid.h
 *
 *  Created on: 17 de nov. de 2026
 *      Author: NHYZBRP
 *
 *  Setpoints (stick + auto-level) e PID de roll, pitch e yaw.
 */

#ifndef INC_CONTROLS_PID_H_
#define INC_CONTROLS_PID_H_

#include "main.h"

#define SETPOINT_DIVISOR 3.0f       // (500 - 8) / 3 = ~164 graus/s no máximo
#define YAW_SETPOINT_DIVISOR 6.0f   // Yaw com metade da sensibilidade: ~82 graus/s no máximo

extern float pid_roll_setpoint, pid_pitch_setpoint, pid_yaw_setpoint;
extern float pid_output_roll, pid_output_pitch, pid_output_yaw;

void pid_setpoint_update();
void calculate_pid();
void pid_reset();

#endif /* INC_CONTROLS_PID_H_ */
