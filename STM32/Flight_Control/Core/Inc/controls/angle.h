/*
 * angle.h
 *
 *  Created on: 17 de nov. de 2026
 *      Author: NHYZBRP
 *
 *  Entrada do PID (gyro em graus/s), ângulo de roll/pitch (gyro + acelerômetro)
 *  e correção do auto-level.
 */

#ifndef INC_CONTROLS_ANGLE_H_
#define INC_CONTROLS_ANGLE_H_

#include "main.h"

#define AUTO_LEVEL_GAIN   15        // level_adjust = ângulo * 15 (depois o PID divide por 3)

extern uint8_t auto_level;
extern float acc_pitch_offset, acc_roll_offset;
extern float gyro_roll_input, gyro_pitch_input, gyro_yaw_input;
extern float angle_roll_acc, angle_pitch_acc, angle_pitch, angle_roll;
extern float angle_yaw;                    // Só para mostrar no celular (gyro integrado, deriva)
extern float roll_level_adjust, pitch_level_adjust;

void angle_calibrate();
void angle_update();
void angle_reset();

#endif /* INC_CONTROLS_ANGLE_H_ */
