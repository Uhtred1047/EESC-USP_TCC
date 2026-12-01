/*
 * imu.h
 *
 *  Created on: 16 de nov. de 2026
 *      Author: NHYZBRP
 */

#ifndef INC_CONTROLS_IMU_H_
#define INC_CONTROLS_IMU_H_

#include "main.h"

// Configuração dos eixos:
// bits 1..0 = eixo do sensor (1 = X, 2 = Y, 3 = Z), bit 7 = eixo invertido
// Montagem do ASM330LHH: face para cima, bolinha do pino 1 no canto traseiro-direito
//   => X do chip aponta para a ESQUERDA, Y do chip aponta para TRÁS, Z para CIMA
#define ROLL_AXIS   0b10000010      // -Y: gyro_roll  + quando o lado esquerdo sobe
#define PITCH_AXIS  0b10000001      // -X: gyro_pitch + quando o nariz sobe
#define YAW_AXIS    0b10000011      // -Z: gyro_yaw   + quando o nariz gira para a direita

#define GYRO_LSB_DPS   57.14f       // LSB por grau/s com +-500 dps
#define GYRO_ANGLE     0.00007f     // = 1 / (250 Hz * 57.14)
#define GYRO_ANGLE_RAD 0.000001222f // = GYRO_ANGLE * pi / 180

extern int cal_int;
extern float gyro_axis[4], acc_axis[4], gyro_axis_cal[4];
extern float gyro_roll, gyro_pitch, gyro_yaw;
extern float acc_x, acc_y, acc_z;
extern float acc_cal_x, acc_cal_y, acc_cal_z;

void imu_initialize();
void imu_calibrate();
void imu_tick();

uint8_t readReg(uint8_t reg, uint8_t CS);
void writeReg(uint8_t reg, uint8_t value, uint8_t CS);


#endif /* INC_CONTROLS_IMU_H_ */
