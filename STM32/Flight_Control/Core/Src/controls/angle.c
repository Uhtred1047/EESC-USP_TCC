/*
 * angle.c
 *
 *  Created on: 17 de nov. de 2026
 *      Author: NHYZBRP
 */

#include "controls/angle.h"
#include "controls/imu.h"
#include <math.h>

uint8_t auto_level = 1;                    // Auto-level ligado (1) ou desligado (0)

float gyro_roll_input, gyro_pitch_input, gyro_yaw_input;
float angle_roll_acc, angle_pitch_acc, angle_pitch, angle_roll;
float roll_level_adjust, pitch_level_adjust;
float acc_total_vector;
float acc_pitch_offset, acc_roll_offset;   // Ângulo do acelerômetro com o drone nivelado (medido no boot)
float angle_yaw;                           // Rumo pelo gyro integrado (só para o celular; não entra no controle)


///////////////////////////////////////////////////////////////////////////////
// Calibração do acelerômetro, medida no boot com a média do imu_calibrate():
// o drone precisa ligar NIVELADO
///////////////////////////////////////////////////////////////////////////////
void angle_calibrate(){
	float total = sqrtf((acc_cal_x*acc_cal_x)+(acc_cal_y*acc_cal_y)+(acc_cal_z*acc_cal_z));
	if(total <= 0)return;                                               // IMU sem leitura: mantém 0
	acc_pitch_offset = asinf(acc_cal_y/total)* 57.296f;
	acc_roll_offset = asinf(acc_cal_x/total)* -57.296f;
}


///////////////////////////////////////////////////////////////////////////////
// Usa a leitura do imu_tick() para calcular a entrada do PID, o ângulo e o
// level_adjust
///////////////////////////////////////////////////////////////////////////////
void angle_update(){
	// 57.14 = 1 grau/s. Entrada do PID em graus/s, com filtro passa-baixa
	gyro_roll_input = (gyro_roll_input * 0.7f) + ((gyro_roll / GYRO_LSB_DPS) * 0.3f);
	gyro_pitch_input = (gyro_pitch_input * 0.7f) + ((gyro_pitch / GYRO_LSB_DPS) * 0.3f);
	gyro_yaw_input = (gyro_yaw_input * 0.7f) + ((gyro_yaw / GYRO_LSB_DPS) * 0.3f);

	// Ângulo pelo giroscópio
	angle_pitch += gyro_pitch * GYRO_ANGLE;                             // Soma o ângulo percorrido neste ciclo
	angle_roll += gyro_roll * GYRO_ANGLE;

	angle_pitch -= angle_roll * sinf(gyro_yaw * GYRO_ANGLE_RAD);        // Se girou em yaw, passa o roll para o pitch
	angle_roll += angle_pitch * sinf(gyro_yaw * GYRO_ANGLE_RAD);        // e o pitch para o roll

	// Yaw: sem magnetômetro não há correção, então deriva devagar. Fica entre -180 e 180
	angle_yaw += gyro_yaw * GYRO_ANGLE;
	if(angle_yaw > 180.0f)angle_yaw -= 360.0f;
	else if(angle_yaw < -180.0f)angle_yaw += 360.0f;

	// Ângulo pelo acelerômetro
	acc_total_vector = sqrtf((acc_x*acc_x)+(acc_y*acc_y)+(acc_z*acc_z));

	if(fabsf(acc_y) < acc_total_vector){                                // Evita NaN no asin
		angle_pitch_acc = asinf(acc_y/acc_total_vector)* 57.296f;
	}
	if(fabsf(acc_x) < acc_total_vector){
		angle_roll_acc = asinf(acc_x/acc_total_vector)* -57.296f;
	}

	angle_pitch_acc -= acc_pitch_offset;                                // Calibração do acelerômetro (pitch)
	angle_roll_acc -= acc_roll_offset;                                  // Calibração do acelerômetro (roll)

	// Filtro complementar: o acelerômetro corrige a deriva do giroscópio
	angle_pitch = angle_pitch * 0.9996f + angle_pitch_acc * 0.0004f;
	angle_roll = angle_roll * 0.9996f + angle_roll_acc * 0.0004f;

	pitch_level_adjust = angle_pitch * AUTO_LEVEL_GAIN;                 // Correção de ângulo (auto-level)
	roll_level_adjust = angle_roll * AUTO_LEVEL_GAIN;

	if(!auto_level){
		pitch_level_adjust = 0;
		roll_level_adjust = 0;
	}
}


///////////////////////////////////////////////////////////////////////////////
// Ao ligar os motores: começa o ângulo pelo acelerômetro
///////////////////////////////////////////////////////////////////////////////
void angle_reset(){
	angle_pitch = angle_pitch_acc;
	angle_roll = angle_roll_acc;
	angle_yaw = 0;                                                      // Rumo de referência = onde armou
}
