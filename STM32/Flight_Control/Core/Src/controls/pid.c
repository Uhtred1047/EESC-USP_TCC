/*
 * pid.c
 *
 *  Created on: 17 de nov. de 2026
 *      Author: NHYZBRP
 */

#include "controls/pid.h"
#include "controls/angle.h"
#include "controls/receiver.h"

///////////////////////////////////////////////////////////////////////////////
// Ganhos do PID
///////////////////////////////////////////////////////////////////////////////
float pid_p_gain_roll = 1;                 // Ganho P de roll (1.0)
float pid_i_gain_roll = 0.01;              // Ganho I de roll (0.01)
float pid_d_gain_roll = 12;                // Ganho D de roll (12)
int pid_max_roll = 400;                    // Saída máxima do PID (+/-)

float pid_p_gain_pitch = 1;                // Pitch = roll (em C não dá para inicializar com outra variável global)
float pid_i_gain_pitch = 0.01;
float pid_d_gain_pitch = 12;
int pid_max_pitch = 400;

float pid_p_gain_yaw = 4;                  // Ganho P de yaw (4.0)
float pid_i_gain_yaw = 0.02;               // Ganho I de yaw (0.02)
float pid_d_gain_yaw = 0;                  // Ganho D de yaw
int pid_max_yaw = 400;

float pid_i_mem_roll, pid_roll_setpoint, pid_output_roll, pid_last_roll_d_error;
float pid_i_mem_pitch, pid_pitch_setpoint, pid_output_pitch, pid_last_pitch_d_error;
float pid_i_mem_yaw, pid_yaw_setpoint, pid_output_yaw, pid_last_yaw_d_error;


///////////////////////////////////////////////////////////////////////////////
// Zona morta de 16 us em volta do centro (1500)
///////////////////////////////////////////////////////////////////////////////
static float stick_to_setpoint(int channel){
	if(channel > 1508)return channel - 1508;
	if(channel < 1492)return channel - 1492;
	return 0;
}


///////////////////////////////////////////////////////////////////////////////
// Setpoints em graus/s: stick menos a correção do auto-level
///////////////////////////////////////////////////////////////////////////////
void pid_setpoint_update(){
	pid_roll_setpoint = (stick_to_setpoint(receiver_input_channel_1) - roll_level_adjust) / SETPOINT_DIVISOR;
	pid_pitch_setpoint = (stick_to_setpoint(receiver_input_channel_2) - pitch_level_adjust) / SETPOINT_DIVISOR;

	pid_yaw_setpoint = 0;
	if(receiver_input_channel_3 > THROTTLE_LOW){                        // Não gira em yaw com a potência no mínimo
		pid_yaw_setpoint = stick_to_setpoint(receiver_input_channel_4) / YAW_SETPOINT_DIVISOR;
	}
}


///////////////////////////////////////////////////////////////////////////////
// PID
///////////////////////////////////////////////////////////////////////////////
void calculate_pid(){
	float pid_error_temp;

	// Roll
	pid_error_temp = gyro_roll_input - pid_roll_setpoint;
	pid_i_mem_roll += pid_i_gain_roll * pid_error_temp;
	if(pid_i_mem_roll > pid_max_roll)pid_i_mem_roll = pid_max_roll;
	else if(pid_i_mem_roll < pid_max_roll * -1)pid_i_mem_roll = pid_max_roll * -1;

	pid_output_roll = pid_p_gain_roll * pid_error_temp + pid_i_mem_roll + pid_d_gain_roll * (pid_error_temp - pid_last_roll_d_error);
	if(pid_output_roll > pid_max_roll)pid_output_roll = pid_max_roll;
	else if(pid_output_roll < pid_max_roll * -1)pid_output_roll = pid_max_roll * -1;

	pid_last_roll_d_error = pid_error_temp;

	// Pitch
	pid_error_temp = gyro_pitch_input - pid_pitch_setpoint;
	pid_i_mem_pitch += pid_i_gain_pitch * pid_error_temp;
	if(pid_i_mem_pitch > pid_max_pitch)pid_i_mem_pitch = pid_max_pitch;
	else if(pid_i_mem_pitch < pid_max_pitch * -1)pid_i_mem_pitch = pid_max_pitch * -1;

	pid_output_pitch = pid_p_gain_pitch * pid_error_temp + pid_i_mem_pitch + pid_d_gain_pitch * (pid_error_temp - pid_last_pitch_d_error);
	if(pid_output_pitch > pid_max_pitch)pid_output_pitch = pid_max_pitch;
	else if(pid_output_pitch < pid_max_pitch * -1)pid_output_pitch = pid_max_pitch * -1;

	pid_last_pitch_d_error = pid_error_temp;

	// Yaw
	pid_error_temp = gyro_yaw_input - pid_yaw_setpoint;
	pid_i_mem_yaw += pid_i_gain_yaw * pid_error_temp;
	if(pid_i_mem_yaw > pid_max_yaw)pid_i_mem_yaw = pid_max_yaw;
	else if(pid_i_mem_yaw < pid_max_yaw * -1)pid_i_mem_yaw = pid_max_yaw * -1;

	pid_output_yaw = pid_p_gain_yaw * pid_error_temp + pid_i_mem_yaw + pid_d_gain_yaw * (pid_error_temp - pid_last_yaw_d_error);
	if(pid_output_yaw > pid_max_yaw)pid_output_yaw = pid_max_yaw;
	else if(pid_output_yaw < pid_max_yaw * -1)pid_output_yaw = pid_max_yaw * -1;

	pid_last_yaw_d_error = pid_error_temp;
}


///////////////////////////////////////////////////////////////////////////////
// Zera o PID ao ligar os motores, para uma partida sem solavanco
///////////////////////////////////////////////////////////////////////////////
void pid_reset(){
	pid_i_mem_roll = 0;
	pid_last_roll_d_error = 0;
	pid_i_mem_pitch = 0;
	pid_last_pitch_d_error = 0;
	pid_i_mem_yaw = 0;
	pid_last_yaw_d_error = 0;
}
