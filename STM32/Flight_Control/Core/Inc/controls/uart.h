/*
 * uart.h
 *
 *  Created on: 16 de nov. de 2026
 *      Author: NHYZBRP
 */

#ifndef INC_CONTROLS_UART_H_
#define INC_CONTROLS_UART_H_

#include "main.h"

#define UART_TIMER 50 //ms
#define RX_BUFFER_SIZE 8

// Quadro STM -> ESP (24 bytes):
// [0xAA][life][bat_L][bat_H][sp_roll L/H][sp_pitch L/H][sp_yaw L/H][out_roll L/H][out_pitch L/H][out_yaw L/H]
//       [ang_roll L/H][ang_pitch L/H][ang_yaw L/H][checksum][0x55]
//   bateria  : centésimos de volt (1185 = 11,85 V), 16 bits, byte baixo primeiro
//   sp_*     : pid_*_setpoint x 10 (graus/s), int16, byte baixo primeiro
//   out_*    : pid_output_* x 10, int16, byte baixo primeiro
//   ang_*    : angle_roll / angle_pitch / angle_yaw x 10 (graus), int16, byte baixo primeiro
//   checksum : soma (8 bits) dos bytes 1 a 21 (life..ang_yaw_H)
// Só uint8_t para não ter bytes de preenchimento (sizeof = 24)
typedef struct {
	uint8_t startbit;
	uint8_t Life_Signal;
	uint8_t battery_l;
	uint8_t battery_h;
	uint8_t pid[12];
	uint8_t angle[6];
	uint8_t checksum;
	uint8_t endbit;
} MCU_Data_t;

// Comandos recebidos do ESP
extern volatile uint8_t receiver_input[5];      // [1] roll, [2] pitch, [3] potência, [4] yaw  (0..255)
extern volatile uint8_t receiver_on;            // botão LIGAR/DESLIGAR do celular (flags bit0)
extern volatile uint8_t receiver_pid_reset;     // botão ZERAR PID do celular (flags bit1)
extern volatile uint32_t receiver_last_frame;   // HAL_GetTick() do último quadro válido


void uart_enable();
void uart_tick();

#endif /* INC_CONTROLS_UART_H_ */
