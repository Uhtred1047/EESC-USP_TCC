/*
 * uart.c
 *
 *  Created on: Jul 25, 2025
 *      Author: Guilherme Micai
 */

#include "controls/uart.h"
#include "drone.h"

/*============== Variáveis da UART ==============*/
extern UART_HandleTypeDef huart4;

MCU_Data_t package_transmit = {
		.startbit = 0xAA,
		.Life_Signal = 0,
		.endbit = 0x55
};
MCU_Data_t package_tx_copy;      // Cópia enviada: o envio por IT continua depois do uart_tick()

uint8_t rx_byte;
uint8_t rx_buffer[RX_BUFFER_SIZE];
uint8_t rx_index = 0;

uint32_t uart_timmer = 0;

volatile uint8_t receiver_input[5] = {0, 128, 128, 0, 128};
volatile uint8_t receiver_on = 0;
volatile uint8_t receiver_pid_reset = 0;
volatile uint32_t receiver_last_frame = 0;
/*===============================================*/


// Grava value x 10 como int16 (byte baixo primeiro) em p[0..1]
static void put_x10(uint8_t *p, float value){
	float v = value * 10.0f;
	if(v > 32767.0f)v = 32767.0f;
	if(v < -32768.0f)v = -32768.0f;
	int16_t i = (int16_t)v;
	p[0] = (uint16_t)i & 0xFF;
	p[1] = (uint16_t)i >> 8;
}

void uart_enable(){
	HAL_UART_Receive_IT(&huart4, &rx_byte, 1);
}


void uart_tick(){
	if (HAL_GetTick() - uart_timmer >= UART_TIMER){

		uint16_t battery = (uint16_t)battery_voltage;                  // Centésimos de volt
		package_transmit.battery_l = battery & 0xFF;
		package_transmit.battery_h = battery >> 8;

		put_x10(&package_transmit.pid[0], pid_roll_setpoint);
		put_x10(&package_transmit.pid[2], pid_pitch_setpoint);
		put_x10(&package_transmit.pid[4], pid_yaw_setpoint);
		put_x10(&package_transmit.pid[6], pid_output_roll);
		put_x10(&package_transmit.pid[8], pid_output_pitch);
		put_x10(&package_transmit.pid[10], pid_output_yaw);
		put_x10(&package_transmit.angle[0], angle_roll);
		put_x10(&package_transmit.angle[2], angle_pitch);
		put_x10(&package_transmit.angle[4], angle_yaw);

		uint8_t checksum = package_transmit.Life_Signal + package_transmit.battery_l + package_transmit.battery_h;
		for(uint8_t i = 0; i < 12; i++)checksum += package_transmit.pid[i];
		for(uint8_t i = 0; i < 6; i++)checksum += package_transmit.angle[i];
		package_transmit.checksum = checksum;

		package_tx_copy = package_transmit;
		HAL_UART_Transmit_IT(&huart4, (uint8_t*)&package_tx_copy, sizeof(package_tx_copy));

		// O LED é usado para os avisos do controlador, por isso não pisca aqui
		uart_timmer = HAL_GetTick();
	}
}


void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
	if (rx_index == 0 && rx_byte == 0xAA) {
		rx_buffer[rx_index++] = rx_byte;
	}
	else if (rx_index > 0) {
		rx_buffer[rx_index++] = rx_byte;

		if (rx_index == RX_BUFFER_SIZE) {
			if (rx_buffer[RX_BUFFER_SIZE-1] == 0x55) {
				// Quadro: [0xAA][flags][potência][pitch][roll][yaw][checksum][0x55]
				uint8_t checksum = rx_buffer[1] + rx_buffer[2] + rx_buffer[3] + rx_buffer[4] + rx_buffer[5];

				if (checksum == rx_buffer[6]) {
					receiver_on       = rx_buffer[1] & 0x01;
					if (rx_buffer[1] & 0x02) receiver_pid_reset = 1;   // Zerado pelo drone_tick()
					receiver_input[3] = rx_buffer[2];      // potência
					receiver_input[2] = rx_buffer[3];      // pitch
					receiver_input[1] = rx_buffer[4];      // roll
					receiver_input[4] = rx_buffer[5];      // yaw
					receiver_last_frame = HAL_GetTick();
				}
			}

			// Reinicia para o próximo pacote
			rx_index = 0;
		} else if (rx_index > RX_BUFFER_SIZE){
			rx_index = 0;
		}
	}

	// Reinicia a recepção do próximo byte
	HAL_UART_Receive_IT(&huart4, &rx_byte, 1);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart != &huart4) return;
    rx_index = 0;
    HAL_UART_Receive_IT(&huart4, &rx_byte, 1);
}
