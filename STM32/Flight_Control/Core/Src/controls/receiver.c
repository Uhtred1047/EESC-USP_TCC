/*
 * receiver.c
 *
 *  Created on: 17 de nov. de 2026
 *      Author: NHYZBRP
 */

#include "controls/receiver.h"
#include "controls/uart.h"

int receiver_input_channel_1, receiver_input_channel_2, receiver_input_channel_3, receiver_input_channel_4;


///////////////////////////////////////////////////////////////////////////////
// Lê os 4 canais
///////////////////////////////////////////////////////////////////////////////
void receiver_read(){
	receiver_input_channel_1 = convert_receiver_channel(1);             // roll
	receiver_input_channel_2 = convert_receiver_channel(2);             // pitch
	receiver_input_channel_3 = convert_receiver_channel(3);             // potência
	receiver_input_channel_4 = convert_receiver_channel(4);             // yaw
}


///////////////////////////////////////////////////////////////////////////////
// Converte o comando do celular (0..255) para o padrão 1000..1500..2000 us.
// function: 1 = roll, 2 = pitch, 3 = potência, 4 = yaw
///////////////////////////////////////////////////////////////////////////////
int convert_receiver_channel(uint8_t function){
	int actual = receiver_input[function];

	if(function == 3)return 1000 + (actual * 1000) / 255;              // Potência: 0 -> 1000, 255 -> 2000

	int value = 1500 + ((actual - 128) * 500) / 127;                    // 128 = centro -> 1500
	if(value < 1000)value = 1000;
	return value;
}
