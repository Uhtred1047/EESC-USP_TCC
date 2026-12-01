/*
 * receiver.h
 *
 *  Created on: 17 de nov. de 2026
 *      Author: NHYZBRP
 *
 *  Converte os comandos do ESP (receiver_input[], 0..255) para o padrão
 *  1000..1500..2000 us (receiver_input_channel_1..4).
 */

#ifndef INC_CONTROLS_RECEIVER_H_
#define INC_CONTROLS_RECEIVER_H_

#include "main.h"

#define THROTTLE_LOW 1050           // us: abaixo disso a potência é considerada "no mínimo"

extern int receiver_input_channel_1, receiver_input_channel_2, receiver_input_channel_3, receiver_input_channel_4;

void receiver_read();
int convert_receiver_channel(uint8_t function);

#endif /* INC_CONTROLS_RECEIVER_H_ */
