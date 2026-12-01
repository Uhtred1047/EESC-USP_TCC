/*
 * test.c
 *
 *  Created on: 28 de jul. de 2026
 *      Author: gnava
 *
 *  Controlador de voo
 *  drone_initialize() = inicialização   |   drone_tick() = loop principal
 *
 *  Partes do loop em controls/:
 *    receiver.c -> comandos do ESP em 1000..2000 us
 *    angle.c    -> entrada do PID, ângulo e auto-level
 *    pid.c      -> setpoints e PID
 *    battery.c  -> leitura e compensação da bateria
 */

#include <drone.h>

extern MCU_Data_t package_transmit;

static uint32_t tick_start = 0;

int esc_1, esc_2, esc_3, esc_4;
int throttle;
int start;

void arming_update();
void motor_mix();


///////////////////////////////////////////////////////////////////////////////
// Setup
///////////////////////////////////////////////////////////////////////////////
void drone_initialize(){
	esc_initialize();                                                   // ESCs recebem 1000 us desde já (TIM1)

	HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);            // Acende o LED de aviso

	imu_initialize();                                                   // Configura a IMU; trava se ela não responder

	battery_initialize();                                               // Calibração interna do ADC da bateria

	for (cal_int = 0; cal_int < 1250 ; cal_int ++){                     // Espera 5 s antes de continuar
		HAL_Delay(3);                                                   // ~4 ms (os ESCs já recebem 1000 us pelo TIM1)
	}

	imu_calibrate();                                                    // 2000 leituras com o drone parado
	angle_calibrate();                                                  // Nível do acelerômetro (drone ligado nivelado)

	uart_enable();                                                      // Começa a receber os comandos do ESP

	// Espera o ESP mandar comandos com o botão DESLIGADO e a potência baixa
	start = 0;
	while(HAL_GetTick() - receiver_last_frame > FAILSAFE_TIMEOUT || receiver_on == 1 || receiver_input_channel_3 > THROTTLE_LOW){
		receiver_input_channel_3 = convert_receiver_channel(3);
		start ++;
		HAL_Delay(3);
		if(start == 125){                                               // A cada 125 voltas (~500 ms)
			HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);                 // pisca o LED
			start = 0;
		}
	}
	start = 0;

	battery_voltage = read_battery();                                   // Tensão da bateria em centésimos de volt

	HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);          // Tudo pronto: apaga o LED
}


///////////////////////////////////////////////////////////////////////////////
// Loop principal (a cada 4 ms)
///////////////////////////////////////////////////////////////////////////////
void drone_tick(){
	tick_start = HAL_GetTick();

	imu_tick();                                                         // Lê a IMU
	receiver_read();                                                    // Canais 1..4 em 1000..2000 us
	angle_update();                                                     // Entrada do PID, ângulo e level_adjust
	arming_update();                                                    // start 0 -> 1 -> 2 e failsafe
	if(receiver_pid_reset){                                             // Botão ZERAR PID do celular
		receiver_pid_reset = 0;
		pid_reset();
	}
	pid_setpoint_update();                                              // Stick + auto-level -> graus/s
	calculate_pid();
	battery_tick();                                                     // Filtro + LED de bateria baixa
	motor_mix();                                                        // esc_1..4 com compensação e limites

	esc_write(esc_1, esc_2, esc_3, esc_4);                              // TIM1 manda no próximo período de 4 ms

	// LED aceso se o loop passar de 4 ms (as contas dependem desse tempo)
	if(HAL_GetTick() - tick_start >= STM_WORK_INTERVAL)HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);

	uart_tick();

	package_transmit.Life_Signal++;

	while(HAL_GetTick() - tick_start < STM_WORK_INTERVAL){}
}


///////////////////////////////////////////////////////////////////////////////
// Ligar / desligar os motores (variável start)
///////////////////////////////////////////////////////////////////////////////
void arming_update(){
	// Passo 1: botão DESLIGADO e potência baixa
	if(receiver_on == 0 && receiver_input_channel_3 < THROTTLE_LOW)start = 1;
	// Passo 2: botão LIGAR com a potência ainda baixa
	if(start == 1 && receiver_on == 1 && receiver_input_channel_3 < THROTTLE_LOW){
		start = 2;
		angle_reset();                                                  // Começa o ângulo pelo acelerômetro
		pid_reset();                                                    // Partida sem solavanco
	}
	// Desligar os motores: botão DESLIGAR (com qualquer potência)
	if(start == 2 && receiver_on == 0)start = 0;
	// Failsafe: sem quadro válido do ESP -> desliga; para religar é preciso DESLIGAR e LIGAR de novo
	if(HAL_GetTick() - receiver_last_frame > FAILSAFE_TIMEOUT)start = 0;
}


///////////////////////////////////////////////////////////////////////////////
// Mixer: potência + saídas do PID -> pulso de cada ESC (us)
///////////////////////////////////////////////////////////////////////////////
void motor_mix(){
	throttle = receiver_input_channel_3;

	if (start == 2 && throttle < THROTTLE_LOW){                         // Armado com o stick no mínimo: motores parados
		pid_reset();                                                    // Não acumula I parado no chão
		esc_1 = ESC_MIN_US;
		esc_2 = ESC_MIN_US;
		esc_3 = ESC_MIN_US;
		esc_4 = ESC_MIN_US;
	}

	else if (start == 2){                                               // Motores ligados
		if (throttle > THROTTLE_MAX) throttle = THROTTLE_MAX;
		esc_1 = throttle - pid_output_pitch + pid_output_roll - pid_output_yaw; // frente-direita (CCW)
		esc_2 = throttle + pid_output_pitch + pid_output_roll + pid_output_yaw; // trás-direita   (CW)
		esc_3 = throttle + pid_output_pitch - pid_output_roll - pid_output_yaw; // trás-esquerda  (CCW)
		esc_4 = throttle - pid_output_pitch - pid_output_roll + pid_output_yaw; // frente-esquerda (CW)

		float compensation = battery_compensation();                    // Compensa a queda de tensão
		esc_1 *= compensation;
		esc_2 *= compensation;
		esc_3 *= compensation;
		esc_4 *= compensation;

		if (esc_1 < ESC_IDLE_US) esc_1 = ESC_IDLE_US;                   // Mantém os motores girando
		if (esc_2 < ESC_IDLE_US) esc_2 = ESC_IDLE_US;
		if (esc_3 < ESC_IDLE_US) esc_3 = ESC_IDLE_US;
		if (esc_4 < ESC_IDLE_US) esc_4 = ESC_IDLE_US;

		if(esc_1 > ESC_MAX_US)esc_1 = ESC_MAX_US;                       // Limita em 2000 us
		if(esc_2 > ESC_MAX_US)esc_2 = ESC_MAX_US;
		if(esc_3 > ESC_MAX_US)esc_3 = ESC_MAX_US;
		if(esc_4 > ESC_MAX_US)esc_4 = ESC_MAX_US;
	}

	else{
		esc_1 = ESC_MIN_US;                                             // Motores desligados: 1000 us
		esc_2 = ESC_MIN_US;
		esc_3 = ESC_MIN_US;
		esc_4 = ESC_MIN_US;
	}
}
