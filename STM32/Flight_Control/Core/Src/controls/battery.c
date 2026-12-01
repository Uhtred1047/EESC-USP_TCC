/*
 * battery.c
 *
 *  Created on: 17 de nov. de 2026
 *      Author: NHYZBRP
 */

#include "controls/battery.h"

extern ADC_HandleTypeDef hadc2;

float battery_voltage;                     // Centésimos de volt (1050 = 10,50 V)


///////////////////////////////////////////////////////////////////////////////
// Calibração interna do ADC da bateria
///////////////////////////////////////////////////////////////////////////////
void battery_initialize(){
	HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
}


///////////////////////////////////////////////////////////////////////////////
// Bateria com filtro passa-baixa + LED aceso se estiver baixa
///////////////////////////////////////////////////////////////////////////////
void battery_tick(){
	battery_voltage = battery_voltage * 0.92f + read_battery() * 0.08f;

	if(battery_voltage < 1000 && battery_voltage > 600)HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
}


///////////////////////////////////////////////////////////////////////////////
// Fator que multiplica os ESCs para compensar a queda de tensão
// (1.0 = sem compensação; só atua com a bateria conectada e abaixo de 12,40 V)
///////////////////////////////////////////////////////////////////////////////
float battery_compensation(){
	if(battery_voltage < 1240 && battery_voltage > 800)return 1 + (1240 - battery_voltage) / 3500.0f;
	return 1;
}


///////////////////////////////////////////////////////////////////////////////
// Lê o pino VBAT (ADC2_IN3) e devolve a tensão da bateria em centésimos de volt
// (1050 = 10,50 V). A escala vem do divisor definido no battery.h.
///////////////////////////////////////////////////////////////////////////////
float read_battery(){
	HAL_ADC_Start(&hadc2);
	if(HAL_ADC_PollForConversion(&hadc2, 1) != HAL_OK)return battery_voltage; // Falhou: mantém a última leitura
	return HAL_ADC_GetValue(&hadc2) * BATTERY_SCALE;
}
