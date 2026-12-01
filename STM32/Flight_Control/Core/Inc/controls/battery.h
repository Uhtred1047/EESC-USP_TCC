/*
 * battery.h
 *
 *  Created on: 17 de nov. de 2026
 *      Author: NHYZBRP
 *
 *  Leitura da bateria (ADC2), aviso de bateria baixa e compensação dos motores.
 */

#ifndef INC_CONTROLS_BATTERY_H_
#define INC_CONTROLS_BATTERY_H_

#include "main.h"

// Divisor resistivo da bateria ligado no pino VBAT (label do MX: PA6 = ADC2_IN3)
//   Bateria --- VBAT_R_TOP ---+--- VBAT_R_BOTTOM --- GND
//                             |
//                          VBAT_Pin
// ATENÇÃO: a tensão no pino nunca pode passar de VBAT_VDDA.
//   V_pino = V_bat * R_BOTTOM / (R_TOP + R_BOTTOM)
//   Com a calibração abaixo, o ADC satura (4095) em ~13,5 V: sobra margem para 3S cheia (12,6 V).
#define VBAT_R_TOP     10000.0f     // ohm, resistor entre a bateria e o pino VBAT
#define VBAT_R_BOTTOM  3300.0f      // ohm, resistor entre o pino VBAT e o GND
#define VBAT_VDDA      3.089f       // V, referência do ADC (VDD medido com o multímetro)

// Ajuste fino: tensão no multímetro / tensão mostrada pelo STM (12,45 V / 11,45 V)
#define VBAT_CAL       (12.45f / 11.45f)

// ADC (0..4095) -> centésimos de volt da bateria (1260 = 12,60 V)
#define BATTERY_SCALE  (VBAT_VDDA / 4095.0f * (VBAT_R_TOP + VBAT_R_BOTTOM) / VBAT_R_BOTTOM * 100.0f * VBAT_CAL)

extern float battery_voltage;

void battery_initialize();
void battery_tick();
float battery_compensation();
float read_battery();

#endif /* INC_CONTROLS_BATTERY_H_ */
