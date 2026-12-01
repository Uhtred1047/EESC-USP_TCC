/*
 * test.h
 *
 *  Created on: 28 de jul. de 2026
 *      Author: gnava
 */

#ifndef INC_DRONE_H_
#define INC_DRONE_H_

#include "main.h"

#include "controls/uart.h"
#include "controls/imu.h"
#include "controls/esc.h"
#include "controls/receiver.h"
#include "controls/angle.h"
#include "controls/pid.h"
#include "controls/battery.h"

#define STM_WORK_INTERVAL 4         // ms -> 250 Hz

#define FAILSAFE_TIMEOUT 200        // ms sem quadro válido do ESP -> desliga os motores

#define THROTTLE_MAX 2000           // us: margem para o controle em potência máxima
#define ESC_IDLE_US  1000           // us: rotação mínima com os motores ligados e potência acima de THROTTLE_LOW

void drone_initialize();

void drone_tick();


#endif /* INC_DRONE_H_ */
