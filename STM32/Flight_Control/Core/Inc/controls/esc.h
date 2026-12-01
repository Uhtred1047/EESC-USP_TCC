/*
 * esc.h
 *
 *  Created on: 17 de nov. de 2026
 *      Author: NHYZBRP
 */

#ifndef INC_CONTROLS_ESC_H_
#define INC_CONTROLS_ESC_H_

#include "main.h"

#define ESC_MIN_US 1000
#define ESC_MAX_US 1800

void esc_initialize(void);
void esc_write(uint16_t esc_1, uint16_t esc_2, uint16_t esc_3, uint16_t esc_4);
void esc_stop(void);

#endif
