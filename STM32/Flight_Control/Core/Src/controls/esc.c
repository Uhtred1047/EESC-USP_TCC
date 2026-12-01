/*
 * esc.c
 *
 *  Created on: 17 de nov. de 2026
 *      Author: NHYZBRP
 */

#include "controls/esc.h"

extern TIM_HandleTypeDef htim1;

static uint16_t clamp_us(uint16_t us){
    if (us < ESC_MIN_US) return ESC_MIN_US;
    if (us > ESC_MAX_US) return ESC_MAX_US;
    return us;
}

void esc_initialize(void){
    esc_stop();                                       // 1000 us antes de ligar as saídas
        HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);     // também habilita as saídas do TIM1 (MOE)
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
}

void esc_write(uint16_t esc_1, uint16_t esc_2, uint16_t esc_3, uint16_t esc_4){
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, clamp_us(esc_1));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, clamp_us(esc_2));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, clamp_us(esc_3));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, clamp_us(esc_4));
}

void esc_stop(void){
    esc_write(ESC_MIN_US, ESC_MIN_US, ESC_MIN_US, ESC_MIN_US);
}
