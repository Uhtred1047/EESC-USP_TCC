/*
 * imu.c
 *
 *  Created on: 16 de nov. de 2026
 *      Author: NHYZBRP
 */

#include "controls/imu.h"
#include "drone.h"

extern SPI_HandleTypeDef hspi3;

uint8_t id = 0;

int cal_int = 0;
float gyro_axis[4], acc_axis[4], gyro_axis_cal[4];   // índices 1..3 = X, Y, Z
float gyro_roll, gyro_pitch, gyro_yaw;
float acc_x, acc_y, acc_z;
float acc_cal_x, acc_cal_y, acc_cal_z;      // Média do acelerômetro durante a calibração

void imu_initialize(){
	HAL_GPIO_WritePin(CS1_GPIO_Port, CS1_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(CS2_GPIO_Port, CS2_Pin, GPIO_PIN_SET);
	HAL_Delay(100);

	id = readReg(0x0F, 0);

	writeReg(0x10, 0x7C, 0);    // CTRL1_XL: acelerômetro 833 Hz, +-8 g      
	writeReg(0x11, 0x74, 0);    // CTRL2_G:  giroscópio 833 Hz, +-500 dps   
	writeReg(0x12, 0x44, 0);    // CTRL3_C:  BDU + auto-incremento
	// Filtro LPF1 do giroscópio (Tabela 53 do datasheet, coluna 833 Hz): FTYPE 101 = 49 Hz.
	// vibração dos motores entra no PID (o loop só lê a 250 Hz).
	writeReg(0x13, 0x02, 0);    // CTRL4_C:  LPF1_SEL_G = 1 (liga o LPF1 do giroscópio)
	writeReg(0x15, 0x05, 0);    // CTRL6_C:  FTYPE = 101 -> 49 Hz com ODR de 833 Hz

	// Confere se a IMU aceitou a configuração
	if (readReg(0x11, 0) != 0x74 || readReg(0x15, 0) != 0x05){
		HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);   // acende o LED de aviso
		while(1){}                                                 // trava; os ESCs continuam em 1000 us
	}
}

// Calibração do giroscópio: 2000 leituras com o drone parado.
// Aproveita as mesmas leituras para a média do acelerômetro (nível, ver angle_calibrate()).
void imu_calibrate(){
	for (cal_int = 0; cal_int < 2000 ; cal_int ++){
		if(cal_int % 15 == 0)HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);   // Pisca o LED durante a calibração
		imu_tick();                                                     // Lê o giroscópio
		gyro_axis_cal[1] += gyro_axis[1];
		gyro_axis_cal[2] += gyro_axis[2];
		gyro_axis_cal[3] += gyro_axis[3];
		acc_cal_x += acc_x;
		acc_cal_y += acc_y;
		acc_cal_z += acc_z;
		HAL_Delay(3);                                                   // ~4 ms entre leituras
	}
	gyro_axis_cal[1] /= 2000;                                           // Média = offset de cada eixo
	gyro_axis_cal[2] /= 2000;
	gyro_axis_cal[3] /= 2000;
	acc_cal_x /= 2000;
	acc_cal_y /= 2000;
	acc_cal_z /= 2000;
}

void imu_tick(){
	gyro_axis[1] = (int16_t)(readReg(0x23, 0) << 8 | readReg(0x22, 0));
	gyro_axis[2] = (int16_t)(readReg(0x25, 0) << 8 | readReg(0x24, 0));
	gyro_axis[3] = (int16_t)(readReg(0x27, 0) << 8 | readReg(0x26, 0));
	acc_axis[1]  = (int16_t)(readReg(0x29, 0) << 8 | readReg(0x28, 0));
	acc_axis[2]  = (int16_t)(readReg(0x2B, 0) << 8 | readReg(0x2A, 0));
	acc_axis[3]  = (int16_t)(readReg(0x2D, 0) << 8 | readReg(0x2C, 0));

	if(cal_int == 2000){
		gyro_axis[1] -= gyro_axis_cal[1];                          // Só compensa depois da calibração
		gyro_axis[2] -= gyro_axis_cal[2];
		gyro_axis[3] -= gyro_axis_cal[3];
	}

	gyro_roll = gyro_axis[ROLL_AXIS & 0b00000011];                 // Escolhe o eixo do sensor usado como roll
	if(ROLL_AXIS & 0b10000000)gyro_roll *= -1;                     // Inverte se o bit 7 estiver ligado
	gyro_pitch = gyro_axis[PITCH_AXIS & 0b00000011];
	if(PITCH_AXIS & 0b10000000)gyro_pitch *= -1;
	gyro_yaw = gyro_axis[YAW_AXIS & 0b00000011];
	if(YAW_AXIS & 0b10000000)gyro_yaw *= -1;

	acc_x = acc_axis[PITCH_AXIS & 0b00000011];                     // acc_x usa o eixo de pitch
	if(PITCH_AXIS & 0b10000000)acc_x *= -1;
	acc_y = acc_axis[ROLL_AXIS & 0b00000011];                      // e acc_y usa o eixo de roll
	if(ROLL_AXIS & 0b10000000)acc_y *= -1;
	acc_z = acc_axis[YAW_AXIS & 0b00000011];
	if(YAW_AXIS & 0b10000000)acc_z *= -1;
}

uint8_t readReg(uint8_t reg, uint8_t CS){
	uint8_t tx = (uint8_t)(reg | 0x80);
	uint8_t rx = 0;
	CS ? HAL_GPIO_WritePin(CS2_GPIO_Port, CS2_Pin, GPIO_PIN_RESET) : HAL_GPIO_WritePin(CS1_GPIO_Port, CS1_Pin, GPIO_PIN_RESET);
	HAL_SPI_Transmit(&hspi3, &tx, 1, HAL_MAX_DELAY);
	HAL_SPI_Receive(&hspi3, &rx, 1, HAL_MAX_DELAY);
	CS ? HAL_GPIO_WritePin(CS2_GPIO_Port, CS2_Pin, GPIO_PIN_SET) : HAL_GPIO_WritePin(CS1_GPIO_Port, CS1_Pin, GPIO_PIN_SET);
	return rx;
}

void writeReg(uint8_t reg, uint8_t value, uint8_t CS){
	uint8_t tx[2] = {(uint8_t)(reg & 0x7F), value};
	CS ? HAL_GPIO_WritePin(CS2_GPIO_Port, CS2_Pin, GPIO_PIN_RESET) : HAL_GPIO_WritePin(CS1_GPIO_Port, CS1_Pin, GPIO_PIN_RESET);
	HAL_SPI_Transmit(&hspi3, tx, 2, HAL_MAX_DELAY);
	CS ? HAL_GPIO_WritePin(CS2_GPIO_Port, CS2_Pin, GPIO_PIN_SET) : HAL_GPIO_WritePin(CS1_GPIO_Port, CS1_Pin, GPIO_PIN_SET);
}
