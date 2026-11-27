#include "Sensor.h"
//°×1£¬ºÚ0

uint8_t Sensor_buf[5];
uint8_t State;

uint16_t Sensor_Getdata(void)
{
	uint16_t Sensor_state = 0x00;
	Sensor_buf[0] = HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_4);//R2
	Sensor_buf[1] = HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_5);//R1
	Sensor_buf[2] = HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_6);//M
	Sensor_buf[3] = HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_7);//L1
	Sensor_buf[4] = HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_0);//L2

	Sensor_state |= Sensor_buf[4] << 4;
	Sensor_state |= Sensor_buf[3] << 3;
	Sensor_state |= Sensor_buf[2] << 2;
	Sensor_state |= Sensor_buf[1] << 1;
	Sensor_state |= Sensor_buf[0] << 0;	
		
	return Sensor_state;
}

