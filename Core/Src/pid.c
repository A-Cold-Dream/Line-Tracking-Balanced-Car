#include "pid.h"
#include "encoder.h"
#include "inv_mpu.h"
#include "inv_mpu_dmp_motion_driver.h"
#include "mpu6050.h"
#include "motor.h"
#include "Sensor.h"
#include <math.h>

//注意，小车的电池电量会影响到PID参数的调节，如果参数用不了，请充满电后再试

//传感器数据变量
int Encoder_Left,Encoder_Right;
float pitch,roll,yaw;
short gyrox,gyroy,gyroz;
short aacx,aacy,aacz;

// 添加循迹参数定义
float Track_Kp = 53.0;   // 循迹比例系数
float Track_Kd = 2.35;   // 循迹微分系数
#define RAMP_UP_TIME 100  // 100*10ms=1秒加速时间
#define DEAD_ZONE 4
static uint8_t ramp_counter = 0;
uint16_t last_mode;
extern uint8_t Operation_Mode; // 0:平衡模式 1:循迹模式

//闭环控制中间变量
int Vertical_out,Velocity_out,Turn_out,Target_Speed,Target_turn,MOTO1,MOTO2;
float Med_Angle=2.0;//平衡时角度值偏移量（机械中值）//1
//参数
float Vertical_Kp=135,Vertical_Kd=0.99;			//直立环 数量级（Kp：0~1000、Kd：0~10）//140，1.5    ；135，1.15，降低kd
float Velocity_Kp=0.54,Velocity_Ki=0.0020;		//速度环 数量级（Kp：0~1）//0.52，0.001
float Turn_Kp=10,Turn_Kd=0.6;											//转向环

uint8_t stop;

extern TIM_HandleTypeDef htim2,htim4;
extern float distance;
extern uint8_t Fore,Back,Left,Right,Oder_Stop;
#define SPEED_Y 20//俯仰(前后)最大设定速度  30

#define SPEED_STATE 15  // 循迹基础速度

#define SPEED_Z 130//偏航(左右)最大设定速度 

static inline int int_abs(int value)
{
    return value < 0 ? -value : value;
}


//直立环PD控制器
//输入：期望角度、真实角度、角速度
int Vertical(float Med,float Angle,float gyro_Y)
{
	int temp;
	float Angle_Med;
	Angle_Med = Angle-Med;
	
	if(fabs(Angle_Med) < 0.3) Angle_Med = 0;
	temp=Vertical_Kp*Angle_Med+Vertical_Kd*gyro_Y;
	
	return temp;
}

//速度环PI控制器
//输入：期望速度、左编码器、右编码器
int Velocity(int Target,int encoder_L,int encoder_R)
{
	static int Err_LowOut_last,Encoder_S;
	static float a=0.7;
	int Err,Err_LowOut,temp;
//	Velocity_Ki=Velocity_Kp/200;
	//1、计算偏差值
	Err=(encoder_L+encoder_R)-Target;
	//2、低通滤波
	Err_LowOut=(1-a)*Err+a*Err_LowOut_last;
	Err_LowOut_last=Err_LowOut;
	//3、积分
	Encoder_S+=Err_LowOut;
	//4、积分限幅(-20000~20000)
	Encoder_S=Encoder_S>20000?20000:(Encoder_S<(-20000)?(-20000):Encoder_S);
	if(Oder_Stop == 1)Encoder_S=0,Oder_Stop = 0;
	//5、速度环计算
	temp=Velocity_Kp*Err_LowOut+Velocity_Ki*Encoder_S;
	
	if(Oder_Stop == 1 || Operation_Mode != last_mode) {
    Encoder_S = 0; // 模式切换时重置积分器
    last_mode = Operation_Mode;
    Oder_Stop = 0;
}
	
	return temp;
}


//转向环PD控制器
//输入：角速度、角度值

int Turn(float gyro_Z,int Target_turn)
{
	int temp;
	temp=Turn_Kp*Target_turn+Turn_Kd*gyro_Z;
	return temp;
}

void Control(void)	//每隔10ms调用一次
{
	int PWM_out;
	//1、读取编码器和陀螺仪的数据，以及灰度传感器的数据,1白0黑
	Encoder_Left=Read_Speed(&htim2);
	Encoder_Right=-Read_Speed(&htim4);
	mpu_dmp_get_data(&pitch,&roll,&yaw);
	MPU_Get_Gyroscope(&gyrox,&gyroy,&gyroz);
	MPU_Get_Accelerometer(&aacx,&aacy,&aacz);
					
	if(Operation_Mode == TRACK_MODE) 
	{
        // 获取传感器数据 (0:黑线 1:白区)
        uint16_t sensor_state = Sensor_Getdata();
        
        // 解析传感器状态 (L2, L1, M, R1, R2)
        uint8_t L2 = (sensor_state >> 4) & 0x01;
        uint8_t L1 = (sensor_state >> 3) & 0x01;
        uint8_t M  = (sensor_state >> 2) & 0x01;
        uint8_t R1 = (sensor_state >> 1) & 0x01;
        uint8_t R2 = (sensor_state >> 0) & 0x01;
        
        // 加权计算误差 (黑线=0, 白区=1)
        static int last_error = 0;
        int error = (L2*4 + L1*2) - (R1*2 + R2*4); // [-8,8]
        
        // PID计算转向量
        Target_turn = Track_Kp * error + Track_Kd * (error - last_error);
        last_error = error;

		if(int_abs(error) <= DEAD_ZONE) {
			error = 0;
		}
        
        // 设置恒定前进速度
        if(ramp_counter < RAMP_UP_TIME) 
		{
			ramp_counter++;
			Target_Speed = (SPEED_STATE * ramp_counter) / RAMP_UP_TIME; 
		} 
		else 
		{
			Target_Speed = SPEED_STATE;
		}
		
//		if(L1&M)
//		{
//			Target_Speed = SPEED_STATE;
//		}
//		if(R1&M)
//		{
//			Target_Speed = SPEED_STATE;
//		}
//        // 十字路口检测 (全黑线)
//        if(!(L2 || L1 || M || R1 || R2)) {
//            Target_Speed = SPEED_STATE * 1.2; // 小幅加速通过
//        }
    } 
    else {
		ramp_counter = 0; // 退出循迹模式时重置加速计数器
        // 原有蓝牙遥控逻辑
        if((Fore==0)&&(Back==0)) Target_Speed=0;
        if(Fore==1) {
            if(distance<50) Target_Speed--;
            else Target_Speed++;
        }
        if(Back==1) Target_Speed--;
        
        /*左右*/
        if((Left==0)&&(Right==0)) Target_turn=0;
        if(Left==1) Target_turn -= 30;
        if(Right==1) Target_turn += 30;
    }
    
    Target_Speed = Target_Speed>SPEED_Y?SPEED_Y:(Target_Speed<-SPEED_Y?(-SPEED_Y):Target_Speed);
    Target_turn = Target_turn>SPEED_Z?SPEED_Z:(Target_turn<-SPEED_Z?(-SPEED_Z):Target_turn);
	
	//2、将数据传入PID控制器，计算输出结果，即左右电机转速值
	Velocity_out=Velocity(Target_Speed,Encoder_Left,Encoder_Right);
	Vertical_out=Vertical(Velocity_out+Med_Angle,roll,gyrox);
	Turn_out=Turn(gyroz,Target_turn);
	PWM_out=Vertical_out;
	MOTO1=PWM_out-Turn_out;
	MOTO2=PWM_out+Turn_out;
	Limit(&MOTO1,&MOTO2);
	Load(MOTO1,MOTO2);
//	Load(0,0);
}
