#ifndef __BMI088_H
#define __BMI088_H
#include "stm32f10x.h"

/*
bilibili 小努班 UID:437280309
@time时间: 2026.10.25
@version版本:V1.2
@Encoding :UTF-8
@attention : 
1.注意杜邦线别用劣质的
2.如果打开INT要确保连接一定要好，否则BMI088_Get_Angle_Plus会突然失控(这也是使用其的弊端)
3.注意如果ADD接了VCC，陀螺仪iic地址是0x69,接GND为0x68，加速度计同理
4.CS是acc_cs,CS2是gyro_cs
@update:

if you can't display Chinese correctly,please check your encoding mode(please set encoding mode to UTF-8)
*/

#define BMI088_ACC_I2C_ADDR 0x19//加速度计iic地址
#define BMI088_GYRO_I2C_ADDR 0x69//陀螺仪iic地址
#define BMI088_USE_SPI 1//是否使用SPI(如果你从SPI切换为IIC之后，记得给模块断电再上电,并且引脚配置为开漏模式)

typedef struct
{
	//原始数据
    int16_t acc_x;      // X轴加速度原始数据
    int16_t acc_y;      // Y轴加速度原始数据
    int16_t acc_z;      // Z轴加速度原始数据
    int16_t gyro_x;     // X轴陀螺仪原始数据
    int16_t gyro_y;     // Y轴陀螺仪原始数据
    int16_t gyro_z;     // Z轴陀螺仪原始数据
    int16_t rawTemp;   // 温度传感器原始数据

    int16_t gyro_zero_x;     // X轴陀螺仪零漂
    int16_t gyro_zero_y;     
    int16_t gyro_zero_z;  

    //欧拉角描述法
    float yaw;       // 偏航角
    float roll;      // 翻滚角
    float pitch;     // 俯仰角
    float temp;      //实际温度值
    //四元素描述法
    float q0;
    float q1;
    float q2;
    float q3;
		
		//机体坐标系三轴速度 (m/s)
    float vel_x;
    float vel_y;
    float vel_z;
}BMI088;

//////////////////常用函数////////////////////
int8_t BMI088_init(BMI088* _this);
void BMI088_Get_Angle_Plus(BMI088* _this);

///////////////以下为不常用函数////////////////////
uint8_t BMI088_calibration(BMI088* _this,uint16_t sample_count);//陀螺仪校准
void BMI088_Get_raw_data(BMI088* _this);//获取原始数据
void BMI088_Scan_Add(void);//扫描地址
void bmi088_suspend(void);//挂起
uint8_t BMI088_get_acc_id(void);
uint8_t BMI088_get_gyro_id(void);

#endif
