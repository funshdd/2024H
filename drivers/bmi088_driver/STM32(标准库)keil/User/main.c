#include "stm32f10x.h"
#include "generic.h"
#include "Serial.h"
#include "Timer.h"
#include "BMI088.h"

/*示例(使用定时器的方法读取数据)
硬件接线:
USART  				TX A9   RX A10
bmi088(SPI)  		SCL A5    BMI088的SDI A7  BMI088的SDO A6  acc_CS A4 gyro_CS A3
bmi088(IIC)  		SCL A5    SDA A7  
*/

BMI088 bmi088_ins;
uint8_t bmi088_caling_flag = 1;//正在校准标志位

void TIM3_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM3, TIM_IT_Update) == SET) { // 定时器中断的方式
        TIM_ClearITPendingBit(TIM3, TIM_IT_Update);    // clear flag
		//如果正在校准
		if(bmi088_caling_flag){
			bmi088_caling_flag = BMI088_calibration(&bmi088_ins,256);//软件校准
		}else{
			BMI088_Get_Angle_Plus(&bmi088_ins);//(里面有加速度计门控,适合震动小的姿态检测，高频震动yaw可能会出问题)
		}
    }
}

////////////////////////串口显示数据//////////////////////////////
int main(void)
{
	Serial_Init(USART1,115200);
	BMI088_init(&bmi088_ins);
	
	//ID校验
	while(BMI088_get_acc_id() != 0x1E){
		Delay_ms(1000);
		printf("acc id error!!!\n");
	}

	while(BMI088_get_gyro_id() != 0x0F){
		Delay_ms(1000);
		printf("gyro id error!!!\n");
	}
	printf("bmi088 init done!,%s\n",BMI088_USE_SPI?"spi mode":"iic mode");
	Delay_ms(500);
	Timer_IT_Init_Hz(TIM3,200);//打开定时器中断（控制周期200Hz，应该大于等于bmi088的采样率）
	//目前代码打开了开机校准功能bmi088_caling_flag，所以初始化可能比较久，并且尽可能不要移动传感器
	while (1)
	{
		// printf("%d,%d,%d,%d,%d,%d\n", bmi088_ins.acc_x,bmi088_ins.acc_y,bmi088_ins.acc_z,bmi088_ins.gyro_x,bmi088_ins.gyro_y,bmi088_ins.gyro_z);//原始值
		if(!bmi088_caling_flag){
			printf("%.2f,%.2f,%.2f\n", bmi088_ins.pitch,bmi088_ins.roll,bmi088_ins.yaw);//显示欧拉角
			// printf("%.2f,%.2f,%.2f,%.2f\n",bmi088_ins.q0,bmi088_ins.q1,bmi088_ins.q2,bmi088_ins.q3);//显示四元数
		}else{
			printf("Calibrating!!!\n");//显示欧拉角
		}

		// printf("ACC:%x\n",BMI088_get_acc_id());
		// Delay_ms(1000);
		// printf("GYRO:%x\n",BMI088_get_gyro_id());
		// Delay_ms(1000);
	}
}
