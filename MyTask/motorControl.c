
#include "motorControl.h"
#include "FreeRTOS.h"
#include "task.h"

#include "can.h"
#include "vesc.h"
#include "RobStride2.h"
#include "s288.h"
#include "motorEx.h"
#include "can_admin.h"


VESC_t vesc={.hcan=&hcan1,.motor_id=0x01};
Motor2006Ex_t m2006={.hcan=&hcan1,.ID=0x201};
RobStride_t rs;

uint16_t SetSteeringEngineRAD270(float rad)
{
    const uint16_t base = 500;
    const float k = 1900 / (1.5f*3.14159265f);
    if (rad > 3.14159265f*1.5f)
        rad = 3.14159265f*1.5f;
    else if (rad < 0.0f)
        rad = 0.0f;
    return base + (uint16_t)(rad * k);
}


void can_rercv_callback(CAN_HandleTypeDef *hcan, CAN_RxHeaderTypeDef *pHeader, uint8_t *data,void* user_data)
{
	VESC_ReceiveHandler(&vesc,hcan,pHeader->StdId,data);
}

void m2006_recv_callback(CAN_HandleTypeDef *hcan, CAN_RxHeaderTypeDef *pHeader, uint8_t *data,void* user_data)
{
	Motor2006Recv(&m2006,hcan,pHeader->StdId,data);
}

float rs_torque=0.0f;
float exp_current=0.0f;
int16_t m2006_send_buf[4];

void MotorControl(void *param)
{
	CAN_Manager_Init(NULL,NULL,NULL,NULL);
	CAN_Add_Recv_Cb(CAN_RX_FIFO0,can_rercv_callback,NULL);	//增加接收回调
	CAN_Add_Recv_Cb(CAN_RX_FIFO0,m2006_recv_callback,NULL);	//增加接收回调
	vTaskDelay(3000);
	RobStrideInit(&rs,&hcan1,0x01,RobStride_01);
	
	RobStrideSetMode(&rs,RobStride_Torque);
	
	vTaskDelay(100);
	
	RobStrideEnable(&rs);
	vTaskDelay(100);
	TickType_t last_wake_time=xTaskGetTickCount();
	while (1)
	{
		
		// RobStride 电流控制
		RobStrideCurrentControl(&rs, rs_torque/RS01_KT);

		// M2006 电流控制
		m2006_send_buf[0]=(int16_t)exp_current;
		MotorSend(&hcan1,0x200,m2006_send_buf);

		
		vTaskDelayUntil(&last_wake_time,pdMS_TO_TICKS(2));
	}
}

/** @brief 独立处理 S288 串口通信，避免配置等待阻塞其他电机控制。 */
void S288_Task(void *argument)
{
    (void)argument;
    for (;;)
    {
        S288_Transmit();
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
