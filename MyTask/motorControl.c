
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

/* Keil Watch：先填写参数，最后写 command。反馈看 s288_feedback，当前目标看 s288_target。 */
volatile struct {
    float speed;       // 输出端速度 (rad/s)
    float position;    // 输出端绝对位置 (rad)
    float torque;      // 输出端力矩 (N·m)
    float kp;
    float kd;
    int command;       // 0 无新指令，1 速度，2 位置，3 力矩，4 混合，-1 失能
    int result;        // 上次提交结果：1 已接受，-1 拒绝，0 初始或已请求失能
} s288_ctrl = { .kd = 0.5f };

/** @brief 处理一次 S288 控制请求。由 S288_Task 周期发送，故障后不重复使能。 */
static void S288Control(void)
{
    int command = s288_ctrl.command;
    uint8_t accepted;
    if (command == 0) return;

    switch (command)
    {
    case 1:
        accepted = S288_SpeedControl(s288_ctrl.speed, s288_ctrl.kd);
        break;
    case 2:
        accepted = S288_PositionControl(s288_ctrl.position, s288_ctrl.kp, s288_ctrl.kd);
        break;
    case 3:
        accepted = S288_TorqueControl(s288_ctrl.torque);
        break;
    case 4:
        accepted = S288_MotionControl(s288_ctrl.torque, s288_ctrl.speed,
                                      s288_ctrl.position, s288_ctrl.kp, s288_ctrl.kd);
        break;
    default:
        S288_Disable();
        s288_ctrl.result = (command == -1) ? 0 : -1;
        s288_ctrl.command = 0;
        return;
    }
    s288_ctrl.result = accepted ? 1 : -1;
    s288_ctrl.command = 0;  // 仅清除请求，已提交的目标继续生效
}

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

		// S288 速度、位置、力矩或混合控制
		S288Control();
		
		vTaskDelayUntil(&last_wake_time,pdMS_TO_TICKS(2));
	}
}
