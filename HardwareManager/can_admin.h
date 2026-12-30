#ifndef __CAN_ADMIN_H__
#define __CAN_ADMIN_H__


#include "mylist.h"
#include "stm32f4xx_hal.h"


typedef void(*CAN_Recv_Cb)(CAN_HandleTypeDef *hcan, CAN_RxHeaderTypeDef *pHeader, uint8_t *data,void* user_data);
typedef void(*CAN_Send_Cb)(uint32_t success,void* user_data);
typedef void(*CAN_ERROR_Cb)(CAN_HandleTypeDef *hcan,void* user_data);


typedef struct{
    CAN_Recv_Cb recv_cb;
    void* user_data;
}CAN_RecvCmd_t;

typedef struct{
    CAN_TxHeaderTypeDef head;
    uint8_t data[8];
    CAN_Send_Cb send_cb;
    void *user_data;
}CAN_SendCmd_t;


/**
 * @brief 注册CAN接收回调
 * @param recv_fifo CAN接收邮箱
 * @param recv_cb   接收回调函数
 * @param user_data 用户数据
 * @return 回调函数ID
 */
uint32_t CAN_Add_Recv_Cb(uint32_t recv_fifo,CAN_Recv_Cb recv_cb,void* user_data);

/**
 * @brief 删除回调函数
 * @param recv_fifo CAN接收邮箱
 * @param id 回调函数ID
 */
uint32_t CAN_Remove_Recv_Cb(uint32_t recv_fifo,uint32_t id);

/**
 * @brief 异步发送CAN包
 * @param hcan CAN外设句柄
 * @param pHeader CAN消息头
 * @param data  要发送的数据
 * @param finished_cb   本次消息发送完成后要调用的回调函数
 * @param user_data     回调函数参数
 */
HAL_StatusTypeDef CAN_SendPack(CAN_HandleTypeDef *hcan, CAN_TxHeaderTypeDef *pHeader, uint8_t *data,CAN_Send_Cb finished_cb,void *user_data);

/**
 * @brief 初始化CAN外设及管理器
 */
uint32_t CAN_Manager_Init(CAN_ERROR_Cb can1_error_cb,void* user_data1,CAN_ERROR_Cb can2_error_cb,void* user_data2);

#endif
