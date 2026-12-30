#include "can_admin.h"
#include "CANDrive.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

static MyList_t *kFifo0RecvList;
static MyList_t *kFifo1RecvList;
static QueueHandle_t kCan1SendRqeQueue;
static QueueHandle_t kCan2SendRqeQueue;
static SemaphoreHandle_t kCan1_send_semphr;
static SemaphoreHandle_t kCan2_send_semphr;
static TaskHandle_t can1_task_handle;
static TaskHandle_t can2_task_handle;
static CAN_ERROR_Cb kCan1_error_cb;
static void* kCan1_error_cb_user_data;
static CAN_ERROR_Cb kCan2_error_cb;
static void* kCan2_error_cb_user_data;

static CAN_SendCmd_t can1_mailbox_cmds[3];
static CAN_SendCmd_t can2_mailbox_cmds[3];


static void CAN_ManagerTask(void* param)
{
    CAN_SendCmd_t cmd;
    uint32_t id=(uint32_t)param;
    QueueHandle_t canSendQueue=id==0?kCan1SendRqeQueue:kCan2SendRqeQueue;
    QueueHandle_t can_send_semphr=id==0?kCan1_send_semphr:kCan2_send_semphr;
    uint32_t last_mail_box=0;
    while(1)
    {
        xQueueReceive(canSendQueue,&cmd,portMAX_DELAY);
        HAL_CAN_AddTxMessage(&hcan1,&cmd.head,cmd.data,&last_mail_box);
        if(last_mail_box&CAN_TX_MAILBOX0)
            can1_mailbox_cmds[0]=cmd;
        else if(last_mail_box&CAN_TX_MAILBOX1)
            can1_mailbox_cmds[1]=cmd;
        else if(last_mail_box&CAN_TX_MAILBOX2)
            can1_mailbox_cmds[2]=cmd;
        if(xSemaphoreTake(can_send_semphr, 2)!=pdPASS)     //获取计数信号量直到有发送邮箱可用再去接收下一个要发送的数据
        {
            xSemaphoreGive(can_send_semphr);
            xSemaphoreGive(can_send_semphr);
            xSemaphoreGive(can_send_semphr);
        }
    }
}

uint32_t CAN_Manager_Init(CAN_ERROR_Cb can1_error_cb,void* user_data1,CAN_ERROR_Cb can2_error_cb,void* user_data2)
{
    kCan1_error_cb=can1_error_cb;
    kCan1_error_cb_user_data=user_data1;
    kCan2_error_cb=can2_error_cb;
    kCan2_error_cb_user_data=user_data2;
    kFifo0RecvList=ListCreate(sizeof(CAN_RecvCmd_t));
    kFifo1RecvList=ListCreate(sizeof(CAN_RecvCmd_t));
    kCan1SendRqeQueue=xQueueCreate(8,sizeof(CAN_SendCmd_t));
    kCan2SendRqeQueue=xQueueCreate(8,sizeof(CAN_SendCmd_t));
    kCan1_send_semphr = xQueueCreateCountingSemaphore(3,3);
    kCan2_send_semphr = xQueueCreateCountingSemaphore(3,3);
    xTaskCreate(CAN_ManagerTask,"can_manager1",128,(void*)0,6,&can1_task_handle);
    xTaskCreate(CAN_ManagerTask,"can_manager2",128,(void*)1,6,&can2_task_handle);
    CanFilter_Init(&hcan1);
	CanFilter_Init(&hcan2);
    HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO0_MSG_PENDING|CAN_IT_TX_MAILBOX_EMPTY|CAN_IT_ERROR_WARNING|CAN_IT_ERROR_PASSIVE|CAN_IT_BUSOFF|CAN_IT_LAST_ERROR_CODE|CAN_IT_ERROR);
	HAL_CAN_ActivateNotification(&hcan2,CAN_IT_RX_FIFO1_MSG_PENDING|CAN_IT_TX_MAILBOX_EMPTY|CAN_IT_ERROR_WARNING|CAN_IT_ERROR_PASSIVE|CAN_IT_BUSOFF|CAN_IT_LAST_ERROR_CODE|CAN_IT_ERROR);
    HAL_CAN_Start(&hcan1);
	HAL_CAN_Start(&hcan2);
    return 0;
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef head;
    uint8_t buffer[8];
    HAL_CAN_GetRxMessage(hcan,CAN_RX_FIFO0, &head, buffer);
    ListIterator_t it;
    InitListIterator(&it,kFifo0RecvList);
    ResetListIterator(&it);

    CAN_RecvCmd_t *recv;
    
    while((recv=IteraterGet(&it))!=NULL)    //执行一遍注册列表中所有的接收回调
    {
        recv->recv_cb(hcan,&head,buffer,recv->user_data);
        IteraterNext(&it);
    }
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef head;
    uint8_t buffer[8];
    HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO1, &head, buffer);
    ListIterator_t it;
    InitListIterator(&it,kFifo1RecvList);
    ResetListIterator(&it);

    CAN_RecvCmd_t *recv;
    
    while((recv=IteraterGet(&it))!=NULL)    //执行一遍注册列表中所有的接收回调
    {
        recv->recv_cb(hcan,&head,buffer,recv->user_data);
        IteraterNext(&it);
    }
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan)
{
    BaseType_t pxHigherPriorityTaskWoken=pdFAIL;
    if(hcan->Instance==CAN1)
    {
        if(can1_mailbox_cmds[0].send_cb)
            can1_mailbox_cmds[0].send_cb(1,can1_mailbox_cmds[0].user_data);
        xSemaphoreGiveFromISR(kCan1_send_semphr,&pxHigherPriorityTaskWoken);
    }
    else
    {
        if(can2_mailbox_cmds[0].send_cb)
            can2_mailbox_cmds[0].send_cb(1,can2_mailbox_cmds[0].user_data);
        xSemaphoreGiveFromISR(kCan2_send_semphr,&pxHigherPriorityTaskWoken);
    }
    portYIELD_FROM_ISR(pxHigherPriorityTaskWoken);
}

void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan)
{
    BaseType_t pxHigherPriorityTaskWoken=pdFAIL;
    if(hcan->Instance==CAN1)
    {
        if(can1_mailbox_cmds[1].send_cb)
            can1_mailbox_cmds[1].send_cb(1,can1_mailbox_cmds[1].user_data);
        xSemaphoreGiveFromISR(kCan1_send_semphr,&pxHigherPriorityTaskWoken);
    }
    else
    {
        if(can2_mailbox_cmds[1].send_cb)
            can2_mailbox_cmds[1].send_cb(1,can2_mailbox_cmds[1].user_data);
        xSemaphoreGiveFromISR(kCan2_send_semphr,&pxHigherPriorityTaskWoken);
    }
    portYIELD_FROM_ISR(pxHigherPriorityTaskWoken);
}

void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan)
{
    BaseType_t pxHigherPriorityTaskWoken=pdFAIL;
    if(hcan->Instance==CAN1)
    {
        if(can1_mailbox_cmds[2].send_cb)
            can1_mailbox_cmds[2].send_cb(1,can1_mailbox_cmds[2].user_data);
        xSemaphoreGiveFromISR(kCan1_send_semphr,&pxHigherPriorityTaskWoken);
    }
    else
    {
        if(can2_mailbox_cmds[2].send_cb)
            can2_mailbox_cmds[2].send_cb(1,can2_mailbox_cmds[2].user_data);
        xSemaphoreGiveFromISR(kCan2_send_semphr,&pxHigherPriorityTaskWoken);
    }
    portYIELD_FROM_ISR(pxHigherPriorityTaskWoken);
}

void HAL_CAN_TxMailbox0AbortCallback(CAN_HandleTypeDef *hcan)
{
    BaseType_t pxHigherPriorityTaskWoken=pdFAIL;
    if(hcan->Instance==CAN1)
    {
        if(can1_mailbox_cmds[0].send_cb)
            can1_mailbox_cmds[0].send_cb(0,can1_mailbox_cmds[0].user_data);
        xSemaphoreGiveFromISR(kCan1_send_semphr,&pxHigherPriorityTaskWoken);
    }
    else
    {
        if(can2_mailbox_cmds[0].send_cb)
            can2_mailbox_cmds[0].send_cb(0,can2_mailbox_cmds[0].user_data);
        xSemaphoreGiveFromISR(kCan2_send_semphr,&pxHigherPriorityTaskWoken);
    }
    portYIELD_FROM_ISR(pxHigherPriorityTaskWoken);
}

void HAL_CAN_TxMailbox1AbortCallback(CAN_HandleTypeDef *hcan)
{
    BaseType_t pxHigherPriorityTaskWoken=pdFAIL;
    if(hcan->Instance==CAN1)
    {
        if(can1_mailbox_cmds[1].send_cb)
            can1_mailbox_cmds[1].send_cb(0,can1_mailbox_cmds[1].user_data);
        xSemaphoreGiveFromISR(kCan1_send_semphr,&pxHigherPriorityTaskWoken);
    }
    else
    {
        if(can2_mailbox_cmds[1].send_cb)
            can2_mailbox_cmds[1].send_cb(0,can2_mailbox_cmds[1].user_data);
        xSemaphoreGiveFromISR(kCan2_send_semphr,&pxHigherPriorityTaskWoken);
    }
    portYIELD_FROM_ISR(pxHigherPriorityTaskWoken);
}

void HAL_CAN_TxMailbox2AbortCallback(CAN_HandleTypeDef *hcan)
{
    BaseType_t pxHigherPriorityTaskWoken=pdFAIL;
    if(hcan->Instance==CAN1)
    {
        if(can1_mailbox_cmds[2].send_cb)
            can1_mailbox_cmds[2].send_cb(0,can1_mailbox_cmds[2].user_data);
        xSemaphoreGiveFromISR(kCan1_send_semphr,&pxHigherPriorityTaskWoken);
    }
    else
    {
        if(can2_mailbox_cmds[2].send_cb)
            can2_mailbox_cmds[2].send_cb(0,can2_mailbox_cmds[2].user_data);
        xSemaphoreGiveFromISR(kCan2_send_semphr,&pxHigherPriorityTaskWoken);
    }
    portYIELD_FROM_ISR(pxHigherPriorityTaskWoken);
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    BaseType_t pxHigherPriorityTaskWoken=pdFAIL;
    if(hcan->Instance==CAN1)
    {
				if(kCan1_error_cb)
					kCan1_error_cb(hcan,kCan1_error_cb_user_data);
        if((hcan->ErrorCode&HAL_CAN_ERROR_TX_ALST0)||(hcan->ErrorCode&HAL_CAN_ERROR_TX_TERR0))
        {
            xSemaphoreGiveFromISR(kCan1_send_semphr,&pxHigherPriorityTaskWoken);
            portYIELD_FROM_ISR(pxHigherPriorityTaskWoken);
        }
        if((hcan->ErrorCode&HAL_CAN_ERROR_TX_ALST1)||(hcan->ErrorCode&HAL_CAN_ERROR_TX_TERR1))
        {
            xSemaphoreGiveFromISR(kCan1_send_semphr,&pxHigherPriorityTaskWoken);
            portYIELD_FROM_ISR(pxHigherPriorityTaskWoken);
        }
        if((hcan->ErrorCode&HAL_CAN_ERROR_TX_ALST2)||(hcan->ErrorCode&HAL_CAN_ERROR_TX_TERR2))
        {
            xSemaphoreGiveFromISR(kCan1_send_semphr,&pxHigherPriorityTaskWoken);
            portYIELD_FROM_ISR(pxHigherPriorityTaskWoken);
        }
        // 清除CAN1错误状态
        HAL_CAN_ResetError(hcan);
    }
    else
    {
				if(kCan2_error_cb)
					kCan2_error_cb(hcan,kCan2_error_cb_user_data);
        if((hcan->ErrorCode&HAL_CAN_ERROR_TX_ALST0)||(hcan->ErrorCode&HAL_CAN_ERROR_TX_TERR0))
        {
            xSemaphoreGiveFromISR(kCan2_send_semphr,&pxHigherPriorityTaskWoken);
            portYIELD_FROM_ISR(pxHigherPriorityTaskWoken);
        }
        if((hcan->ErrorCode&HAL_CAN_ERROR_TX_ALST1)||(hcan->ErrorCode&HAL_CAN_ERROR_TX_TERR1))
        {
            xSemaphoreGiveFromISR(kCan2_send_semphr,&pxHigherPriorityTaskWoken);
            portYIELD_FROM_ISR(pxHigherPriorityTaskWoken);
        }
        if((hcan->ErrorCode&HAL_CAN_ERROR_TX_ALST2)||(hcan->ErrorCode&HAL_CAN_ERROR_TX_TERR2))
        {
            xSemaphoreGiveFromISR(kCan2_send_semphr,&pxHigherPriorityTaskWoken);
            portYIELD_FROM_ISR(pxHigherPriorityTaskWoken);
        }
        // 清除CAN2错误状态
        HAL_CAN_ResetError(hcan);
    }
}


uint32_t CAN_Add_Recv_Cb(uint32_t recv_fifo,CAN_Recv_Cb recv_cb,void* user_data)
{
    if(recv_fifo==CAN_RX_FIFO0)
        return ListAddElement(kFifo0RecvList,&(CAN_RecvCmd_t){.recv_cb=recv_cb,.user_data=user_data});
    else
        return ListAddElement(kFifo1RecvList,&(CAN_RecvCmd_t){.recv_cb=recv_cb,.user_data=user_data});
}

uint32_t CAN_Remove_Recv_Cb(uint32_t recv_fifo,uint32_t id)
{
    return ListDeleteElement(recv_fifo==CAN_RX_FIFO0?kFifo0RecvList:kFifo1RecvList, id);
}

HAL_StatusTypeDef CAN_SendPack(CAN_HandleTypeDef *hcan, CAN_TxHeaderTypeDef *pHeader, uint8_t *data,CAN_Send_Cb finished_cb,void *user_data)
{
    CAN_SendCmd_t cmd;
    memcpy(&cmd.head,pHeader,sizeof(CAN_TxHeaderTypeDef));
    memcpy(cmd.data,data,pHeader->DLC);
    cmd.send_cb=finished_cb;
    cmd.user_data=user_data;
    
    xQueueSend(hcan->Instance==CAN1?kCan1SendRqeQueue:kCan2SendRqeQueue,&cmd,0);
    return HAL_OK;
}
