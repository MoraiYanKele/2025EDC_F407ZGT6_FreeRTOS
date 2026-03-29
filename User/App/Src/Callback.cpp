#include "Callback.h"
#include "Cmd.h"

extern "C" 
{
#include "VOFA.h"
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{

  if (huart == Cmd::Uart::YAW)
  {
    Printf("Yaw Error\n");
    HAL_UARTEx_ReceiveToIdle_DMA(huart, Cmd::yawRxBuffer, sizeof(Cmd::yawRxBuffer) * 2);
    __HAL_DMA_DISABLE_IT(Cmd::DmaHandle::YAW_RX, DMA_IT_HT);
  }
  else if (huart == Cmd::Uart::PITCH)
  {
    Printf("Pitch Error\n");
    HAL_UARTEx_ReceiveToIdle_DMA(huart, Cmd::pitchRxBuffer, sizeof(Cmd::pitchRxBuffer) * 2);
    __HAL_DMA_DISABLE_IT(Cmd::DmaHandle::PITCH_RX, DMA_IT_HT);
  }
  else if (huart == Cmd::Uart::CAMERA)
  {
    // 如果是摄像头UART，重启DMA接收
    Printf("Camera Error\n");
    HAL_UARTEx_ReceiveToIdle_DMA(huart, Cmd::cameraRxBuffer, sizeof(Cmd::cameraRxBuffer) * 2);
    __HAL_DMA_DISABLE_IT(Cmd::DmaHandle::CAMERA_RX, DMA_IT_HT);
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) 
{

  if (huart == VOFA_UART) 
  {
    TxCallBack_DoubleBufferUartDMA(&uartToVOFA);
  }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;

  if (huart == VOFA_UART) 
  {
    // 处理VOFA接收数据
    VOFA_RxCallBack();
    return;
  }

  // 检查数据长度，过滤无效中断
  if (Size == 0) {
    return; // 忽略空数据中断
  }

  uint32_t uartId = 0;

  if (huart == Cmd::Uart::YAW) 
  {
    
    uartId = static_cast<uint32_t>(Cmd::UartId::YAW);
  } 
  else if (huart == Cmd::Uart::PITCH) 
  {
    uartId = static_cast<uint32_t>(Cmd::UartId::PITCH);
  } 
  else if (huart == Cmd::Uart::CAMERA) 
  {
    uartId = static_cast<uint32_t>(Cmd::UartId::CAMERA); 
  }
  else if (huart == Cmd::Uart::SCREEN)
  {
    uartId = static_cast<uint32_t>(Cmd::UartId::SCREEN);
  }
  if (huart == Cmd::Uart::GYRO) 
  {
    uint32_t notificationValue = 1;
    xTaskNotifyFromISR(Cmd::GyroTaskHandle, notificationValue, eSetValueWithOverwrite, &xHigherPriorityTaskWoken);
  }
  
  if (uartId != 0) 
  {
    uint32_t notificationValue = (uartId << 16) | (Size & 0xFFFF);
    
    // 根据UART类型通知不同的任务
    TaskHandle_t targetTask = NULL;
    
    if (uartId == static_cast<uint32_t>(Cmd::UartId::CAMERA))
    {
      targetTask = Cmd::CameraTaskHandle;
    }
    else if (uartId == static_cast<uint32_t>(Cmd::UartId::GYRO))
    {
      targetTask = Cmd::GyroTaskHandle;
    }
    else
    {
      targetTask = Cmd::CmdTaskHandle; // YAW和PITCH仍在主任务中处理
    }
    
    if (targetTask != NULL)
    {
      xTaskNotifyFromISR(targetTask, notificationValue, eSetValueWithOverwrite, &xHigherPriorityTaskWoken);
    }
    
    // 如果有更高优先级任务被唤醒，进行任务切换
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
  }
}