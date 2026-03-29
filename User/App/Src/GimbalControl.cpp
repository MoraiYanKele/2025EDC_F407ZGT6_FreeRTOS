#include "GimbalControl.h"
#include "Cmd.h"

#include <stddef.h>  // 为了使用 offsetof

extern "C" 
{
  #include "VOFA.h"
}

namespace GimbalControl
{
  


QueueHandle_t gimbalQueueHandle = NULL;

float yawOffset = 0.0f;
float pitchOffset = 0.0f;

float yawStartPosition = 1.25f;
float pitchStartPosition = 1.35f;

float yawCurrentPosition = 0.0f;
float pitchCurrentPosition = 0.0f;

TaskHandle_t ControlTaskHandle = NULL;



void SetControlCommand(const GimbalControlFrame& frame) 
{
  if (gimbalQueueHandle == NULL) 
  {
    return; // 队列未初始化
  }

  // 将控制帧发送到队列
  BaseType_t status = xQueueSend(gimbalQueueHandle, &frame, portMAX_DELAY);
  if (status != pdPASS) 
  {
    // 处理发送失败的情况
    // 可以记录错误或采取其他措施
  }
}

void Init() 
{
  gimbalQueueHandle = xQueueCreate(10, sizeof(GimbalControlFrame));
  if (gimbalQueueHandle == NULL)
    return;

  xTaskCreate(GimbalControl::GimbalControlTask, "GimbalControl", 256, NULL, osPriorityNormal, &ControlTaskHandle);
  if (ControlTaskHandle == NULL)
    return;
}

void GimbalControlTask(void *argument) 
{
  GimbalControlFrame frame;

  SetPosCase({CtrlType::SET_POS, yawStartPosition, pitchStartPosition});
  while (1)
  {
    BaseType_t status = xQueueReceive(gimbalQueueHandle, &frame, portMAX_DELAY);

    if (status == pdPASS) 
    {
      switch (frame.type) 
      {
        case CtrlType::SET_POS:
          GimbalControl::SetPosCase(frame);
          break;
        case CtrlType::SET_YAW_OFFSET:
          GimbalControl::SetYawOffsetCase(frame);
          break;
        case CtrlType::SET_PITCH_OFFSET:
          GimbalControl::SetPitchOffsetCase(frame);
          break;
        default:
          // 处理未知类型
          break;
      }
    }
  }
}




void SetPosCase(const GimbalControlFrame& frame) 
{

  
  // 使用零初始化，确保所有字节都是0


  // 调试：打印结构体的原始字节内容
  

  static CommunicationFrame cmdFramePitch = {0}; // 重要：零初始化

  static CommunicationFrame cmdFrameYaw = {0}; // 重要：零初始化

  cmdFramePitch.header = static_cast<uint8_t>(GimbalControl::FrameType::HEADER);
  cmdFramePitch.cmd = static_cast<uint8_t>(GimbalControl::CmdType::SET_POSITION);
  cmdFramePitch.dataLength = sizeof(float);
  memcpy(cmdFramePitch.data, &frame.valuePitch, sizeof(float));
  cmdFramePitch.footer = static_cast<uint8_t>(GimbalControl::FrameType::FOOTER);


  cmdFrameYaw.header = static_cast<uint8_t>(GimbalControl::FrameType::HEADER);
  cmdFrameYaw.cmd = static_cast<uint8_t>(GimbalControl::CmdType::SET_POSITION);
  cmdFrameYaw.dataLength = sizeof(float);
  memcpy(cmdFrameYaw.data, &frame.valueYaw, sizeof(float));
  cmdFrameYaw.footer = static_cast<uint8_t>(GimbalControl::FrameType::FOOTER);

  SendCmdFrame(cmdFramePitch, Cmd::Uart::PITCH);
  Delay(10); // 确保发送间隔，避免数据冲突
  SendCmdFrame(cmdFrameYaw, Cmd::Uart::YAW);
}

void SetYawOffsetCase(const GimbalControlFrame& frame) 
{
  yawOffset = frame.valueYaw;
}

void SetPitchOffsetCase(const GimbalControlFrame& frame) 
{
  pitchOffset = frame.valuePitch;
}

void SendCmdFrame(const CommunicationFrame& frame, UART_HandleTypeDef* sendUART) 
{
  if (sendUART == NULL) 
  {
    return;
  }

  HAL_UART_Transmit_DMA(sendUART, reinterpret_cast<const uint8_t*>(&frame), sizeof(frame));
  
}

}