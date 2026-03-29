#include "Cmd.h"
#include "GimbalControl.h"
#include "Control.h"

extern "C" 
{
#include "VOFA.h"
}

namespace Cmd
{
  // 定义接收缓冲区
  uint8_t yawRxBuffer[64] = {0};
  uint8_t pitchRxBuffer[64] = {0};
  uint8_t cameraRxBuffer[64] = {0};
  uint8_t gyroRxBuffer[64] = {0};
  uint8_t screenRxBuffer[64] = {0};



  GimbalControl::CommunicationFrame yawRxCmdFrame = {0}; // 定义全局控制帧
  GimbalControl::CommunicationFrame pitchRxCmdFrame = {0}; // 定义全局控制帧
  CameraFrameTypedef cameraRxCmdFrame = {0}; // 定义全局控制帧

  // 定义任务句柄
  TaskHandle_t CmdTaskHandle = NULL;
  TaskHandle_t CameraTaskHandle = NULL;
  TaskHandle_t GyroTaskHandle = NULL;



  void CmdTask(void *argument) 
  {

    EnableUartInterrupt();

    uint32_t ulNotificationValue;

    while (1) 
    {
      if (xTaskNotifyWait(0x00, ULONG_MAX, &ulNotificationValue, portMAX_DELAY) == pdTRUE)
      {
        uint32_t uartId = (ulNotificationValue >> 16) & 0xFFFF; // 提取UART ID
        uint16_t size = ulNotificationValue & 0xFFFF; // 提取数据大小

        switch (static_cast<UartId>(uartId)) 
        {
          case UartId::YAW:
            // 处理偏航数据
            ProcessYawCommand();
            ;
            break;
          case UartId::PITCH:
            // 处理俯仰数据
            ProcessPitchCommand();
            
            break;
          case UartId::SCREEN:
            // 处理屏幕数据
            ProcessScreenCommand();
            
            break;
          default:
            
            break;
        }
      }

    }
  }


  void Init() 
  {
    // 创建主命令处理任务
    xTaskCreate(Cmd::CmdTask, "CmdTask", 512, NULL, osPriorityAboveNormal, &CmdTaskHandle);
    if (CmdTaskHandle == NULL)
      return;

    // 创建摄像头专用任务
    xTaskCreate(Cmd::CameraTask, "CameraTask", 512, NULL, osPriorityHigh, &CameraTaskHandle);
    if (CameraTaskHandle == NULL)
      return;
    // 创建陀螺仪专用任务  
    xTaskCreate(Cmd::GyroTask, "GyroTask", 512, NULL, osPriorityHigh, &GyroTaskHandle);
    if (GyroTaskHandle == NULL)
      return;
  }

  // 摄像头专用任务
  void CameraTask(void *argument)
  {
    // 启用摄像头UART中断
    __HAL_UART_ENABLE_IT(Uart::CAMERA, UART_IT_IDLE);
    HAL_UARTEx_ReceiveToIdle_DMA(Uart::CAMERA, cameraRxBuffer, sizeof(cameraRxBuffer));
    __HAL_DMA_DISABLE_IT(DmaHandle::CAMERA_RX, DMA_IT_HT);

    uint32_t ulNotificationValue;

    while (1) 
    {
      if (xTaskNotifyWait(0x00, ULONG_MAX, &ulNotificationValue, portMAX_DELAY) == pdTRUE)
      {
        uint32_t uartId = (ulNotificationValue >> 16) & 0xFFFF;
        
        if (static_cast<UartId>(uartId) == UartId::CAMERA)
        {
          ProcessCameraCommand();
        }
      }
    }
  }

  // 陀螺仪专用任务
  void GyroTask(void *argument)
  {
    // 启用陀螺仪UART中断
    __HAL_UART_ENABLE_IT(Uart::GYRO, UART_IT_IDLE);
    HAL_UARTEx_ReceiveToIdle_DMA(Uart::GYRO, gyroRxBuffer, sizeof(gyroRxBuffer));
    __HAL_DMA_DISABLE_IT(DmaHandle::GYRO_RX, DMA_IT_HT);

    uint32_t ulNotificationValue;

    while (1) 
    {
      if (xTaskNotifyWait(0x00, ULONG_MAX, &ulNotificationValue, portMAX_DELAY) == pdTRUE)
      {
        // uint32_t uartId = (ulNotificationValue >> 16) & 0xFFFF;
        
        // if (static_cast<UartId>(uartId) == UartId::GYRO)
        // {
          ProcessGyroCommand();
        // }
      }
    }
  }

  void EnableUartInterrupt()
  {
    // 只初始化YAW和PITCH，摄像头和陀螺仪在各自任务中初始化
    __HAL_UART_ENABLE_IT(Uart::YAW, UART_IT_IDLE); // 启用空闲中断
    HAL_UARTEx_ReceiveToIdle_DMA(Uart::YAW, yawRxBuffer, sizeof(yawRxBuffer)); // 启动DMA空闲中断接收
    __HAL_DMA_DISABLE_IT(DmaHandle::YAW_RX, DMA_IT_HT); // 禁用DMA半传输中断

    __HAL_UART_ENABLE_IT(Uart::PITCH, UART_IT_IDLE); // 启用空闲中断
    HAL_UARTEx_ReceiveToIdle_DMA(Uart::PITCH, pitchRxBuffer, sizeof(pitchRxBuffer)); // 启动DMA空闲中断接收
    __HAL_DMA_DISABLE_IT(DmaHandle::PITCH_RX, DMA_IT_HT); // 禁用DMA半传输中断

    __HAL_UART_ENABLE_IT(Uart::SCREEN, UART_IT_IDLE); // 启用空闲中断
    HAL_UARTEx_ReceiveToIdle_DMA(Uart::SCREEN, screenRxBuffer, sizeof(screenRxBuffer)); // 启动DMA空闲中断接收
    __HAL_DMA_DISABLE_IT(DmaHandle::SCREEN_RX, DMA_IT_HT); // 禁用DMA半传输中断


  }


  void ProcessYawCommand()
  { 
    memcpy(&yawRxCmdFrame, yawRxBuffer, sizeof(GimbalControl::CommunicationFrame));

    if (yawRxCmdFrame.header == static_cast<uint8_t>(GimbalControl::FrameType::HEADER) &&
        yawRxCmdFrame.footer == static_cast<uint8_t>(GimbalControl::FrameType::FOOTER)) 
    {
      float receivedYaw;
      memcpy(&receivedYaw, yawRxCmdFrame.data, sizeof(float));
      GimbalControl::yawCurrentPosition = receivedYaw; // 更新当前偏航位置

      memset(yawRxBuffer, 0, sizeof(yawRxBuffer)); // 清空接收缓冲区
      memset(&yawRxCmdFrame, 0, sizeof(GimbalControl::CommunicationFrame)); // 清空接收帧
    }
  }

  void ProcessPitchCommand()
  {
    memcpy(&pitchRxCmdFrame, pitchRxBuffer, sizeof(GimbalControl::CommunicationFrame));

    if (pitchRxCmdFrame.header == static_cast<uint8_t>(GimbalControl::FrameType::HEADER) &&
        pitchRxCmdFrame.footer == static_cast<uint8_t>(GimbalControl::FrameType::FOOTER)) 
    {
      float receivedPitch;
      memcpy(&receivedPitch, pitchRxCmdFrame.data, sizeof(float));
      GimbalControl::pitchCurrentPosition = receivedPitch; // 更新当前俯仰位置

      memset(pitchRxBuffer, 0, sizeof(pitchRxBuffer)); // 清空接收缓冲区
      memset(&pitchRxCmdFrame, 0, sizeof(GimbalControl::CommunicationFrame)); // 清空接收帧
    }
  }

  void ProcessCameraCommand()
  {
    
    memcpy(&cameraRxCmdFrame, cameraRxBuffer, sizeof(CameraFrameTypedef));

    if (cameraRxCmdFrame.header == static_cast<uint8_t>(GimbalControl::FrameType::CAMERA_HEADER)) 
    {
      if (cameraRxCmdFrame.footer == 0x81 || cameraRxCmdFrame.footer == 0x82) 

      {
        int32_t xError = cameraRxCmdFrame.xError;
        int32_t yError = cameraRxCmdFrame.yError;
        Control::cameraXError = xError; // 更新全局变量
        Control::cameraYError = yError; // 更新全局变量
        Control::isCameraDataReady = true; // 设置摄像头数据就绪标志
      }

      
      

      memset(cameraRxBuffer, 0, sizeof(cameraRxBuffer)); // 清空接收缓冲区
      memset(&cameraRxCmdFrame, 0, sizeof(CameraFrameTypedef)); // 清空接收帧
    }


    HAL_UARTEx_ReceiveToIdle_DMA(Uart::CAMERA, cameraRxBuffer, sizeof(cameraRxBuffer));
    __HAL_DMA_DISABLE_IT(DmaHandle::CAMERA_RX, DMA_IT_HT);
  }

  void ProcessGyroCommand()
  {
    static float lastAngle = 0.0f; // 上一次的陀螺仪角度

    if (gyroRxBuffer[0] == 0x55) 
    {
   
     
    
      // Printf("Gyro data received\n");
  

      int16_t rawYaw = (gyroRxBuffer[7] << 8) | gyroRxBuffer[6];
      float yawAngle = static_cast<float>(rawYaw) / 32768.0f * _PI; // 转换为弧度制 (-π 到 +π)
      // Printf("1\n");

      // yawAngle = GyroGetYaw(yawAngle);

      // Control::gyroIncress = yawAngle - lastAngle; // 计算陀螺仪增量
      // lastAngle = yawAngle; // 更新上一次的角度
      Control::chassisYaw = GyroGetYaw(yawAngle);

      

      Delay(5);

    }
   
      HAL_UARTEx_ReceiveToIdle_DMA(Uart::GYRO, gyroRxBuffer, sizeof(gyroRxBuffer));
      __HAL_DMA_DISABLE_IT(DmaHandle::GYRO_RX, DMA_IT_HT);
    
  }

  float GyroGetYaw(float yaw)
  {
    static float preYaw = 0;
    static float fullRotationOffset = 0;
    float dyaw = yaw - preYaw;
    if (fabsf(dyaw) > _PI)
    {
      fullRotationOffset += (dyaw > 0) ? -2.0f * _PI : 2.0f * _PI; // 处理2π跳变
    }
    preYaw = yaw;
    return (fullRotationOffset + yaw);
  }
  void ProcessScreenCommand()
  {
    
    switch (screenRxBuffer[0])
    {
      case '1':
      {
        Control::scanDirection = 1; // 设置扫描方向为正向

        Control::SetSystemState(Control::SystemState::PATROL_SCANNING);
        uint8_t response[1] = {'4'};
        HAL_UART_Transmit_DMA(Cmd::Uart::CAMERA, response, sizeof(response));
        Delay(10); // 确保发送间隔，避免数据冲突
        
        break;

      }
      case '2':
      {
        Control::SetSystemState(Control::SystemState::TURNING_TRACKING);
        uint8_t response[1] = {'1'};
        HAL_UART_Transmit_DMA(Cmd::Uart::CAMERA, response, sizeof(response));
        break;
      }
      case '3':
      {
        Control::scanDirection = -1; // 设置扫描方向为反向

        Control::SetSystemState(Control::SystemState::PATROL_SCANNING);
        uint8_t response[1] = {'4'};
        HAL_UART_Transmit_DMA(Cmd::Uart::CAMERA, response, sizeof(response));
        Delay(10); // 确保发送间隔，避免数据冲突
        break;
      }
      case '4':
      {
        Control::SetSystemState(Control::SystemState::TRANSLATION_TRACKING);
        uint8_t response[1] = {'3'};
        HAL_UART_Transmit_DMA(Cmd::Uart::CAMERA, response, sizeof(response));
        break;
      }

      case '5':
      {
        Control::SetSystemState(Control::SystemState::TURNING_TRACKING);
        uint8_t response[1] = {'2'};
        HAL_UART_Transmit_DMA(Cmd::Uart::CAMERA, response, sizeof(response));
        break;
      }

    }

    HAL_UARTEx_ReceiveToIdle_DMA(Uart::SCREEN, screenRxBuffer, sizeof(screenRxBuffer));
    __HAL_DMA_DISABLE_IT(DmaHandle::SCREEN_RX, DMA_IT_HT);
  }
}

