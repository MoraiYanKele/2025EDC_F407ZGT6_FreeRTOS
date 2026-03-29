#ifndef __CMD_H__
#define __CMD_H__

#ifdef __cplusplus
extern "C" {
#endif





#ifdef __cplusplus
}
#endif


#ifdef __cplusplus

#include "CommonInc.h"


namespace Cmd
{
  // 外部声明缓冲区数组


  enum class UartId : uint32_t
  {
    YAW = 1,
    PITCH = 2,
    CAMERA = 3,
    GYRO = 4,
    SCREEN = 5
  };

  struct Uart
  {
    static constexpr auto YAW = &huart6;
    static constexpr auto PITCH = &huart2;
    static constexpr auto CAMERA = &huart5;
    static constexpr auto GYRO = &huart3;
    static constexpr auto SCREEN = &huart4;
  };

  struct DmaHandle
  {
    static constexpr auto YAW_TX = &hdma_usart6_tx;
    static constexpr auto PITCH_TX = &hdma_usart3_tx;
    static constexpr auto CAMERA_TX = &hdma_uart5_tx;
    static constexpr auto GYRO_TX = &hdma_usart3_tx;
    static constexpr auto SCREEN_TX = &hdma_uart4_tx;

    static constexpr auto YAW_RX = &hdma_usart6_rx;
    static constexpr auto PITCH_RX = &hdma_usart2_rx;
    static constexpr auto CAMERA_RX = &hdma_uart5_rx;
    static constexpr auto GYRO_RX = &hdma_usart3_rx;
    static constexpr auto SCREEN_RX = &hdma_uart4_rx;
  };

  typedef struct [[gnu::packed]]
  {
    uint8_t header;         // 帧头 0xCC
    int32_t xError;         // X轴误差
    int32_t yError;         // Y轴误差
    uint8_t footer;         // 帧尾 0x77
  } CameraFrameTypedef;

  extern uint8_t yawRxBuffer[64];
  extern uint8_t pitchRxBuffer[64];
  extern uint8_t cameraRxBuffer[64];


  extern TaskHandle_t CmdTaskHandle;
  extern TaskHandle_t CameraTaskHandle;
  extern TaskHandle_t GyroTaskHandle;

  void Init();
  void CmdTask(void *argument);
  void CameraTask(void *argument);
  void GyroTask(void *argument);
  void EnableUartInterrupt();

  void ProcessYawCommand();
  void ProcessPitchCommand();
  void ProcessCameraCommand();
  void ProcessGyroCommand();
  void ProcessScreenCommand();
  float GyroGetYaw(float yaw);
}




#endif // __cplusplus


#endif // __CMD_H__