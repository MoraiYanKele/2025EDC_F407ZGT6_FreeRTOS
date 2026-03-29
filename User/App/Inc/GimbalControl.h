#ifndef __GIMBAL_CONTROL_H__
#define __GIMBAL_CONTROL_H__

#include "CommonInc.h" // 包含必要的头文件

#ifdef __cplusplus
extern "C" {
#endif

extern TaskHandle_t ControlTaskHandle;


#ifdef __cplusplus
}
#endif




namespace GimbalControl
{

  enum class CtrlType : uint8_t
  {
    SET_POS = 0x01,
    SET_YAW_OFFSET = 0x02,
    SET_PITCH_OFFSET = 0x03,
  };

  enum class FrameType : uint8_t
  {
    HEADER = 0xAA,
    FOOTER = 0x55,
    RESPONSE_HEADER = 0xBB,
    RESPONSE_FOOTER = 0x66,
    CAMERA_HEADER = 0xCC,
    CAMERA_HIT_FOOTER = 0x88,
    CAMERA_LOST_FOOTER = 0x99
  };

  enum class CmdType : uint8_t
  {
    SET_POSITION = 0x01,
    GET_TARGET_POSITION = 0x20,
    GET_CURRENT_POSITION = 0x21
  };

  typedef struct [[gnu::packed]]
  {
    uint8_t header;    // 直接使用 uint8_t 确保占用1字节
    uint8_t cmd;       // 直接使用 uint8_t 确保占用1字节
    uint8_t dataLength;
    uint8_t data[4];
    uint8_t footer;    // 直接使用 uint8_t 确保占用1字节
  } CommunicationFrame;

  typedef struct [[gnu::packed]]
  {
    CtrlType type; // 控制类型
    float valueYaw; // 控制值
    float valuePitch; // 控制值
  } GimbalControlFrame;

  extern float yawCurrentPosition;
  extern float pitchCurrentPosition;

  extern float yawOffset; // 偏航偏移
  extern float pitchOffset; // 俯仰偏移

  extern float yawStartPosition; // 偏航起始位置
  extern float pitchStartPosition; // 俯仰起始位置

  void SetControlCommand(const GimbalControlFrame& frame);
  void Init();
  void GimbalControlTask(void *argument);



  void SetPosCase(const GimbalControlFrame& frame);
  void SetYawOffsetCase(const GimbalControlFrame& frame);
  void SetPitchOffsetCase(const GimbalControlFrame& frame);
  void SendCmdFrame(const CommunicationFrame& frame, UART_HandleTypeDef* sendUART);

};







#endif