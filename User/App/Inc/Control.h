#ifndef __CONTROL_H__
#define __CONTROL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "Pid.h" // 包含PID控制器头文件

#ifdef __cplusplus
}
#endif


#ifdef __cplusplus

#include "CommonInc.h"

namespace Control
{

  enum class SystemState 
  {
    PREPARATION_MODE,         // 准备模式 - 系统初始化，云台归位
    WAITING_MODE,             // 等待模式 - 等待用户指令
    PATROL_SCANNING,          // 巡逻扫描模式 - 自动扫描寻找目标
    FIXED_POINT_TRACKING,     // 固定点跟随 - 跟踪固定目标点
    TRANSLATION_TRACKING,     // 平移时跟随 - 小车直线运动时的目标跟踪
    TURNING_TRACKING,         // 转弯时跟随 - 小车转弯时的目标跟踪
    EMERGENCY_STOP            // 紧急停止
  };

  extern TaskHandle_t ControlTaskHandle;
  extern int32_t cameraXError;  // X轴误差
  extern int32_t cameraYError;  // Y轴误差
  extern float chassisYaw;      // 底盘偏航角
  extern SystemState currentState; // 当前系统状态
  extern float ax; // 陀螺仪X轴加速度
  extern int8_t scanDirection;
  extern float gyroIncress;
  extern PIDControllerTypedef yawPidController;
  extern PIDControllerTypedef pitchPidController;

  extern float yawOutputPos;
  extern float pitchOutputPos;
  extern float chassisYawStartAngle; // 底盘初始偏航角
  extern bool isCameraDataReady;

  void Init();
  void ControlTask(void *argument);
  void StateMachineTask(void *argument);
  void SetSystemState(SystemState newState); // 设置系统状态
  void PreparationProcess();
  void WaitingProcess();
  void PatrolScanningProcess(); // 巡逻扫描处理
  void FixedPointTrackingProcess(); // 固定点跟随处理
  void TranslationTrackingProcess(); // 平移跟随处理
  SystemState GetSystemState(); // 获取当前系统状态

  void TurnTrackingProcess(); // 转弯跟随处理
  void CalculateVelocityCompensation(float currentErrorYaw);
  float GetVelocityCompensationYaw(float predictionTime = 0.05f); // 获取速度补偿角度

}



#endif

#endif