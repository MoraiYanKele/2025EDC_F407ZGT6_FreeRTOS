#include "Control.h"
#include "GimbalControl.h"
#include "Cmd.h"
#include "LowPassFilter.h"
extern "C" 
{
#include "VOFA.h"
#include "pid.h"
}

namespace Control
{
  TaskHandle_t ControlTaskHandle = NULL;
  TaskHandle_t StateMachineTaskHandle = NULL;

  // 系统状态
  SystemState currentState = SystemState::PREPARATION_MODE;

  PIDControllerTypedef yawPidController;
  PIDControllerTypedef pitchPidController;

  // PID控制器的累积输出（积分项）
  float yawOutputPos = 0.0f;
  float pitchOutputPos = 0.0f;

  // 传感器数据
  int32_t cameraXError = 0;  // 摄像头X轴误差
  int32_t cameraYError = 0;  // 摄像头Y轴误差
  float chassisYaw = 0.0f;   // 当前底盘偏航角
  
  // 初始参考值
  float chassisYawStartAngle = 0.0f; // 底盘初始偏航角

  float lastCameraErrorYaw = 0.0f;      // 上一帧的yaw误差
  float lastCameraErrorPitch = 0.0f;    // 上一帧的pitch误差
  uint32_t lastFrameTime = 0;           // 上一帧的时间戳
  float targetVelocityYaw = 0.0f;       // 计算出的目标yaw方向速度
  float targetVelocityPitch = 0.0f;     // 计算出的目标pitch方向速度

  float velocityCompensationGain = 0.75f;  // 速度补偿增益
  float velocityFilterAlpha = 0.3f;       // 速度滤波系数

  float gyroIncress = 0.0f;
  float ax = 0.0f; // 陀螺仪X轴加速度

  bool isCameraDataReady = false;

  int8_t scanDirection = 1;

  LPS axFilter(100.0f, 1.0f); // 创建低通滤波器实例，采样率100Hz，截止频率5Hz

  void Init()
  {
    // xTaskCreate(ControlTask, "ControlTask", 256, NULL, osPriorityAboveNormal, &ControlTaskHandle);
    // if (ControlTaskHandle == NULL)
    // {
    //   return;
    // }

    xTaskCreate(StateMachineTask, "StateMachineTask", 512, NULL, osPriorityNormal, &StateMachineTaskHandle);
    if (StateMachineTaskHandle == NULL)
    {
      return;
    }
  }

  void ControlTask(void *argument)
  {
    // PID参数：适当调整以获得更好的响应


    


    // while (1)
    // {
    //   // 1. 获取传感器数据
    //   float cameraErrorYaw = static_cast<float>(cameraXError) / 1000.0f;
    //   float cameraErrorPitch = static_cast<float>(cameraYError) / 1000.0f;
    //   cameraXError = 0; // 重置误差
    //   cameraYError = 0; // 重置误差
      
    //   // 2. 计算陀螺仪补偿（底盘运动补偿
    //   float gyroCompensationYaw = Control::chassisYaw - chassisYawStartAngle;
      
    //   // 3. PID控制器计算（基于视觉误差的反馈控制）
    //   float pidOutputYaw = PIDCompute(&yawPidController, cameraErrorYaw, 0.0f);
    //   float pidOutputPitch = PIDCompute(&pitchPidController, cameraErrorPitch, 0.0f);
      
    //   // 4. 积分输出位置（累积的控制量）
    //   yawOutputPos += pidOutputYaw;
    //   pitchOutputPos += pidOutputPitch;
      
    //   // 5. 计算最终云台目标位置
    //   // 云台目标 = 初始位置 + PID累积输出 - 陀螺仪补偿
    //   float targetYaw = GimbalControl::yawStartPosition + yawOutputPos - gyroCompensationYaw + GimbalControl::yawOffset - currentAx * 1.5f;
    //   float targetPitch = GimbalControl::pitchStartPosition - pitchOutputPos;
      
    //   VOFA_SendJustFloat(1, currentAx * 1.5f);
    //   Delay(1);
    //   GimbalControl::SetControlCommand({GimbalControl::CtrlType::SET_POS, targetYaw, targetPitch});
  
    //   Delay(10);
    // }
  }

  void StateMachineTask(void *argument)
  {
  
    while (1)
    {
      switch (currentState)
      {
        case SystemState::PREPARATION_MODE:
          // PreparationProcess();
          break;

        case SystemState::WAITING_MODE:
          WaitingProcess();
          break;
          
        case SystemState::PATROL_SCANNING:
          PatrolScanningProcess();
          break;
          
        case SystemState::FIXED_POINT_TRACKING:
          FixedPointTrackingProcess();

          // 使用当前的PID控制逻辑即可
          break;
          
        case SystemState::TRANSLATION_TRACKING:
          // 平移时跟随：小车直线运动时的目标跟踪
          TranslationTrackingProcess();
          // 主要使用视觉反馈，陀螺仪补偿较小
          break;
          
        case SystemState::TURNING_TRACKING:
          // 转弯时跟随：小车转弯时的目标跟踪
          TurnTrackingProcess();
          // 重点使用陀螺仪补偿，增强跟踪性能
          break;
          
        case SystemState::EMERGENCY_STOP:
          // 紧急停止
          Printf("State: EMERGENCY_STOP\n");
          // 停止所有运动
          break;
          
        default:
          currentState = SystemState::PREPARATION_MODE;
          break;
      }
    }
  }
  void PreparationProcess()
  {
    GimbalControl::SetControlCommand({GimbalControl::CtrlType::SET_POS, GimbalControl::yawStartPosition, GimbalControl::pitchStartPosition});

    Delay(1000); // 等待系统稳定
    currentState = SystemState::WAITING_MODE; // 切换到等待模式
  }

  void WaitingProcess()
  {
    Delay(100); // 等待状态机循环周期
  }

  void PatrolScanningProcess()
  {
    static float scanAngle = 0.0f;
    
    static constexpr float increaseAngle = 0.03f; // 每次扫描增量


    if (fabs(scanAngle) <= 6.28)
    {
      scanAngle += scanDirection * increaseAngle; // 每次扫描0.02弧度
    }
    else 
    {
      scanAngle += 0.0f; // 重置扫描角度
    }  
   
    Delay(1);
    GimbalControl::SetYawOffsetCase({GimbalControl::CtrlType::SET_YAW_OFFSET, scanAngle, 0.0f});
    GimbalControl::SetControlCommand({GimbalControl::CtrlType::SET_POS, GimbalControl::yawStartPosition + GimbalControl::yawOffset, GimbalControl::pitchStartPosition});

    
    
    if (isCameraDataReady)
    {
      currentState = SystemState::FIXED_POINT_TRACKING;
    }

    Delay(15);
  }

  void FixedPointTrackingProcess()
  {
    static bool isFirstRun = true;
    if (isFirstRun)
    {
      PID_Init(&yawPidController, 0.15f, 0.0f, 0.002f, PID_DEFAULT_SAMPLE_TIME, 100.0f, 50.0f, 0.0f, PID_MODE_POSITION);
      PID_Init(&pitchPidController, 0.15, 0.00f, 0.02f, PID_DEFAULT_SAMPLE_TIME, 100.0f, 50.0f, 0.0f, PID_MODE_POSITION);
      chassisYawStartAngle = Control::chassisYaw;

        
      isFirstRun = false;
    }

    float cameraErrorYaw = static_cast<float>(cameraXError) / 1000.0f;
    float cameraErrorPitch = static_cast<float>(cameraYError) / 1000.0f;
    cameraXError = 0; // 重置误差
    cameraYError = 0; // 重置误差

    
    // 3. PID控制器计算（基于视觉误差的反馈控制）
    float pidOutputYaw = PIDCompute(&yawPidController, cameraErrorYaw, 0.0f);
    float pidOutputPitch = PIDCompute(&pitchPidController, cameraErrorPitch, 0.0f);
    
    // 4. 积分输出位置（累积的控制量）
    yawOutputPos += pidOutputYaw;
    pitchOutputPos += pidOutputPitch;
    
    float targetYaw = GimbalControl::yawStartPosition + yawOutputPos + GimbalControl::yawOffset;
    float targetPitch = GimbalControl::pitchStartPosition - pitchOutputPos;
    
    
    
    GimbalControl::SetControlCommand({GimbalControl::CtrlType::SET_POS, targetYaw, targetPitch});

    Delay(20);
  }

  void TranslationTrackingProcess()
  {
    static bool isFirstRun = true;
    static bool ifFirstSetPid = true;
    static float xishu = 1.0f;

    if (isFirstRun)
    {

      PID_Init(&yawPidController, 0.1f, 0.0f, 0.00f, PID_DEFAULT_SAMPLE_TIME, 100.0f, 50.0f, 0.0f, PID_MODE_POSITION);
      PID_Init(&pitchPidController, 0.1f, 0.00f, 0.0f, PID_DEFAULT_SAMPLE_TIME, 100.0f, 50.0f, 0.0f, PID_MODE_POSITION);
      // PID_SetDerivativeFilterFactor(&yawPidController, 0.75f); // 设置微分滤波系数


      isFirstRun = false;
    }


    

    float cameraErrorYaw = static_cast<float>(cameraXError) / 1000.0f;
    float cameraErrorPitch = static_cast<float>(cameraYError) / 1000.0f;


    cameraXError = 0; // 重置误差
    cameraYError = 0; // 重置误差

    
    // if (fabs(cameraErrorYaw) <= 0.01 && fabs(cameraErrorPitch) <= 0.01 && cameraErrorPitch != 0.0f && cameraErrorYaw != 0)
    // {
    //   if (ifFirstSetPid)
    //   { 
    //     Printf("in\n");


    //     ifFirstSetPid = false;
    //   }
    // }
    
    // // 2. 计算陀螺仪补偿（底盘运动补偿）
    // float gyroCompensationYaw = Control::chassisYaw - chassisYawStartAngle;


    // Printf("%f\n", gyroCompensationYaw);
    // if (gyroCompensationYaw > 0.75f)
    // {
    //     xishu = 1.5f;
        
    //     ifFirstSetPid = false;
    // }
    // else
    // {
    //   ifFirstSetPid = true;
    //   xishu = 1.5f;
    // }

    
    // 3. PID控制器计算（基于视觉误差的反馈控制）
    float pidOutputYaw = PIDCompute(&yawPidController, cameraErrorYaw, 0.0f);
    float pidOutputPitch = PIDCompute(&pitchPidController, cameraErrorPitch, 0.0f);
    
    // 4. 积分输出位置（累积的控制量）
    yawOutputPos += pidOutputYaw;
    pitchOutputPos += pidOutputPitch;
    
    // 5. 计算最终云台目标位置
    // 云台目标 = 初始位置 + PID累积输出 - 陀螺仪补偿
    float targetYaw = 0.0f;
    // if (yawErrorChassis < 0.15)
    // {

    //   targetYaw = GimbalControl::yawStartPosition + yawOutputPos + GimbalControl::yawOffset;
    // }
    // else if (yawErrorChassis > 0.15)
    // {

      targetYaw = GimbalControl::yawStartPosition + yawOutputPos + GimbalControl::yawOffset; // 陀螺仪补·偿和视觉误差的影响
    // }
    float targetPitch = GimbalControl::pitchStartPosition - pitchOutputPos;
  
    // if (gyroCompensationYaw > )

    GimbalControl::SetControlCommand({GimbalControl::CtrlType::SET_POS, targetYaw, targetPitch});

    Delay(5);

  }

  void TurnTrackingProcess()
  {
    static bool isFirstRun = true;
    static bool ifFirstSetPid = true;
    static float xishu = 1.0f;

    if (isFirstRun)
    {

      PID_Init(&yawPidController, 0.32f, 0.04f, 0.028f, PID_DEFAULT_SAMPLE_TIME, 100.0f, 50.0f, 0.0f, PID_MODE_POSITION);
      PID_Init(&pitchPidController, 0.2f, 0.00f, 0.0f, PID_DEFAULT_SAMPLE_TIME, 100.0f, 50.0f, 0.0f, PID_MODE_POSITION);
      // PID_SetDerivativeFilterFactor(&yawPidController, 0.75f); // 设置微分滤波系数


      isFirstRun = false;
    }


    

    float cameraErrorYaw = static_cast<float>(cameraXError) / 1000.0f;
    float cameraErrorPitch = static_cast<float>(cameraYError) / 1000.0f;


    cameraXError = 0; // 重置误差
    cameraYError = 0; // 重置误差

    
    // if (fabs(cameraErrorYaw) <= 0.01 && fabs(cameraErrorPitch) <= 0.01 && cameraErrorPitch != 0.0f && cameraErrorYaw != 0)
    // {
    //   if (ifFirstSetPid)
    //   { 
    //     Printf("in\n");


    //     ifFirstSetPid = false;
    //   }
    // }
    
    // 2. 计算陀螺仪补偿（底盘运动补偿）
    float gyroCompensationYaw = Control::chassisYaw - chassisYawStartAngle;


    // Printf("%f\n", gyroCompensationYaw);
    // if (gyroCompensationYaw > 0.75f)
    // {
    //     xishu = 1.5f;
        
    //     ifFirstSetPid = false;
    // }
    // else
    // {
    //   ifFirstSetPid = true;
    //   xishu = 1.5f;
    // }

    
    // 3. PID控制器计算（基于视觉误差的反馈控制）
    float pidOutputYaw = PIDCompute(&yawPidController, cameraErrorYaw, 0.0f);
    float pidOutputPitch = PIDCompute(&pitchPidController, cameraErrorPitch, 0.0f);
    
    // 4. 积分输出位置（累积的控制量）
    yawOutputPos += pidOutputYaw;
    pitchOutputPos += pidOutputPitch;
    
    // 5. 计算最终云台目标位置
    // 云台目标 = 初始位置 + PID累积输出 - 陀螺仪补偿
     
    // if (yawErrorChassis < 0.15)
    // {

    //   targetYaw = GimbalControl::yawStartPosition + yawOutputPos + GimbalControl::yawOffset;
    // }
    // else if (yawErrorChassis > 0.15)
    // {

     float targetYaw = GimbalControl::yawStartPosition + yawOutputPos - gyroCompensationYaw; // 陀螺仪补·偿和视觉误差的影响
    // }
    float targetPitch = GimbalControl::pitchStartPosition - pitchOutputPos;
  
    // if (gyroCompensationYaw > )

    GimbalControl::SetControlCommand({GimbalControl::CtrlType::SET_POS, targetYaw, targetPitch});

    Delay(10);

  }

  // 状态控制函数
  void SetSystemState(SystemState newState)
  {
    currentState = newState;
    Printf("State changed to: %d\n", static_cast<int>(newState));
  }

  SystemState GetSystemState()
  {
    return currentState;
  }
}


