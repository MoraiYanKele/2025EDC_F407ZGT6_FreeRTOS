#include "UserMain.h"
#include "GimbalControl.h"
#include "Cmd.h"
#include "Control.h"
extern "C" 
{
#include "VOFA.h"
}


void UserMain()
{
  VOFA_Init();

  GimbalControl::Init();
  Cmd::Init();
  Control::Init();

  while (1)
  {
    // GimbalControl::GimbalControlFrame frame;
    // frame.type = GimbalControl::CtrlType::SET_POS;
    // frame.valueYaw = 0.0f;
    // frame.valuePitch = 1.70f;

    // GimbalControl::SetControlCommand(frame);

    // HAL_UART_Transmit(&huart2, reinterpret_cast<const uint8_t*>("Hello VOFA!\n"), 12, 1000);

    vTaskDelay(pdMS_TO_TICKS(100));
  }
}