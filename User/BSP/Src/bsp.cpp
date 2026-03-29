#include "bsp.hpp"

namespace Bsp
{
    Gpio::Gpio(GPIO_TypeDef* port, uint16_t pin) : port(port), pin(pin)
    {
    }

    void Gpio::toggle()
    {
        HAL_GPIO_TogglePin(port, pin);
    }

    void Gpio::write(bool state)
    {
        HAL_GPIO_WritePin(port, pin, static_cast<GPIO_PinState>(state));
    }

    bool Gpio::read()
    {
        return HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_SET;
    }
} // namespace Bsp
