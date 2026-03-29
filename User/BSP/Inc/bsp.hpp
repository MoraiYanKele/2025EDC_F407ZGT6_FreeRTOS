#ifndef __BSP_HPP
#define __BSP_HPP

#ifdef __cplusplus

#include "main.h"

namespace Bsp
{
    /**
     * @brief A class to represent a single GPIO pin.
     */
    class Gpio
    {
    public:
        /**
         * @brief Construct a new Gpio object
         * 
         * @param port The GPIO port (e.g., GPIOA, GPIOB)
         * @param pin The GPIO pin (e.g., GPIO_PIN_0, GPIO_PIN_1)
         */
        Gpio(GPIO_TypeDef* port, uint16_t pin);

        /**
         * @brief Toggle the GPIO pin.
         */
        void toggle();

        /**
         * @brief Write a value to the GPIO pin.
         * 
         * @param state true to set the pin high, false to set it low.
         */
        void write(bool state);

        /**
         * @brief Read the value of the GPIO pin.
         * 
         * @return true if the pin is high, false if it is low.
         */
        bool read();

    private:
        GPIO_TypeDef* port;
        uint16_t pin;
    };
}

#endif // __cplusplus

#endif // __BSP_HPP
