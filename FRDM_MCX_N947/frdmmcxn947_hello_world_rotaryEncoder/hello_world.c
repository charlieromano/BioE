/*
 * Copyright (c) 2013 - 2015, Freescale Semiconductor, Inc.
 * Copyright 2016-2017, 2024 NXP
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "fsl_device_registers.h"
#include "fsl_debug_console.h"
#include "fsl_gpio.h"
#include "board.h"
#include "app.h"

/*******************************************************************************
 * Definitions
 ******************************************************************************/
#define CLK_READ() GPIO_PinRead(GPIO0, 29U)
#define DT_READ()  GPIO_PinRead(GPIO1, 23U)
#define SW_READ()  GPIO_PinRead(GPIO0, 30U)

/*******************************************************************************
 * Prototypes
 ******************************************************************************/

/*******************************************************************************
 * Variables
 ******************************************************************************/

/*******************************************************************************
 * Code
 ******************************************************************************/
/*!
 * @brief Main function
 */
int main(void)
{
    //char ch;
    const gpio_pin_config_t input = {kGPIO_DigitalInput, 0U};
    int32_t counter = 0;
    uint32_t last_clk, sw_state = 1U, sw_count = 0U;

    /* Init board hardware. */
    BOARD_InitHardware();
    CLOCK_EnableClock(kCLOCK_Gpio0);
    CLOCK_EnableClock(kCLOCK_Gpio1);
    GPIO_PinInit(GPIO0, 29U, &input);
    GPIO_PinInit(GPIO1, 23U, &input);
    GPIO_PinInit(GPIO0, 30U, &input);
    PRINTF("hello world, again.\r\n");

    while (1)
    {
        /* Rotation: act on the rising edge of CLK */
        uint32_t clk = CLK_READ();
        if (clk && !last_clk)
        {
            int step = DT_READ() ? -1 : 1;
            counter += step;
            PRINTF("%s %d\r\n", (step > 0) ? "CW " : "CCW", (int)counter);
        }
        last_clk = clk;
        /* Button: accept a change after 50 samples (about 50 ms) */
        uint32_t sw = SW_READ();
        if (sw == sw_state)
        {
            sw_count = 0U;
        }
        else if (++sw_count >= 50U)
        {
            sw_state = sw;
            if (sw == 0U)
            {
                PRINTF("Button pressed\r\n");
            }
        }
        SDK_DelayAtLeastUs(1000U, SystemCoreClock);
    }
}
