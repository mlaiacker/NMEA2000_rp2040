/*
 * NMEA2000_rp2040.cpp
 *
 *  Created on: 13.11.2023
 *      Author: max
 */

#include "NMEA2000_rp2040.h"

tNMEA2000_rp2040::tNMEA2000_rp2040(uint32_t gpio_rx, uint32_t gpio_tx, uint32_t pio_num)
{
    uint32_t sys_clock = 125000000, bitrate = 250000;

    // Setup canbus
    can2040_setup(&cbus, pio_num);
    can2040_callback_config(&cbus, can2040_cb);

    // Enable irqs
    irq_set_exclusive_handler(PIO0_IRQ_0_IRQn, InterruptHandler);
    NVIC_SetPriority(PIO0_IRQ_0_IRQn, 1);
    NVIC_EnableIRQ(PIO0_IRQ_0_IRQn);

    // Start canbus
    can2040_start(&cbus, sys_clock, bitrate, gpio_rx, gpio_tx);

}


tNMEA2000_rp2040::can2040_cb(struct can2040 *cd, uint32_t notify, struct can2040_msg *msg)
{
	if(notify & CAN2040_NOTIFY_RX){
		// Add message processing code here...

	}
}

tNMEA2000_rp2040::InterruptHandler(void)
{
    can2040_pio_irq_handler(&cbus);
}
