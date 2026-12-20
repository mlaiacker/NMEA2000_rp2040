/*
 * NMEA2000_rp2040.cpp
 *
 *  Created on: 13.11.2023
 *      Author: max
 */

#include "NMEA2000_rp2040.h"
#include "RP2040.h"

tNMEA2000_rp2040 *nmea_rp2040[]={0,0}; // ne have two PIO


static void can2040_cb0(struct can2040 *cd, uint32_t notify, struct can2040_msg *msg)
{
	if(notify & CAN2040_NOTIFY_RX){
		// Add message processing code here...
		if(nmea_rp2040[0]) nmea_rp2040[0]->Addcan2040msg(msg);
	}
}

static void can2040_cb1(struct can2040 *cd, uint32_t notify, struct can2040_msg *msg)
{
	if(notify & CAN2040_NOTIFY_RX){
		// Add message processing code here...
		if(nmea_rp2040[1]) nmea_rp2040[1]->Addcan2040msg(msg);
	}
}


static void PIO0_IRQHandler(void)
{
    if(nmea_rp2040[0]) can2040_pio_irq_handler(&nmea_rp2040[0]->cbus);
}

static void PIO1_IRQHandler(void)
{
	if(nmea_rp2040[1]) can2040_pio_irq_handler(&nmea_rp2040[1]->cbus);
}

tNMEA2000_rp2040::tNMEA2000_rp2040(uint32_t gpio_rx, uint32_t gpio_tx, uint32_t pio_num)
{
	_pio_num = pio_num;
	_pin_rx = gpio_rx;
	_pin_tx = gpio_tx;
	IsOpen = false;
}

void tNMEA2000_rp2040::InitCANFrameBuffers() {
    if ( UseInterrupt() ) {
      if (MaxCANReceiveFrames<2 ) MaxCANReceiveFrames=2;
      if (MaxCANSendFrames<10 ) MaxCANSendFrames=10;
      uint16_t CANGlobalBufSize=MaxCANSendFrames-4;
      MaxCANSendFrames=4;  // we do not need much libary internal buffer since driver has them.
      uint16_t FastPacketBufferSize= (CANGlobalBufSize * 9 / 10);
      CANGlobalBufSize-=FastPacketBufferSize;
      pRxBuffer=new tFrameBuffer(MaxCANReceiveFrames);
    }

    tNMEA2000::InitCANFrameBuffers(); // call main initialization
}

bool tNMEA2000_rp2040::CANOpen() {
    if (IsOpen) return true;

    // TODO: get CPU clock from define
    uint32_t sys_clock = F_CPU, bitrate = 250000;


    if(_pio_num == 0)
    {
        // Setup canbus
        can2040_setup(&cbus, _pio_num);
    	nmea_rp2040[_pio_num] = this;
        can2040_callback_config(&cbus, can2040_cb0);
		// Enable irqs
		irq_set_exclusive_handler(PIO0_IRQ_0_IRQn, PIO0_IRQHandler);
		NVIC_SetPriority(PIO0_IRQ_0_IRQn, 1);
		NVIC_EnableIRQ(PIO0_IRQ_0_IRQn);
    } else if(_pio_num == 1)
    {
        // Setup canbus
        can2040_setup(&cbus, _pio_num);
    	nmea_rp2040[_pio_num] = this;
        can2040_callback_config(&cbus, can2040_cb1);
		// Enable irqs
		irq_set_exclusive_handler(PIO1_IRQ_0_IRQn, PIO1_IRQHandler);
		NVIC_SetPriority(PIO1_IRQ_0_IRQn, 1);
		NVIC_EnableIRQ(PIO1_IRQ_0_IRQn);
    } else {
    	return false;
    }

    // Start canbus
    can2040_start(&cbus, sys_clock, bitrate, _pin_rx, _pin_tx);

    IsOpen = true;
    return IsOpen;
}

bool tNMEA2000_rp2040::CANSendFrame(unsigned long id, unsigned char len, const unsigned char *buf, bool wait_sent) {
  bool result;

    	  can2040_msg msg;
    	  memcpy(msg.data, buf, len);
    	  msg.id = id | CAN2040_ID_EFF;
    	  msg.dlc = len;
    	  // If we did not use buffer, send it directly
    	  result = can2040_transmit(&cbus, &msg)==0;

    return result;
}

bool tNMEA2000_rp2040::CANGetFrame(unsigned long &id, unsigned char &len, unsigned char *buf) {
  bool HasFrame=false;

    if ( UseInterrupt() ) {
      noInterrupts();   // disable interrupts
      HasFrame=pRxBuffer->GetFrame(id,len,buf);
      interrupts();
    }
    // if (HasFrame) PrintDecodedCanIdAndLen(id,len);

    return HasFrame;
}


void tNMEA2000_rp2040::Addcan2040msg(struct can2040_msg *msg){
    volatile tCANFrame *frame;
    if ( (frame=pRxBuffer->GetWriteFrame())!=0 ) {
      frame->id = msg->id;
      frame->len =msg->dlc;
      memcpy((void*)frame->buf, msg->data, msg->dlc);
      pRxBuffer->IncWrite();
    } else { // Buffer full, skip frame
    }
}
