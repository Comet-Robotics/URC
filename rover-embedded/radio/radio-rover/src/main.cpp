/**
 * Copyright 2026 Comet Robotics - Wow, so professional
 * Author: Hudson Green
 * Contributors: N/A
 * Summary: Main entry point for the rover radio - NOTE this project is incomplete and untested
 */

#include <Radio.hpp>

static constexpr uint32_t PIN_CHIP_SEL = 17;
static constexpr uint32_t PIN_IRQ = 1;
static constexpr uint32_t PIN_RST = 0;

static constexpr bool IS_MASTER = true;

static Radio *radio;

void setup() {
	Serial.begin(115200);
	while(!Serial && millis() < 2000);
	
	radio = new Radio(PIN_CHIP_SEL, PIN_IRQ, PIN_RST, SPI, 18, 16, 19, "K5UTD ", IS_MASTER);
	radio->init();
}

void loop() {
	if(IS_MASTER) {
		radio->sendData("transmit data");
		delay(20); // Prevent 100% duty cycle / PA overheating
	} else {
		std::vector<uint8_t> data = radio->receiveData();
		
		// print out data
		Serial.print("Received Data: ");
		for(uint8_t c : data) {
			Serial.printf("%c", c);
		}
		Serial.println();
		delay(100);
	}
}
