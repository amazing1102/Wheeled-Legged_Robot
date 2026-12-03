#include "Voice_Module.h"

VoiceModule::VoiceModule(HardwareSerial &serialPort, int pin_rx, int pin_tx, unsigned long baud)
  : serial(serialPort), rxPin(pin_rx), txPin(pin_tx), baudRate(baud) {}

void VoiceModule::begin() {
  serial.begin(baudRate, SERIAL_8N1, rxPin, txPin);
}

// 帧格式: AA 55 [msg_ID] [command] 55 AA
void VoiceModule::sendCommand(char msg_ID, char command) {
  uint8_t command_bytes[] = {0xAA, 0x55, (uint8_t)msg_ID, (uint8_t)command, 0x55, 0xAA};
  serial.write(command_bytes, sizeof(command_bytes));
}

bool VoiceModule::available() {
  return serial.available();
}

char VoiceModule::readCommand() {
  return serial.read();
}
