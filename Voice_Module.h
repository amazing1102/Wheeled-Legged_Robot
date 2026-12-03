#ifndef VOICE_MODULE_H
#define VOICE_MODULE_H

#include <HardwareSerial.h>

class VoiceModule {
private:
  HardwareSerial &serial;
  int rxPin;
  int txPin;
  unsigned long baudRate;

public:
  VoiceModule(HardwareSerial &serialPort, int rx, int tx, unsigned long baud = 115200);
  void begin();
  void sendCommand(char msg_ID, char command);
  bool available();
  char readCommand();
};

#endif
