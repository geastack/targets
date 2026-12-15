#pragma once
#include <RadioLib.h>

namespace gea::platform::heltec {
// One owner at a time. RadioLib exposes packet I/O and the LoRaWAN PHY here.
// Null on the unpopulated radio variant or when initialization fails.
struct VisionRadio : SX1262 {
	using SX1262::SX1262;
	using SX1262::getStatus;
	using SX1262::readRegister;
	using SX1262::getDeviceErrors;
};
VisionRadio *radio();
void registerLoRa();
void printRadioStats();
int batteryMillivolts();
void setExternalPower(bool enabled);
}
