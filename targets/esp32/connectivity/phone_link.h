#pragma once

// ESP32 side of `PhoneLink` (host/phone_link.h): an ANCS client for iPhones
// and the Relay GATT service for the Android companion
// (examples/apps/notification-center/relay/PROTOCOL.md), both riding the one NimBLE host that
// ble_hid.cpp's HidServer owns.
//
// HidServer knows nothing about phones. It exposes a small extension seam
// (PeripheralExtension) and calls it from its GAP handler, its advertising
// routine and its GATT table registration. Every hook runs on the NimBLE host
// task. An extension that is not active() is invisible: HID/MIDI apps that
// never call PhoneLink.start() keep their exact GATT table and advertising.

#include <cstdint>

#include "host/ble_gap.h"
#include "host/ble_gatt.h"

namespace gea::targets::esp32::ble {

class PeripheralExtension {
public:
	virtual ~PeripheralExtension() = default;

	// True once the extension owns the peripheral (PhoneLink.start() ran).
	virtual bool active() const = 0;

	// Extra primary services, terminated by a zeroed entry. Registered after
	// the server's own services, at first host init only.
	virtual const struct ble_gatt_svc_def *gattServices() = 0;

	// Replaces HidServer's advertising payload while active(). Must call
	// ble_gap_adv_start with `cb` so GAP events keep flowing through the server.
	// Returns false to keep the radio quiet (e.g. a phone is already linked).
	virtual bool advertise(uint8_t own_addr_type, ble_gap_event_fn *cb) = 0;

	virtual void onConnect(uint16_t conn) = 0;          // inbound links only
	virtual void onDisconnect(uint16_t conn, int reason) = 0;
	virtual void onEncChange(uint16_t conn, int status) = 0;
	virtual void onSubscribe(uint16_t conn, uint16_t attr, bool notify) = 0;
	virtual void onMtu(uint16_t conn, uint16_t mtu) = 0;
	// Returns true when the notification was ours (ANCS / CTS).
	virtual bool onNotifyRx(const struct ble_gap_event &event) = 0;
	// BLE_GAP_EVENT_PASSKEY_ACTION; returns the GAP callback's result.
	virtual int onPasskeyAction(const struct ble_gap_event &event) = 0;
};

// Implemented in ble_hid.cpp.
void setPeripheralExtension(PeripheralExtension *extension);
// First call brings up the NimBLE host (with the extension's services when it
// is active); later calls only rename. App task. Returns whether the host is
// up; serverExtensionServicesRegistered() says whether the extension's
// services made it into the table (not when the app ran BLE.init() first).
bool serverInitForExtension(const char *name);
// Host task: (re)start advertising through the server's guards.
void serverStartAdvertising();
void serverStopAdvertising();
bool serverHostSynced();
// Whether the GATT table that went live contains the extension's services.
bool serverExtensionServicesRegistered();

// Implemented in phone_link.cpp: installs the ESP32 PhoneLinkDriver.
void registerPhoneLinkDriver();

}  // namespace gea::targets::esp32::ble
