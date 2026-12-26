/*
 * RedwoodUSBMux: IOKit registry services matching stock lockdownd contracts.
 *
 * Disassembly of stock /usr/libexec/lockdownd shows two lookups:
 *   1. IOServiceMatching("AppleUSBDeviceMux") with IOGeneralInterest notifications
 *      handling message type 0xe3ff8201 (arg != 0 -> host attached; arg == 0 -> detached).
 *   2. IOServiceMatching("IOUSBDeviceInterface") with USBDeviceFunction = "AppleUSBMux"
 *      and boolean IsActive checked on startup via detect_connected_usb_host().
 *
 * Neither service exposes a user client or touches MMIO/PMIC/USB2 registers; data
 * flows purely through /dev/hakios-usbmux (bsd/dev/board/hakios_usbmux.c).
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <libkern/c++/OSString.h>

extern "C" void RedwoodUSBMuxStart(void);
extern "C" void RedwoodUSBMuxNotifyHost(bool connected);
extern "C" int RedwoodUSBMuxIsHostNotified(void);

class AppleUSBDeviceMux : public IOService
{
	OSDeclareDefaultStructors(AppleUSBDeviceMux);
};

OSDefineMetaClassAndStructors(AppleUSBDeviceMux, IOService);

class IOUSBDeviceInterface : public IOService
{
	OSDeclareDefaultStructors(IOUSBDeviceInterface);
};

OSDefineMetaClassAndStructors(IOUSBDeviceInterface, IOService);

static AppleUSBDeviceMux * g_usb_mux = nullptr;
static IOUSBDeviceInterface * g_usb_mux_iface = nullptr;
static volatile int g_usb_mux_host_notified = 0;

static IOService *
mux_publish(IOService * service, IOService * provider, const char * name)
{
	if (service == NULL || provider == NULL || !service->attach(provider)) {
		OSSafeReleaseNULL(service);
		return NULL;
	}
	service->setName(name);
	if (!service->start(provider)) {
		service->detach(provider);
		service->release();
		return NULL;
	}
	service->registerService();
	return service;
}

void
RedwoodUSBMuxStart(void)
{
	IOService * platform;
	OSString * func_str;

	if (g_usb_mux != nullptr && g_usb_mux_iface != nullptr) {
		return;
	}
	platform = IOService::getPlatform();
	if (platform == NULL) {
		return;
	}

	if (g_usb_mux == nullptr) {
		AppleUSBDeviceMux * mux = OSTypeAlloc(AppleUSBDeviceMux);
		if (mux == NULL || !mux->init()) {
			OSSafeReleaseNULL(mux);
			IOLog("RedwoodUSBMux: failed to init AppleUSBDeviceMux\n");
			return;
		}
		mux->setProperty("HostAttached", false);
		mux->setProperty("MuxActive", true);
		g_usb_mux = (AppleUSBDeviceMux *) mux_publish(mux, platform, "AppleUSBDeviceMux");
		if (g_usb_mux == nullptr) {
			IOLog("RedwoodUSBMux: failed to start AppleUSBDeviceMux\n");
			return;
		}
	}

	if (g_usb_mux_iface == nullptr) {
		IOUSBDeviceInterface * iface = OSTypeAlloc(IOUSBDeviceInterface);
		if (iface == NULL || !iface->init()) {
			OSSafeReleaseNULL(iface);
			IOLog("RedwoodUSBMux: failed to init IOUSBDeviceInterface\n");
			return;
		}
		if ((func_str = OSString::withCString("AppleUSBMux")) != NULL) {
			iface->setProperty("USBDeviceFunction", func_str);
			func_str->release();
		}
		iface->setProperty("IsActive", false);
		g_usb_mux_iface = (IOUSBDeviceInterface *) mux_publish(iface, g_usb_mux, "AppleUSBMux");
		if (g_usb_mux_iface == nullptr) {
			IOLog("RedwoodUSBMux: failed to start IOUSBDeviceInterface\n");
			return;
		}
		IOLog("RedwoodUSBMux: published AppleUSBDeviceMux + IOUSBDeviceInterface (AppleUSBMux)\n");
	}
}

void
RedwoodUSBMuxNotifyHost(bool connected)
{
	int next = connected ? 1 : 0;
	int prev;

	RedwoodUSBMuxStart();
	if (g_usb_mux_iface != nullptr) {
		g_usb_mux_iface->setProperty("IsActive", connected);
	}
	if (g_usb_mux != nullptr) {
		g_usb_mux->setProperty("HostAttached", connected);
	}
	prev = __atomic_exchange_n(&g_usb_mux_host_notified, next, __ATOMIC_ACQ_REL);
	if (g_usb_mux != nullptr && prev != next) {
		g_usb_mux->messageClients(0xe3ff8201u, (void *)(uintptr_t)next);
	}
}

int
RedwoodUSBMuxIsHostNotified(void)
{
	return __atomic_load_n(&g_usb_mux_host_notified, __ATOMIC_ACQUIRE);
}
