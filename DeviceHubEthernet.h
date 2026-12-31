#ifndef DEVICEHUB_ETHERNET_H
#define DEVICEHUB_ETHERNET_H

#include <Arduino.h>
#include <IPAddress.h>

// Wired Ethernet over a WIZnet W5500 on SPI (opt-in, like BLE and HTTP OTA).
// Define DEVICEHUB_ENABLE_ETHERNET in build flags to compile the driver in.
// See README_Ethernet.md.
struct EthernetConfig {
    int8_t sck = -1;
    int8_t miso = -1;
    int8_t mosi = -1;
    int8_t cs = -1;
    int8_t irq = -1;        // W5500 INTn. Required: the driver is interrupt driven.
    int8_t rst = -1;        // W5500 RSTn, or -1 if not wired to a GPIO
    int8_t spiHost = -1;    // spi_host_device_t, or -1 for the host the Arduino SPI object does not use
    uint8_t clockMHz = 20;
};

#if defined(DEVICEHUB_ENABLE_ETHERNET)

// Brings the W5500 up as a normal lwIP interface, so WiFiUDP, WiFiClient, mDNS
// and ArduinoOTA all work over it unchanged.
class DeviceHubEthernet {
public:
    // Starts the driver; link and DHCP then complete in the background.
    // On failure returns false and lastError() names the step that failed.
    bool begin(const EthernetConfig& config, const char* hostname);

    bool started() const { return _started; }
    bool linkUp() const { return _linkUp; }
    bool hasIP() const { return _linkUp && _ip != 0; }
    IPAddress localIP() const { return IPAddress(hasIP() ? _ip : 0); }
    String macAddress() const;
    const char* lastError() const { return _error; }

private:
    bool fail(const char* step);
    static void onEvent(void* arg, const char* base, int32_t id, void* data);

    // Written by the event task, read from both cores
    volatile bool _linkUp = false;
    volatile uint32_t _ip = 0;

    bool _started = false;
    const char* _error = "not started";
};

#endif // DEVICEHUB_ENABLE_ETHERNET
#endif // DEVICEHUB_ETHERNET_H
