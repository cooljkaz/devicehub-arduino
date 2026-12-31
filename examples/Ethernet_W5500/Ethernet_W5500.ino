// DeviceHub over wired Ethernet, falling back to WiFi when the cable is out.
//
// Build with -DDEVICEHUB_ENABLE_ETHERNET. Pins below are for an ESP32-S3 dev
// board jumpered to a W5500 module; any free GPIOs work.
//
// Try: boot with the cable in, unplug it (WiFi takes over after ~5 s), plug it
// back in (Ethernet takes over again). The status line shows which is active.

#include <DeviceHub.h>

DeviceHub hub("Ethernet Test");

void setup() {
    Serial.begin(115200);

    EthernetConfig eth;
    eth.sck = 12;
    eth.miso = 13;
    eth.mosi = 11;
    eth.cs = 10;
    eth.irq = 14;
    eth.rst = 9;
    hub.setEthernet(eth);

    hub.registerAction("ping", "Ping", [](const JsonObject&) {
        return String("pong");
    });
    hub.registerEvent("heartbeat_test", "Heartbeat Test");
    hub.begin();
}

void loop() {
    hub.loop();

    static unsigned long last = 0;
    if (millis() - last > 5000) {
        last = millis();
        Serial.printf("[test] %s, connected=%d, ip=%s\n",
                      hub.isEthernet() ? "ethernet" : "wifi/offline",
                      hub.isConnected(), hub.getIP().toString().c_str());
        if (hub.isConnected()) hub.emitEvent("heartbeat_test");
    }
}
