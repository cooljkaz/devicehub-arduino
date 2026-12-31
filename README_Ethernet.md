# Ethernet (W5500)

DeviceHub can use a wired connection through a WIZnet W5500 SPI module. Actions, events, discovery and OTA work the same as over WiFi, and the hub needs no changes.

## Setup

1. Add the build flag. Without it the driver is not compiled in and nothing changes for WiFi props.

   ```ini
   build_flags = -DDEVICEHUB_ENABLE_ETHERNET
   ```

2. Set the pins before `begin()`:

   ```cpp
   EthernetConfig eth;
   eth.sck = 12; eth.miso = 13; eth.mosi = 11;
   eth.cs = 10;  eth.irq = 14;  eth.rst = 9;   // rst is optional
   hub.setEthernet(eth);
   hub.begin();
   ```

The W5500 `INT` pin must be wired. Works with the pinned `espressif32@6.9.0` platform (Arduino core 2.x); core 3.x is not supported yet.

## Behaviour

| Situation | What happens |
|---|---|
| Cable in at boot | Uses Ethernet; WiFi stays off |
| No cable at boot | Waits 4 s, then uses WiFi |
| Cable in, no DHCP answer | Waits 10 s, then uses WiFi; switches if an address arrives later |
| Cable unplugged while running | Falls back to WiFi after 5 s |
| Cable plugged in while on WiFi | Switches to Ethernet and turns WiFi off |
| W5500 missing or miswired | Logs the reason and uses WiFi until the next reboot |

Only one connection is active at a time. `isEthernet()` reports whether it is the cable, `getWiFiMode()` returns `WiFiMode::Ethernet`, and `getIP()` and `isConnected()` follow the active one.

While on Ethernet, `getConnectedSSID()` is empty and `getCurrentEnvironment()` is `Unknown`, so `isProduction()` and `isDevelopment()` are both false.

## Notes

- Addresses come from DHCP. The wired port must be on the same network or VLAN as the hub.
- The wired MAC address differs from the WiFi one, so any DHCP reservation needs a second entry. The device UUID does not change.
- The driver uses the SPI host that the Arduino `SPI` object does not (SPI3 on the S3, SPI2 on the classic ESP32). Set `eth.spiHost` to override. The C3 has only one, so other SPI devices can't use the Arduino `SPI` object alongside it.

See `examples/Ethernet_W5500`.
