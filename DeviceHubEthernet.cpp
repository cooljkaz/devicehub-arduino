#include "DeviceHubEthernet.h"

#if defined(DEVICEHUB_ENABLE_ETHERNET)

#include <esp_event.h>
#include <esp_mac.h>
#include <esp_netif.h>
#include <esp_eth.h>
#include <driver/gpio.h>
#include <driver/spi_master.h>

#if ESP_ARDUINO_VERSION_MAJOR >= 3
#error "DEVICEHUB_ENABLE_ETHERNET supports Arduino core 2.x only (espressif32@6.9.0). Core 3.x has its own W5500 support in ETH.h."
#endif
#if !CONFIG_ETH_SPI_ETHERNET_W5500
#error "This Arduino core was built without the W5500 driver"
#endif
// From WiFiGeneric.cpp; the core's own ETH.cpp uses the same two functions.
extern bool tcpipInit();
extern void add_esp_interface_netif(esp_interface_t interface, esp_netif_t* esp_netif);

// Keep off the SPI host used by the Arduino SPI object (SPI3 on the classic
// ESP32, SPI2 elsewhere). Chips with a single general-purpose host must share it.
#if CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32S2
#define DEVICEHUB_ETH_DEFAULT_SPI_HOST SPI3_HOST
#else
#define DEVICEHUB_ETH_DEFAULT_SPI_HOST SPI2_HOST
#endif

bool DeviceHubEthernet::fail(const char* step) {
    _error = step;
    return false;
}

void DeviceHubEthernet::onEvent(void* arg, const char* base, int32_t id, void* data) {
    DeviceHubEthernet* self = static_cast<DeviceHubEthernet*>(arg);
    if (base == ETH_EVENT) {
        if (id == ETHERNET_EVENT_CONNECTED) {
            self->_linkUp = true;
        } else if (id == ETHERNET_EVENT_DISCONNECTED || id == ETHERNET_EVENT_STOP) {
            self->_linkUp = false;
            self->_ip = 0;
        }
    } else if (base == IP_EVENT) {
        if (id == IP_EVENT_ETH_GOT_IP) {
            self->_ip = static_cast<ip_event_got_ip_t*>(data)->ip_info.ip.addr;
        } else if (id == IP_EVENT_ETH_LOST_IP) {
            self->_ip = 0;
        }
    }
}

String DeviceHubEthernet::macAddress() const {
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_ETH);
    char text[18];
    snprintf(text, sizeof(text), "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    return String(text);
}

bool DeviceHubEthernet::begin(const EthernetConfig& config, const char* hostname) {
    if (_started) return true;
    if (config.sck < 0 || config.miso < 0 || config.mosi < 0 || config.cs < 0 || config.irq < 0) {
        return fail("sck, miso, mosi, cs and irq pins are all required");
    }
    const spi_host_device_t host = config.spiHost >= 0
        ? static_cast<spi_host_device_t>(config.spiHost) : DEVICEHUB_ETH_DEFAULT_SPI_HOST;

    if (!tcpipInit()) return fail("TCP/IP init");

    // Registered before the driver starts so the first link-up is not missed
    if (esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, &onEvent, this) != ESP_OK ||
        esp_event_handler_register(IP_EVENT, ESP_EVENT_ANY_ID, &onEvent, this) != ESP_OK) {
        return fail("event handler registration");
    }

    // May already be installed by attachInterrupt(), which is fine
    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return fail("GPIO ISR service");

    spi_bus_config_t bus = {};
    bus.sclk_io_num = config.sck;
    bus.miso_io_num = config.miso;
    bus.mosi_io_num = config.mosi;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    if (spi_bus_initialize(host, &bus, SPI_DMA_CH_AUTO) != ESP_OK) return fail("SPI bus init");

    spi_device_interface_config_t dev = {};
    dev.command_bits = 16;  // W5500 frame: 16-bit address phase
    dev.address_bits = 8;   // W5500 frame: 8-bit control phase
    dev.mode = 0;
    dev.clock_speed_hz = config.clockMHz * 1000 * 1000;
    dev.spics_io_num = config.cs;
    dev.queue_size = 20;
    spi_device_handle_t spi = nullptr;
    if (spi_bus_add_device(host, &dev, &spi) != ESP_OK) {
        spi_bus_free(host);
        return fail("SPI device");
    }

    eth_w5500_config_t w5500 = ETH_W5500_DEFAULT_CONFIG(spi);
    w5500.int_gpio_num = config.irq;
    eth_mac_config_t macConfig = ETH_MAC_DEFAULT_CONFIG();
    macConfig.rx_task_stack_size = 4096;
    eth_phy_config_t phyConfig = ETH_PHY_DEFAULT_CONFIG();
    phyConfig.reset_gpio_num = config.rst;

    esp_eth_mac_t* mac = esp_eth_mac_new_w5500(&w5500, &macConfig);
    esp_eth_phy_t* phy = esp_eth_phy_new_w5500(&phyConfig);
    esp_eth_handle_t handle = nullptr;
    bool installed = false;
    if (mac && phy) {
        esp_eth_config_t ethConfig = ETH_DEFAULT_CONFIG(mac, phy);
        installed = esp_eth_driver_install(&ethConfig, &handle) == ESP_OK;
    }
    if (!installed) {
        if (mac) mac->del(mac);
        if (phy) phy->del(phy);
        spi_bus_remove_device(spi);
        spi_bus_free(host);
        return fail("W5500 not responding (check wiring and 3.3V supply)");
    }

    // The W5500 has no MAC address of its own
    uint8_t address[6];
    esp_read_mac(address, ESP_MAC_ETH);
    if (esp_eth_ioctl(handle, ETH_CMD_S_MAC_ADDR, address) != ESP_OK) return fail("set MAC address");

    esp_netif_config_t netifConfig = ESP_NETIF_DEFAULT_ETH();
    esp_netif_t* netif = esp_netif_new(&netifConfig);
    if (!netif || esp_netif_attach(netif, esp_eth_new_netif_glue(handle)) != ESP_OK) {
        return fail("attach to TCP/IP stack");
    }
    add_esp_interface_netif(ESP_IF_ETH, netif);
    esp_netif_set_hostname(netif, hostname);
    if (esp_eth_start(handle) != ESP_OK) return fail("driver start");

    _started = true;
    _error = "";
    return true;
}

#endif // DEVICEHUB_ENABLE_ETHERNET
