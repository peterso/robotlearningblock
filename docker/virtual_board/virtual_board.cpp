/*
 * Stand-in for the hardware that the QEMU ESP32 machine does not have:
 *   - PbHub I/O hub (I2C address 0x61) with the sensors of the TBv2023 task board
 *   - push buttons A, B and PWR of the M5StickC Plus2
 *   - Wi-Fi link, replaced by the emulated Ethernet controller (open_eth)
 * The state of the board is set over UDP port 9000:
 *   "<name> <value>"  ->  "<name> <value> <esp_timer time in us>"
 *   "random 0"        ->  the last random number drawn by the main task, scaled to 0..4095
 *                         (the slider set point, which a robot reads from the screen)
 */
#include <M5Unified.h>

#include <cstdio>
#include <cstring>

#include <esp_eth.h>
#include <esp_event.h>
#include <esp_log.h>
#include <esp_netif.h>
#include <esp_random.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <lwip/sockets.h>
#include <wifi_provisioning/manager.h>

namespace
{
const char* TAG = "virtual_board";

struct Input
{
    const char* name;
    volatile int value;
};

enum { BLUE, RED, POST_L, POST_R, PLUG, PROBE, DOOR, FADER, BTN_A, BTN_B, BTN_PWR, RANDOM, COUNT };

// Start state of the TBv2023; digital values are electrical levels, analog ones 0..4095
Input inputs[COUNT] = {
    {"blue", 1}, {"red", 1}, {"post_left", 0}, {"post_right", 0}, {"plug", 1}, {"probe", 4095},
    {"door", 4000}, {"fader", 0}, {"btn_a", 0}, {"btn_b", 0}, {"btn_pwr", 0}, {"random", 0}};

uint8_t selected_register = 0;
bool reading = false;
bool register_known = false;
size_t read_position = 0;

uint16_t hub_value(uint8_t reg)
{
    switch (reg)
    {
        case 0x44: return inputs[BLUE].value;
        case 0x45: return inputs[RED].value;
        case 0x54: return inputs[POST_L].value;
        case 0x64: return inputs[POST_R].value;
        case 0x74: return inputs[PROBE].value > 2048;
        case 0x75: return inputs[PLUG].value;
        case 0x76: return inputs[PROBE].value;
        case 0x86: return inputs[DOOR].value;
        case 0xA6: return inputs[FADER].value;
        default: return 0;
    }
}

void control_task(void*)
{
    const int fd = socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in local = {};
    local.sin_family = AF_INET;
    local.sin_port = htons(9000);
    bind(fd, reinterpret_cast<sockaddr*>(&local), sizeof(local));

    while (true)
    {
        char text[64];
        sockaddr_in peer;
        socklen_t peer_length = sizeof(peer);
        const int n = recvfrom(fd, text, sizeof(text) - 1, 0, reinterpret_cast<sockaddr*>(&peer), &peer_length);

        if (n <= 0)
        {
            continue;
        }

        text[n] = 0;
        char name[16] = "";
        int value = 0;

        if (sscanf(text, "%15s %d", name, &value) == 2)
        {
            for (auto& input : inputs)
            {
                if (strcmp(input.name, name) == 0)
                {
                    if (&input != &inputs[RANDOM])
                    {
                        input.value = value;
                    }

                    char answer[80];
                    const int length = snprintf(answer, sizeof(answer), "%s %d %lld", name, input.value,
                                    static_cast<long long>(esp_timer_get_time()));
                    sendto(fd, answer, length, 0, reinterpret_cast<sockaddr*>(&peer), peer_length);
                }
            }
        }
    }
}

void got_ip(void*, esp_event_base_t, int32_t, void* data)
{
    // The authors' WifiManager waits for the station event
    esp_event_post(IP_EVENT, IP_EVENT_STA_GOT_IP, data, sizeof(ip_event_got_ip_t), portMAX_DELAY);
    xTaskCreate(control_task, "virtual_board", 4096, nullptr, 10, nullptr);
}
}  // namespace

extern "C" {

// ---- PbHub on the external I2C port ------------------------------------------------
bool __real__ZN2m59I2C_Class5beginEv(m5::I2C_Class* self);
bool __real__ZNK2m59I2C_Class5startEhbm(const m5::I2C_Class* self, uint8_t address, bool read, uint32_t freq);
bool __real__ZNK2m59I2C_Class4stopEv(const m5::I2C_Class* self);
bool __real__ZNK2m59I2C_Class5writeEh(const m5::I2C_Class* self, uint8_t data);
bool __real__ZNK2m59I2C_Class5writeEPKhj(const m5::I2C_Class* self, const uint8_t* data, size_t length);
bool __real__ZNK2m59I2C_Class4readEPhjb(const m5::I2C_Class* self, uint8_t* data, size_t length, bool nack);

bool __wrap__ZN2m59I2C_Class5beginEv(m5::I2C_Class* self)
{
    return self == &M5.Ex_I2C ? true : __real__ZN2m59I2C_Class5beginEv(self);
}

bool __wrap__ZNK2m59I2C_Class5startEhbm(const m5::I2C_Class* self, uint8_t address, bool read, uint32_t freq)
{
    if (self != &M5.Ex_I2C)
    {
        return __real__ZNK2m59I2C_Class5startEhbm(self, address, read, freq);
    }

    reading = read;
    register_known = read;
    read_position = 0;

    return address == 0x61;
}

bool __wrap__ZNK2m59I2C_Class4stopEv(const m5::I2C_Class* self)
{
    return self == &M5.Ex_I2C ? true : __real__ZNK2m59I2C_Class4stopEv(self);
}

bool __wrap__ZNK2m59I2C_Class5writeEh(const m5::I2C_Class* self, uint8_t data)
{
    if (self != &M5.Ex_I2C)
    {
        return __real__ZNK2m59I2C_Class5writeEh(self, data);
    }

    if (!reading && !register_known)
    {
        selected_register = data;
        register_known = true;
    }

    // The firmware writes to channel 3 once per loop, just after M5.update():
    // the moment at which the button states have to be in place.
    if (data == 0x70)
    {
        const uint32_t now = m5gfx::millis();
        M5.BtnA.setRawState(now, inputs[BTN_A].value != 0);
        M5.BtnB.setRawState(now, inputs[BTN_B].value != 0);
        M5.BtnPWR.setRawState(now, inputs[BTN_PWR].value != 0);
    }

    return true;
}

bool __wrap__ZNK2m59I2C_Class5writeEPKhj(const m5::I2C_Class* self, const uint8_t* data, size_t length)
{
    return self == &M5.Ex_I2C ? true : __real__ZNK2m59I2C_Class5writeEPKhj(self, data, length);
}

bool __wrap__ZNK2m59I2C_Class4readEPhjb(const m5::I2C_Class* self, uint8_t* data, size_t length, bool nack)
{
    if (self != &M5.Ex_I2C)
    {
        return __real__ZNK2m59I2C_Class4readEPhjb(self, data, length, nack);
    }

    static uint16_t latched = 0;

    if (read_position == 0)
    {
        latched = hub_value(selected_register);
    }

    for (size_t i = 0; i < length; i++)
    {
        data[i] = static_cast<uint8_t>(latched >> (8 * read_position++));  // low byte first
    }

    return true;
}

// ---- Slider set point ----------------------------------------------------------------
uint32_t __real_esp_random();

uint32_t __wrap_esp_random()
{
    const uint32_t value = __real_esp_random();

    if (strcmp(pcTaskGetName(nullptr), "main") == 0)
    {
        inputs[RANDOM].value = static_cast<int>(static_cast<float>(value) / static_cast<float>(UINT32_MAX) * 4095.0f);
    }

    return value;
}

// ---- Wi-Fi replaced by the emulated Ethernet controller ----------------------------
esp_netif_t* __wrap_esp_netif_create_default_wifi_sta()
{
    return nullptr;
}

esp_netif_t* __wrap_esp_netif_create_default_wifi_ap()
{
    return nullptr;
}

esp_err_t __wrap_esp_wifi_init(const wifi_init_config_t*)
{
    return ESP_OK;
}

esp_err_t __wrap_esp_wifi_set_ps(wifi_ps_type_t)
{
    return ESP_OK;
}

esp_err_t __wrap_esp_wifi_set_mode(wifi_mode_t)
{
    return ESP_OK;
}

esp_err_t __wrap_esp_wifi_get_config(wifi_interface_t, wifi_config_t* config)
{
    memset(config, 0, sizeof(*config));
    strcpy(reinterpret_cast<char*>(config->sta.ssid), "emulated-ethernet");

    return ESP_OK;
}

esp_err_t __wrap_wifi_prov_mgr_init(wifi_prov_mgr_config_t)
{
    return ESP_OK;
}

void __wrap_wifi_prov_mgr_deinit()
{
}

esp_err_t __wrap_wifi_prov_mgr_is_provisioned(bool* provisioned)
{
    *provisioned = true;

    return ESP_OK;
}

esp_err_t __wrap_esp_wifi_start()
{
    ESP_LOGI(TAG, "starting the emulated Ethernet link instead of Wi-Fi");
    esp_netif_config_t netif_config = ESP_NETIF_DEFAULT_ETH();
    esp_netif_t* netif = esp_netif_new(&netif_config);
    eth_mac_config_t mac_config = ETH_MAC_DEFAULT_CONFIG();
    eth_phy_config_t phy_config = ETH_PHY_DEFAULT_CONFIG();
    phy_config.autonego_timeout_ms = 100;
    esp_eth_mac_t* mac = esp_eth_mac_new_openeth(&mac_config);
    esp_eth_phy_t* phy = esp_eth_phy_new_dp83848(&phy_config);
    esp_eth_config_t eth_config = ETH_DEFAULT_CONFIG(mac, phy);
    esp_eth_handle_t handle = nullptr;
    ESP_ERROR_CHECK(esp_eth_driver_install(&eth_config, &handle));
    ESP_ERROR_CHECK(esp_netif_attach(netif, esp_eth_new_netif_glue(handle)));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, &got_ip, nullptr));

    return esp_eth_start(handle);
}

}  // extern "C"
