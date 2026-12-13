/*
 * WifiProvider.cpp
 *
 *  Created on: June 10, 2020
 *      Author: Josh
 */

#include "WifiProvider.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "libs/MainWake.h"
#include "libs/Watchdog.h"
#include "SimpleShell.h"
#include "modules/utils/simpleshell/FileTransfer.h"
#include "modules/utils/webserver/WebServer.h"

static_assert(WIFI_TX_PEERS >= MAX_SESSIONS + WEB_PEERS,
              "every session and web peer keeps a slot in the wifi task");

#include "M8266HostIf.h"

#include "libs/Module.h"
#include "libs/Pin.h"
#include "ConfigTable.h"
#include "checksumm.h"
#include "Gcode.h"
#include "libs/Logging.h"
#include "libs/StreamOutput.h"
#include "libs/utils.h"
#include "Logging.h"
#include "utils.h"

#include "libs/SerialMessage.h"
#include "port_api.h"
#include "InterruptIn.h"

#include "gpio.h"
#include "libs/DeferredWake.h"

#include <math.h>
#include <cerrno>
#include <new>
#include "ff.h"

#define WIFI_CONFIG(X) \
    X(bool, enable, "enable", true) \
    X(int, tcp_port, "tcp_port", 2222) \
    X(int, udp_send_port, "udp_send_port", 3333) \
    X(int, udp_recv_port, "udp_recv_port", 4444) \
    X(int, tcp_timeout_s, "tcp_timeout_s", 10) \
    X(str, machine_name, "machine_name", "CARVERA_01001", 32) \
    X(pin, interrupt_pin, "interrupt_pin", "2.11")
CONFIG_STRUCT(WifiConfig, WIFI_CONFIG);
CONFIG_KEYS(wifi_config_keys, WifiConfig, WIFI_CONFIG);
extern WifiProvider wifi_provider;
static void wifi_config_changed(const ConfigTable::Group *, const void *c)
{
    wifi_provider.configure(c);
}
CONFIG_GROUPS(wifi_provider_config_groups,
    CFG_GROUP("wifi", wifi_config_keys, WifiConfig, wifi_config_changed));

// status: the module's status register in the high byte, the error code in the low byte
static void module_error(const char* what, u16 status, StreamOutput* to = nullptr)
{
    if (to)
        to->printf("error:wifi %s failed, status 0x%04x\r\n", what, status);
    else
        printk("error:wifi %s failed, status 0x%04x\n", what, status);
}

// Ports take effect on the next connection setup, the name on the next broadcast.
void WifiProvider::configure(const void *cfg)
{
    const WifiConfig &c = *(const WifiConfig *)cfg;
    this->tcp_port = c.tcp_port;
    this->udp_send_port = c.udp_send_port;
    this->udp_recv_port = c.udp_recv_port;
    this->tcp_timeout_s = c.tcp_timeout_s;
    strncpy(this->machine_name, c.machine_name, sizeof(this->machine_name));
}


static void net_cmd(void*, const char*, std::string, StreamOutput*) {}
static void ap_cmd(void* self, const char*, std::string parameters, StreamOutput* stream);
static void wlan_cmd(void* self, const char*, std::string parameters, StreamOutput* stream);

void WifiProvider::on_module_loaded()
{
    udp_link_no = 0;
    tcp_link_no = 1;
    web_link_no = 2;
    wifi_init_ok = false;
    ap_address[0] = ap_netmask[0] = '\0';

    const WifiConfig &wifi_config = ConfigTable::config<WifiConfig>(wifi_provider_config_groups);
    configure(&wifi_config);
    if (!wifi_config.enable) {
        // Not needed; free up resources
        return;
    }
    wifi_enabled = true;

    // high while the module holds data; without it the link asks the module every few ms
    Pin pin;
    pin.from_spec(wifi_config.interrupt_pin);
    pin.as_input();
    if (pin.port_number == 0 || pin.port_number == 2) {
        static mbed::InterruptIn data(port_pin((PortName)pin.port_number, pin.pin));
        data_pin = &data;
        NVIC_SetPriority(EINT3_IRQn, 16);
    } else {
        printk("Error: WiFi interrupt pin must be on P0 or P2.\n");
    }
    console.attach(&link, tcp_link_no);

    // Initialize WiFi module (and start link if ready)
    this->init_wifi_module();

    static const SimpleShell::Command k_cmds[] = {
        { "wifi", &WifiProvider::shell, "wifi status|webserver|tcp|clients|reset|flashread|flashwrite|ota", SimpleShell::ACTION },
        { "net",  net_cmd,              "net - display network status",                        SimpleShell::ACTION },
        { "ap",   ap_cmd,               "ap [channel] - configure access point",               SimpleShell::ACTION },
        { "wlan", wlan_cmd,             "wlan [ssid] [password] [-d] [-e] - configure WLAN",   SimpleShell::ACTION },
        { nullptr, nullptr, nullptr, SimpleShell::ACTION },
    };
    SimpleShell::add_commands(shell_table, k_cmds, this);

    // Register for events
    ADD_MCODE(m482, 482, IMMEDIATE, WifiProvider::query_sta_param);
    ADD_MCODE(m483, 483, IMMEDIATE, WifiProvider::query_ap_param);
    ADD_MCODE(m489, 489, IMMEDIATE, WifiProvider::report_status);
    beacon.start();
}

void WifiProvider::get_broadcast_from_ip_and_netmask(char* broadcast_addr, char* ip_addr,
                                                     char* netmask)
{
    uint32_t i_ip = ip_to_int(ip_addr);
    uint32_t i_mask = ip_to_int(netmask);
    uint32_t i_broadcast = i_ip | (~i_mask);
    int_to_ip(i_broadcast, broadcast_addr);
}

namespace {
    enum ParamKind : uint8_t { TEXT, NUMBER, MAC, HOSTNAME };
    struct ParamRow { uint8_t type; const char* name; ParamKind kind; };

    const ParamRow sta_params[] = {
        {STA_PARAM_TYPE_SSID,         "ssid",     TEXT},
        {STA_PARAM_TYPE_PASSWORD,     "password", TEXT},
        {STA_PARAM_TYPE_CHANNEL,      "channel",  NUMBER},
        // the hostname has its own command; querying parameter type 3 returns an empty string
        {STA_PARAM_TYPE_HOSTNAME,     "hostname", HOSTNAME},
        {STA_PARAM_TYPE_MAC,          "mac",      MAC},
        {STA_PARAM_TYPE_IP_ADDR,      "ip",       TEXT},
        {STA_PARAM_TYPE_GATEWAY_ADDR, "gateway",  TEXT},
        {STA_PARAM_TYPE_NETMASK_ADDR, "netmask",  TEXT},
    };
    const ParamRow ap_params[] = {
        {AP_PARAM_TYPE_SSID,         "ssid",     TEXT},
        {AP_PARAM_TYPE_PASSWORD,     "password", TEXT},
        {AP_PARAM_TYPE_CHANNEL,      "channel",  NUMBER},
        {AP_PARAM_TYPE_AUTHMODE,     "authmode", NUMBER},
        {AP_PARAM_TYPE_IP_ADDR,      "ip",       TEXT},
        {AP_PARAM_TYPE_GATEWAY_ADDR, "gateway",  TEXT},
        {AP_PARAM_TYPE_NETMASK_ADDR, "netmask",  TEXT},
        {AP_PARAM_TYPE_PHY_MODE,     "phymode",  NUMBER},
    };

    // M482.<n> queries the joined network, M483.<n> the machine's own hotspot
    template <size_t N>
    void query_param(unsigned m, const ParamRow (&rows)[N], bool sta, unsigned sub)
    {
        if (sub >= N) {
            printk("error:M%u takes a subcode 0 to %u\r\n", m, (unsigned)N - 1);
            return;
        }

        const ParamRow& row = rows[sub];
        // one byte more than the longest value, a 64-byte password, so it always ends in a NUL
        u8 value[65]{};
        u8 len = 0;
        u16 status = 0;
        u8 ok = locked([&] {
            if (row.kind == HOSTNAME)
                return M8266WIFI_SPI_Get_STA_Hostname((char*)value, &status);

            if (sta)
                return M8266WIFI_SPI_Query_STA_Param((STA_PARAM_TYPE)row.type, value, &len,
                                                     &status);

            return M8266WIFI_SPI_Query_AP_Param((AP_PARAM_TYPE)row.type, value, &len, &status);
        });
        if (!ok) {
            module_error(row.name, status);
            return;
        }

        if (row.kind == MAC) {
            printk("%s: %02X:%02X:%02X:%02X:%02X:%02X\r\n", row.name, value[0], value[1],
                   value[2], value[3], value[4], value[5]);
        } else if (row.kind == NUMBER) {
            printk("%s: %u\r\n", row.name, value[0]);
        } else {
            printk("%s: %s\r\n", row.name, (const char*)value);
        }
    }
}

void WifiProvider::query_sta_param(Gcode *gcode)
{
    query_param(482, sta_params, true, gcode->subcode());
}

void WifiProvider::query_ap_param(Gcode *gcode)
{
    query_param(483, ap_params, false, gcode->subcode());
}

const SimpleShell::Sub<WifiProvider> WifiProvider::SUBS[] = {
    {"status", &WifiProvider::sub_status, "- show SPI, links, STA and AP status"},
    {"flashread", &WifiProvider::sub_flashread, "<address> <length> <sd-file> - dump module flash"},
    {"flashwrite", &WifiProvider::sub_flashwrite, "<address> <sd-file> - program and verify module flash"},
    {"ota", &WifiProvider::sub_ota, "- start the module's own OTA update"},
    {"webserver", &WifiProvider::sub_webserver, "on [port] | off - the module's own web server"},
    {"clients", &WifiProvider::sub_clients, "- the console sessions and the module's client list"},
    {"tcp", &WifiProvider::sub_tcp, "- the console server's TCP window"},
    {"reset", &WifiProvider::sub_reset, "- hardware-reset and re-initialize the wifi module"},
    {nullptr, nullptr, nullptr},
};

void WifiProvider::shell(void* self, const char* cmd, std::string args, StreamOutput* stream)
{
    SimpleShell::dispatch(static_cast<WifiProvider*>(self), SUBS, cmd, args, stream);
}

static void ap_cmd(void* self, const char*, std::string parameters, StreamOutput* stream)
{
    if (parameters.empty())
        return;

    auto *wifi = static_cast<WifiProvider*>(self);
    std::string s = shift_parameter(parameters);
    if (s == "channel") {
        if (!parameters.empty()) {
            long channel = strtol(parameters.c_str(), nullptr, 10);
            if (channel < 1 || channel > 14) {
                stream->printf("WiFi AP Channel should between 1 to 14\n");
            } else {
                wifi->set_ap_channel(channel);
            }
        }
    } else if (s == "ssid") {
        if (!parameters.empty()) {
            if (parameters.length() > 27) {
                stream->printf("WiFi AP SSID length should between 1 to 27\n");
            } else {
                wifi->set_ap_ssid(parameters.c_str());
            }
        }
    } else if (s == "password") {
        if (!parameters.empty() && parameters.length() < 8) {
            stream->printf("WiFi AP password length should more than 7\n");
            return;
        }
        wifi->set_ap_password(parameters.c_str());
    } else if (s == "enable") {
        wifi->set_ap_enabled(true);
    } else if (s == "disable") {
        wifi->set_ap_enabled(false);
    } else {
        stream->printf("ERROR: Invalid AP Command!\n");
    }
}

static void wlan_cmd(void* self, const char*, std::string parameters, StreamOutput* stream)
{
    auto *wifi = static_cast<WifiProvider*>(self);
    bool disconnect = false;
    std::string ssid, password;

    while (!parameters.empty()) {
        std::string s = shift_parameter(parameters);
        if (s == "-e") {
        } else if (s == "-d") {
            disconnect = true;
        } else {
            if (ssid.empty()) {
                ssid = s;
            } else if (password.empty()) {
                password = s;
            }
        }
    }

    if (ssid.empty()) {
        std::string str = wifi->scan_wlans();
        if (!str.empty()) {
            stream->send(Frame::LOAD_INFO, str.data(), str.size());
            stream->send(Frame::LOAD_FINISH, "ok\r\n", 4);
        } else {
            stream->send(Frame::LOAD_ERROR, "No wlan detected\r\n", 18);
        }
    } else {
        ap_conn_info t;
        t.disconnect = disconnect;
        if (!t.disconnect) {
            snprintf(t.ssid, sizeof(t.ssid), "%s", ssid.c_str());
            snprintf(t.password, sizeof(t.password), "%s", password.c_str());
        }
        wifi->connect_ap(&t);
        if (t.has_error) {
            char msg[80];
            int n = snprintf(msg, sizeof(msg), "Error: %s\n", t.error_info);
            stream->send(Frame::LOAD_INFO, msg, n);
            stream->send(Frame::LOAD_ERROR, "Connect or Disconnect error.\r\n", 30);
        } else {
            if (t.disconnect) {
                stream->send(Frame::LOAD_INFO, "Wifi Disconnected!\n", 19);
            } else {
                char msg[80];
                int n = snprintf(msg, sizeof(msg), "Wifi connected, ip: %s\n", t.ip_address);
                stream->send(Frame::LOAD_INFO, msg, n);
            }
            stream->send(Frame::LOAD_FINISH, "ok\r\n", 4);
        }
    }
}

struct WifiProvider::FlashTransfer {
    FIL_t file;
    std::string path, partial;
    uint32_t base, length, done;
    bool write;
};

static bool flash_number(const std::string& word, uint32_t& result)
{
    if (word.empty() || word[0] < '0' || word[0] > '9')
        return false;
    char* end;
    errno = 0;
    unsigned long n = strtoul(word.c_str(), &end, word.compare(0, 2, "0x") == 0 ||
                               word.compare(0, 2, "0X") == 0 ? 16 : 10);
    if (errno || *end || n > UINT32_MAX)
        return false;
    result = n;
    return true;
}

void WifiProvider::sub_flashread(std::string args, StreamOutput* stream)
{
    start_flash(false, args, stream);
}

void WifiProvider::sub_flashwrite(std::string args, StreamOutput* stream)
{
    start_flash(true, args, stream);
}

void WifiProvider::start_flash(bool write, std::string args, StreamOutput* stream)
{
    if (!link.running()) {
        stream->printf("error:wifi module initialization failed\r\n");
        return;
    }
    if (flash_transfer) {
        stream->printf("error:wifi flash transfer busy\r\n");
        return;
    }
    uint32_t base, length = 0;
    if (!flash_number(shift_parameter(args), base) ||
        (!write && (!flash_number(shift_parameter(args), length) || !length)) || args.empty()) {
        stream->printf("usage: wifi %s\r\n", write ? "flashwrite <address> <sd-file>" :
                                                    "flashread <address> <length> <sd-file>");
        return;
    }
    std::string path = absolute_from_relative(args, stream);
    if (path.compare(0, 4, "/sd/") != 0) {
        stream->printf("error:expected an SD card file\r\n");
        return;
    }
    FlashTransfer* t = new (std::nothrow) FlashTransfer;
    if (!t) {
        stream->printf("error:out of memory\r\n");
        return;
    }
    t->path = path.substr(3);
    t->partial = t->path + ".part";
    FRESULT fr;
    if (write) {
        fr = f_open(&t->file, t->path.c_str(), FA_READ);
        if (fr == FR_OK)
            length = f_size(&t->file);
    } else {
        fr = f_stat(t->path.c_str(), nullptr);
        if (fr == FR_OK)
            fr = FR_EXIST;
        else if (fr == FR_NO_FILE)
            fr = f_open(&t->file, t->partial.c_str(), FA_WRITE | FA_CREATE_NEW);
    }
    if (fr != FR_OK) {
        stream->printf("error:cannot open flash transfer file (FatFs %u)\r\n", (unsigned)fr);
        delete t;
        return;
    }
    if (!length || length - 1 > UINT32_MAX - base) {
        f_close(&t->file);
        if (!write)
            f_unlink(t->partial.c_str());
        delete t;
        stream->printf("error:empty or overflowing flash range\r\n");
        return;
    }
    t->write = write;
    t->base = base;
    t->done = 0;
    t->length = length;
    flash_transfer = t;
    stream->printf("wifi flash %s started: %lu bytes at 0x%08lx\r\n",
                   write ? "write" : "read", (unsigned long)length, (unsigned long)base);
    wake_main();
}

void WifiProvider::service_flash()
{
    FlashTransfer* t = flash_transfer;
    if (!t)
        return;
    uint8_t data[M8266_FLASH_READ_MAX], verify[M8266_FLASH_WRITE_MAX];
    uint32_t address = t->base + t->done;
    uint32_t left = t->length - t->done;
    // Keep each SPI transfer within one ESP8266 flash sector.
    constexpr uint32_t sector_size = 4096;
    uint32_t sector_left = sector_size - address % sector_size;
    if (left > sector_left)
        left = sector_left;
    unsigned limit = t->write ? M8266_FLASH_WRITE_MAX : M8266_FLASH_READ_MAX;
    uint8_t n = left < limit ? left : limit;
    UINT count = 0;
    u16 status = 0;
    FRESULT fr = FR_OK;
    M8266Refusal refusal{};
    bool ok;
    if (t->write) {
        fr = f_read(&t->file, data, n, &count);
        ok = fr == FR_OK && count == n && locked([&] {
            // The vendor write flag's erase semantics are unknown. Use ordinary writes.
            if (!M8266WIFI_SPI_Write_On_Module_Flash(address, data, n, 0, &status))
                return false;
            for (uint8_t at = 0; at < n;) {
                uint8_t got = M8266WIFI_SPI_Read_Flash_Diagnostic(address + at, verify + at, n - at, &status, &refusal);
                if (!got)
                    return false;
                at += got;
            }
            return memcmp(data, verify, n) == 0;
        });
    } else {
        n = locked([&] { return M8266WIFI_SPI_Read_Flash_Diagnostic(address, data, n, &status, &refusal); });
        if (n)
            fr = f_write(&t->file, data, n, &count);
        ok = n && fr == FR_OK && count == n;
    }
    if (ok) {
        t->done += n;
        if (t->done < t->length) {
            wake_main();
            return;
        }
    }
    FRESULT closed = f_close(&t->file);
    if (fr == FR_OK)
        fr = closed;
    if (!t->write) {
        if (ok && fr == FR_OK)
            fr = f_rename(t->partial.c_str(), t->path.c_str());
        if (!ok || fr != FR_OK)
            f_unlink(t->partial.c_str());
    }
    if (ok && fr == FR_OK)
        printk("wifi flash %s complete: %lu bytes\r\n",
                                  t->write ? "write verified" : "read", (unsigned long)t->done);
    else
        printk("error:wifi flash transfer after %lu bytes at 0x%08lx (module 0x%04x, FatFs %u)\r\n",
                                  (unsigned long)t->done, (unsigned long)address, status, (unsigned)fr);
    if (refusal.len) {
        static const char hex[] = "0123456789abcdef";
        char text[sizeof(refusal.payload) * 2 + 1];
        for (unsigned i = 0; i < refusal.len; ++i) {
            text[2 * i] = hex[refusal.payload[i] >> 4];
            text[2 * i + 1] = hex[refusal.payload[i] & 15];
        }
        text[2 * refusal.len] = 0;
        printk("M8266 cmd 0x46 refusal payload (%u bytes): %s\r\n",
                                  (unsigned)refusal.len, text);
    }
    delete t;
    flash_transfer = nullptr;
}

void WifiProvider::sub_ota(std::string args, StreamOutput* stream)
{
    if (!link.running()) {
        stream->printf("error:wifi module initialization failed\r\n");
        return;
    }
    if (!args.empty() || flash_transfer) {
        stream->printf("error:wifi ota takes no arguments and requires no active flash transfer\r\n");
        return;
    }
    u16 status = 0;
    if (locked([&] { return M8266WIFI_SPI_Start_Module_OTA(&status); }))
        stream->printf("wifi module accepted OTA start\r\n");
    else
        module_error("OTA start", status, stream);
}

// the window can only be set at boot: a connection keeps the window its server had when it
// connected
void WifiProvider::sub_tcp(std::string, StreamOutput* stream)
{
    u16 status = 0;
    u8 window = 0;
    u8 ok = locked([&] {
        return M8266WIFI_SPI_Query_Tcp_Window_num(tcp_link_no, &window, &status);
    });
    if (!ok) {
        module_error("TCP window query", status, stream);
        return;
    }
    stream->printf("wifi tcp window %u segments, %u asked for at boot\r\n", window,
                   WIFI_TCP_WINDOW);
}

void WifiProvider::print_link_status(const char* prefix, StreamOutput* stream) const
{
    stream->printf("%s: SPI %s, console %s, discovery %s, http %s\r\n", prefix,
                   wifi_init_ok ? "ready" : "failed", console_ready ? "up" : "down",
                   beacon_ready ? "up" : "down",
                   web == nullptr ? "off" : (web_ready ? "up" : "down"));
}

void WifiProvider::sub_clients(std::string, StreamOutput* stream)
{
    if (!wifi_init_ok || !links_ready())
        print_link_status("wifi startup", stream);
    console.list(stream);
    if (web != nullptr)
        web->list(stream);

    stream->printf("rx queued: %s, module lists %u clients, last list status 0x%04x\n",
                   link.rx_head() ? "yes" : "no", list_count, list_status);
}

void WifiProvider::sub_reset(std::string, StreamOutput* stream)
{
    if (flash_transfer != nullptr) {
        stream->printf("error:wifi flash transfer busy\r\n");
        return;
    }
    init_wifi_module();
    print_link_status("wifi reset", stream);
}

void WifiProvider::sub_status(std::string, StreamOutput* stream)
{
    print_link_status("wifi", stream);
    if (!wifi_init_ok)
        return;

    u16 status = 0;
    u8 op_mode = 0, cs = 0, len = 0;
    char ssid[33] = {}, ip[16] = {}, mask[16] = {}, ap_ssid[33] = {};
    {
        ModuleLock lock;
        M8266WIFI_SPI_Get_Opmode(&op_mode, &status);
        M8266WIFI_SPI_Get_STA_Connection_Status(&cs, &status);
        M8266WIFI_SPI_Query_STA_Param(STA_PARAM_TYPE_SSID, (u8*)ssid, &len, &status);
        M8266WIFI_SPI_Query_STA_Param(STA_PARAM_TYPE_IP_ADDR, (u8*)ip, &len, &status);
        M8266WIFI_SPI_Query_STA_Param(STA_PARAM_TYPE_NETMASK_ADDR, (u8*)mask, &len, &status);
        M8266WIFI_SPI_Query_AP_Param(AP_PARAM_TYPE_SSID, (u8*)ap_ssid, &len, &status);
    }
    static const char* const k_modes[] = { "?", "STA", "AP", "STA+AP" };
    static const char* const k_cs[] = { "idle", "connecting", "wrong-pw", "no-ap", "failed", "connected" };
    const char* mode_s = op_mode < 4 ? k_modes[op_mode] : "?";
    const char* cs_s = cs < 6 ? k_cs[cs] : "?";
    stream->printf("mode: %s, STA: %s (%u) ssid=\"%s\" ip=%s mask=%s\r\n",
                   mode_s, cs_s, cs, ssid, ip[0] ? ip : "0.0.0.0", mask[0] ? mask : "0.0.0.0");
    stream->printf("AP:   ssid=\"%s\" ip=%s mask=%s\r\n",
                   ap_ssid, ap_address[0] ? ap_address : "-", ap_netmask[0] ? ap_netmask : "-");
    stream->printf("clients: %u (last list 0x%04x), rx=%s\r\n",
                   list_count, list_status, link.rx_head() ? "yes" : "no");
}

// the module's built-in web page for the WLAN setup, not the firmware's web server; "on"
// without a port uses the port saved on the module, and nothing is saved there
void WifiProvider::sub_webserver(std::string args, StreamOutput* stream)
{
    std::string what = shift_parameter(args);
    bool on = what == "on";
    if (!on && what != "off") {
        stream->printf("usage: wifi webserver on [port] | off\r\n");
        return;
    }

    unsigned long want = 0;
    if (on && !args.empty()) {
        char* end;
        want = strtoul(args.c_str(), &end, 10);
        if (*end != '\0' || want < 1 || want > 65535) {
            stream->printf("error:port must be 1 to 65535\r\n");
            return;
        }
    }

    u8 boot = 0, running = 0;
    u16 saved_port = 0, port = 0, status = 0;
    u8 ok = locked([&] {
        return M8266WIFI_SPI_Query_WebServer(&boot, &running, &saved_port, &port, &status);
    });
    if (!ok) {
        module_error("web server query", status, stream);
        return;
    }

    if (want == 0)
        want = saved_port;
    ok = locked([&] {
        return M8266WIFI_SPI_Set_WebServer(on, on ? want : port, 0, &status)
               && M8266WIFI_SPI_Query_WebServer(&boot, &running, &saved_port, &port, &status);
    });
    if (!ok) {
        module_error("web server", status, stream);
        return;
    }

    if (running)
        stream->printf("wifi webserver on, port %u\r\n", port);
    else
        stream->printf("wifi webserver off\r\n");
}

void WifiProvider::report_status(Gcode *gcode)
{
    query_wifi_status();
}

void WifiProvider::int_to_ip(uint32_t i_ip, char* ip_addr)
{
    unsigned int bytes[4];
    bytes[0] = (i_ip >> 24) & 0xFF;
    bytes[1] = (i_ip >> 16) & 0xFF;
    bytes[2] = (i_ip >> 8) & 0xFF;
    bytes[3] = i_ip & 0xFF;
    snprintf(ip_addr, 16, "%u.%u.%u.%u", bytes[0], bytes[1], bytes[2], bytes[3]);
}

uint32_t WifiProvider::ip_to_int(char* ip_addr)
{
    uint32_t ip = 0;
    char *p = ip_addr;
    for (int i = 0; i < 4; i++) {
        ip = (ip << 8) | (strtoul(p, &p, 10) & 0xFF);
        if (*p == '.')
            p++;
    }
    return ip;
}

void WifiProvider::on_beacon()
{
    beacon_due = true;
    wake_main();
}

// Once a second, on the main loop: the client list for reaping, the station's state, and the
// beacon that lets clients find the machine.
void WifiProvider::on_second_tick()
{
    u16 status = 0;
    u8 param_len = 0;
    u8 connection_status = 0;
    u8 client_num = 0;
    ClientInfo clients[15];

    if (!wifi_init_ok) {
        if (++retry_ticks >= retry_interval) {
            retry_ticks = 0;
            init_wifi_module();
            if (!wifi_init_ok && retry_interval < 60)
                retry_interval = retry_interval < 30 ? 30 : 60;
        }
        return;
    }

    if (!links_ready() || ap_address[0] == '\0' || ap_netmask[0] == '\0') {
        if (++retry_ticks >= 5) {
            retry_ticks = 0;
            ensure_links();
        }
    } else {
        retry_ticks = 0;
    }

    bool listed = false;
    bool sta_ok = false;
    {
        ModuleLock lock;
        listed = console_ready && M8266WIFI_SPI_List_Clients_On_A_TCP_Server(
            tcp_link_no, &client_num, clients, &status);
        list_status = listed ? 0 : status;
        list_count = client_num;
        sta_ok = M8266WIFI_SPI_Get_STA_Connection_Status(&connection_status, &status) != 0;
    }
    if (!listed && !sta_ok) {
        if (flash_transfer == nullptr && ++spi_fail_streak >= 5) {
            printk("error:wifi module unresponsive, scheduling reset\n");
            wifi_init_ok = console_ready = beacon_ready = web_ready = false;
            spi_fail_streak = 0;
            retry_interval = 10;
            retry_ticks = retry_interval;
        }
        return;
    }
    spi_fail_streak = 0;

    if (listed)
        console.reap(clients, std::min<u8>(client_num, 15));

    if (web != nullptr && web_ready) {
        u8 web_num = 0;
        bool web_listed = false;
        {
            ModuleLock lock;
            web_listed = M8266WIFI_SPI_List_Clients_On_A_TCP_Server(web_link_no, &web_num, clients,
                                                                    &status);
        }
        if (web_listed)
            web->reap(clients, std::min<u8>(web_num, 15));
    }

    if (sta_ok && connection_status == 5) {
        sta_down_ticks = 0;
        bool ip_ok = false;
        {
            ModuleLock lock;
            ip_ok = M8266WIFI_SPI_Query_STA_Param(STA_PARAM_TYPE_IP_ADDR, (u8*)sta_address,
                                                  &param_len, &status) != 0
                 && M8266WIFI_SPI_Query_STA_Param(STA_PARAM_TYPE_NETMASK_ADDR, (u8*)sta_netmask,
                                                  &param_len, &status) != 0;
        }
        if (ip_ok && beacon_ready)
            send_beacon(sta_address, sta_netmask, client_num);
    } else if (sta_ok && !sta_user_disconnected && ++sta_down_ticks >= 20) {
        sta_down_ticks = 0;
        kick_sta_reconnect();
    }

    if (beacon_ready && ap_address[0] != '\0' && ap_netmask[0] != '\0')
        send_beacon(ap_address, ap_netmask, client_num);
}

void WifiProvider::kick_sta_reconnect()
{
    u16 status = 0;
    u8 op_mode = 0, len = 0;
    char ssid[33] = {};
    char pass[65] = {};
    u8 ok = 1;
    {
        ModuleLock lock;
        if (!M8266WIFI_SPI_Get_Opmode(&op_mode, &status) || (op_mode != 1 && op_mode != 3))
            return;
        if (!M8266WIFI_SPI_Query_STA_Param(STA_PARAM_TYPE_SSID, (u8*)ssid, &len, &status)
            || ssid[0] == '\0')
            return;
        if (!M8266WIFI_SPI_Query_STA_Param(STA_PARAM_TYPE_PASSWORD, (u8*)pass, &len, &status))
            return;
        // saved = 0: reconnect in RAM without wearing the module's flash
        ok = M8266WIFI_SPI_STA_Connect_Ap((u8*)ssid, (u8*)pass, 0, 0, &status);
    }
    if (!ok)
        module_error("STA reconnect", status);
}

// "name,ip,port,busy" to the network's broadcast address: how clients find the machine.
void WifiProvider::send_beacon(char* ip, char* netmask, u8 clients)
{
    char address[16];
    char beacon[100];
    get_broadcast_from_ip_and_netmask(address, ip, netmask);
    snprintf(beacon, sizeof(beacon), "%s,%s,%d,%d", machine_name, ip, tcp_port,
             clients > 0 ? 1 : 0);
    u16 status = 0;
    ModuleLock lock;
    M8266WIFI_SPI_Send_Udp_Data((u8*)beacon, strlen(beacon), udp_link_no, address,
                                udp_send_port, &status);
}

// The main loop's side: the second's housekeeping, what arrived (the console link's to the
// console server, other links' to their callbacks), then each session's commands.
void WifiProvider::service()
{
    if (!wifi_enabled)
        return;

    if (beacon_due) {
        beacon_due = false;
        on_second_tick();
    }

    if (!link.running())
        return;

    while (WifiRxBuf* b = link.rx_head()) {
        if (b->off < b->len) {
            if (b->link == tcp_link_no) {
                if (!console.take(*b))
                    break;
            } else if (web != nullptr && b->link == web_link_no) {
                if (!web->take(*b))
                    break;
            }
        }
        link.rx_release();
    }
    service_flash();
    console.pump();
    if (web != nullptr)
        web->service();
}

void WifiProvider::set_wifi_op_mode(u8 op_mode)
{
    u16 status = 0;
    u8 ok = locked([&] { return M8266WIFI_SPI_Set_Opmode(op_mode, 1, &status); });
    if (ok == 0) {
        module_error("set opmode", status);
    } else if (op_mode == 1) {
        printk("WiFi Access Point Disabled...\n");
    } else if (op_mode == 3) {
        printk("WiFi Access Point Enabled...\n");
    }
}

std::string WifiProvider::scan_wlans()
{

    u8 signals = 0;
    u16 status = 0;
    char ssid[32];
    u8 ssid_len = 0;
    u8 connection_status = 0;

    // Get current connected SSID
    {
        ModuleLock lock;
        M8266WIFI_SPI_Query_STA_Param(STA_PARAM_TYPE_SSID, (u8*)ssid, &ssid_len, &status);
        M8266WIFI_SPI_Get_STA_Connection_Status(&connection_status, &status);
    }

    ScannedSigs wlans[MAX_WLAN_SIGNALS];
    // Start scanning for WLAN signals (timeout=0 returns 0 with 0x28/0x26 while scanning)
    u8 started = locked([&] {
        return M8266WIFI_SPI_STA_Scan_Signals(wlans, MAX_WLAN_SIGNALS, 0xff, 0, &status);
    });
    if (!started && (status & 0xff) != 0x28 && (status & 0xff) != 0x26)
        return std::string();

    // Wait up to 10 s for scan to finish
    TickType_t start = xTaskGetTickCount();
    while (xTaskGetTickCount() - start < pdMS_TO_TICKS(10000)) {
        watchdog.alive();
        signals = locked([&] {
            return M8266WIFI_SPI_STA_Fetch_Last_Scanned_Signals(wlans, MAX_WLAN_SIGNALS, &status);
        });
        if (signals == 0) {
            if ((status & 0xff) == 0x26) {
                M8266HostIf_delay_ms(50);
                continue;
            }
            return std::string();
        } else {
            // Prepare data for public request
            size_t n;
            std::string str;
            std::string ssid_str;
            char buf[10];
            for (int i = 0; i < signals; i++) {
                ssid_str = "";
                for (size_t j = 0; j < strlen(wlans[i].ssid); j++) {
                    ssid_str += wlans[i].ssid[j] == ' ' ? 0x01 : wlans[i].ssid[j];
                }
                ssid_str.append(",");
                // Ignore duplicate SSIDs
                if (str.find(ssid_str) != std::string::npos) {
                    continue;
                }
                str.append(ssid_str);
                str.append(wlans[i].authmode == 0 ? "0" : "1");
                str.append(",");
                n = snprintf(buf, sizeof(buf), "%d", wlans[i].rssi);
                if (n > sizeof(buf))
                    n = sizeof(buf);

                str.append(buf, n);
                str.append(",");
                if (strncmp(ssid, wlans[i].ssid, ssid_len <= 32 ? ssid_len : 32) == 0
                    && connection_status == 5) {
                    str.append("1\n");
                } else {
                    str.append("0\n");
                }
            }
            return str;
        }
    }
    return std::string();
}

void WifiProvider::connect_ap(struct ap_conn_info *s)
{
    u16 status = 0;
    u8 connection_status = 0;

    s->has_error = false;
    s->ip_address[0] = '\0';
    if (s->disconnect) {
        sta_user_disconnected = true;
        u8 ok = locked([&] { return M8266WIFI_SPI_STA_DisConnect_Ap(&status); });
        if (ok == 0) {
            s->has_error = true;
            snprintf(s->error_info, sizeof(s->error_info), "Disconnect error!");
        }
        return;
    }
    sta_user_disconnected = false;
    sta_down_ticks = 0;

    if (!locked([&] {
        return M8266WIFI_SPI_STA_Connect_Ap((u8*)s->ssid, (u8*)s->password, 1, 0, &status);
    })) {
        s->has_error = true;
        snprintf(s->error_info, sizeof(s->error_info), "Connect command failed (0x%04x)!", status);
        return;
    }

    TickType_t start = xTaskGetTickCount();
    while (true) {
        watchdog.alive();
        TickType_t elapsed = xTaskGetTickCount() - start;
        if (elapsed >= pdMS_TO_TICKS(20000)) {
            s->has_error = true;
            snprintf(s->error_info, sizeof(s->error_info), "Connection timed out!");
            return;
        }
        if (!locked([&] {
            return M8266WIFI_SPI_Get_STA_Connection_Status(&connection_status, &status);
        })) {
            s->has_error = true;
            snprintf(s->error_info, sizeof(s->error_info), "Status query failed!");
            return;
        }
        // 1 = connecting; 0, early 3 ("not found"), and early 2 (old fw < 1.2.0-A) are transient
        if (connection_status == 1 || connection_status == 0
            || (connection_status == 3 && elapsed < pdMS_TO_TICKS(2000))
            || (connection_status == 2 && elapsed < pdMS_TO_TICKS(5000))) {
            M8266HostIf_delay_ms(100);
            continue;
        }
        if (connection_status == 5)
            break;

        s->has_error = true;
        if (connection_status == 2)
            snprintf(s->error_info, sizeof(s->error_info), "WiFi password incorrect!");
        else if (connection_status == 3)
            snprintf(s->error_info, sizeof(s->error_info), "WiFi SSID not found: %s!", s->ssid);
        else
            snprintf(s->error_info, sizeof(s->error_info), "Connection failed (%u)!", connection_status);
        return;
    }

    ModuleLock lock;
    M8266WIFI_SPI_Get_STA_IP_Addr(s->ip_address, &status);
}

bool WifiProvider::config_ap(AP_PARAM_TYPE type, const void* value, u8 len, const char* what)
{
    u16 status = 0;
    u8* raw = static_cast<u8*>(const_cast<void*>(value));
    u8 ok = locked([&] { return M8266WIFI_SPI_Config_AP_Param(type, raw, len, 1, &status); });
    if (!ok)
        module_error(what, status);

    return ok;
}

void WifiProvider::set_ap_channel(uint8_t channel)
{
    if (config_ap(AP_PARAM_TYPE_CHANNEL, &channel, 1, "set AP channel"))
        printk("WiFi AP Channel changed to %d\n", channel);
}

void WifiProvider::set_ap_ssid(const char *ssid)
{
    if (config_ap(AP_PARAM_TYPE_SSID, ssid, strlen(ssid), "set AP SSID"))
        printk("WiFi AP SSID changed to %s\n", ssid);
}

void WifiProvider::set_ap_password(const char *password)
{
    u16 status = 0;
    u8 op_mode;
    if (!locked([&] { return M8266WIFI_SPI_Get_Opmode(&op_mode, &status); })) {
        module_error("opmode query", status);
        return;
    }

    if (op_mode != 3) {
        printk("WiFi cannot set password when not in AP mode!\n");
        return;
    }

    u8 authmode = strlen(password) == 0 ? 0 : 4;
    if (config_ap(AP_PARAM_TYPE_PASSWORD, password, strlen(password), "set AP password"))
        printk("WiFi AP Password changed to %s\n", password);

    config_ap(AP_PARAM_TYPE_AUTHMODE, &authmode, 1, "set AP authmode");
}

void WifiProvider::set_ap_enabled(bool on)
{
    if (on) {
        set_wifi_op_mode(3);
    } else {
        set_wifi_op_mode(1);
    }
}

void WifiProvider::query_wifi_status()
{
    u16 status = 0;
    u32 esp8266_id;
    u8 flash_size;
    char fw_ver[24] = "";
    printk("M8266WIFI_SPI_Get_Module_Info...\n");
    u8 ok = locked([&] {
        return M8266WIFI_SPI_Get_Module_Info(&esp8266_id, &flash_size, fw_ver, &status);
    });
    if (ok == 0) {
        module_error("module info", status);
    } else {
        printk("esp8266_id:%ld, flash_size:%d, fw_ver:%s!\n", esp8266_id, flash_size, fw_ver);
    }
}

void WifiProvider::ensure_links()
{
    u16 status = 0;
    if (!console_ready)
        console_ready = setup_tcp_server(tcp_link_no, tcp_port, MAX_SESSIONS);
    if (!beacon_ready) {
        beacon_ready = locked([&] {
            return M8266WIFI_SPI_Setup_Connection(0, udp_recv_port,
                const_cast<char*>("192.168.4.255"), 0, udp_link_no, 3, &status);
        });
        if (!beacon_ready)
            module_error("beacon link setup", status);
    }
    if (web != nullptr && !web_ready)
        web_ready = setup_tcp_server(web_link_no, web_port, web_max_clients);

    auto query_ap = [&](AP_PARAM_TYPE type, char* dst, const char* what) {
        if (dst[0] != '\0')
            return;
        u16 st = 0;
        u8 len = 0;
        if (!locked([&] { return M8266WIFI_SPI_Query_AP_Param(type, (u8*)dst, &len, &st); })) {
            dst[0] = '\0';
            module_error(what, st);
        }
    };
    query_ap(AP_PARAM_TYPE_IP_ADDR, ap_address, "AP address query");
    query_ap(AP_PARAM_TYPE_NETMASK_ADDR, ap_netmask, "AP netmask query");
}

void WifiProvider::init_wifi_module()
{
    wifi_init_ok = console_ready = beacon_ready = web_ready = false;
    ap_address[0] = ap_netmask[0] = '\0';
    spi_fail_streak = retry_ticks = sta_down_ticks = 0;
    sta_user_disconnected = false;

    u16 host_st = 0;
    bool host_ok = true;
    watchdog.alive();
    {
        ModuleLock lock;
        if (!M8266WIFI_Module_Init_Via_SPI()) {
            printk("error:wifi module init failed\n");
            return;
        }
        // the router gets this name by DHCP, from the module's next lease on
        host_ok = M8266WIFI_SPI_Set_STA_Hostname(this->machine_name, &host_st) != 0;
    }
    if (!host_ok)
        module_error("set hostname", host_st);
    watchdog.alive();

    wifi_init_ok = true;
    retry_interval = 10;
    if (!link.running())
        link.start(tcp_link_no, data_pin);
    for (unsigned attempt = 0; attempt < 3; ++attempt) {
        ensure_links();
        if (links_ready())
            break;
        if (attempt < 2)
            M8266HostIf_delay_ms(500);
    }
}

// The vendor's reset, about 800 ms: nCS (also the ESP8266's GPIO15 boot strap) is held low
// through it, the module samples its boot straps for at least 18 ms after nRESET rises, and
// needs about 500 ms more to boot. The margins are the vendor's, for slow board GPIOs.
void WifiProvider::M8266WIFI_Module_Hardware_Reset(void)
{
    M8266HostIf_Set_SPI_nCS_Pin(0);
    M8266HostIf_delay_ms(2);
    M8266HostIf_Set_nRESET_Pin(0);
    M8266HostIf_delay_ms(10);
    M8266HostIf_Set_nRESET_Pin(1);
    M8266HostIf_delay_ms(300);
    M8266HostIf_Set_SPI_nCS_Pin(1);
    M8266HostIf_delay_ms(600);
}

u8 WifiProvider::M8266WIFI_Module_Init_Via_SPI()
{
    u16 status = 0;
    // Try 25/30 MHz (CPHA=1) first, then step down to slower CPHA=0 dividers; hardware-reset
    // before each attempt so the module is always back in its post-reset CPHA=0 state.
    static const u32 k_prescalers[] = { 4, 6, 8 };

    for (u32 prescaler : k_prescalers) {
        watchdog.alive();
        M8266HostIf_Init();
        M8266WIFI_Module_Hardware_Reset();
        M8266HostIf_SPI_SetSpeed(prescaler);
        M8266HostIf_delay_ms(1);
        if (M8266HostIf_SPI_Select((uint32_t)M8266WIFI_INTERFACE_SPI, SystemCoreClock / prescaler,
                                   &status) == 0) {
            module_error("SPI select", status);
            continue;
        }

        u8 byte;
        if (M8266WIFI_SPI_Interface_Communication_OK(&byte) == 0) {
            printk("error:wifi SPI test failed (div %lu)\n", (unsigned long)prescaler);
            continue;
        }

        const int tries = 2000;
        int passed = M8266WIFI_SPI_Interface_Communication_Stress_Test(tries);
        if (passed < tries && tries - passed > 2) {
            printk("error:wifi SPI stress test failed (div %lu, %d/%d)\n",
                   (unsigned long)prescaler, passed, tries);
            continue;
        }

        if (M8266WIFI_SPI_Set_Tx_Max_Power(68, &status) == 0) {
            module_error("set TX power", status);
            continue;
        }
        return 1;
    }

    return 0;
}

/* API */

// A TCP server on link_no: the window before any client connects (a connection keeps the
// window its server had, and the default of 2 segments makes an upload wait for every ACK),
// its client limit and idle timeout.
bool WifiProvider::setup_tcp_server(u8 link_no, u16 port, u8 max_clients)
{
    u16 status = 0;
    u8 ok = locked([&] {
        return M8266WIFI_SPI_Setup_Connection(2, port, const_cast<char*>("0.0.0.0"), 0, link_no,
                                              3, &status);
    });
    if (ok == 0) {
        module_error("TCP server setup", status);
        return false;
    }
    ok = locked([&] {
        return M8266WIFI_SPI_Config_Tcp_Window_num(link_no, WIFI_TCP_WINDOW, &status);
    });
    if (ok == 0)
        module_error("TCP server window", status);

    ok = locked([&] {
        return M8266WIFI_SPI_Config_Max_Clients_Allowed_To_A_Tcp_Server(link_no, max_clients,
                                                                        &status);
    });
    if (ok == 0)
        module_error("TCP server max clients", status);

    ok = locked([&] {
        return M8266WIFI_SPI_Set_TcpServer_Auto_Discon_Timeout(link_no, tcp_timeout_s, &status);
    });
    if (ok == 0)
        module_error("TCP server timeout", status);

    return true;
}

bool WifiProvider::add_http(WebServer* w, uint16_t port, uint8_t max_clients)
{
    if (!wifi_enabled)
        return false;

    web = w;
    web_port = port;
    web_max_clients = max_clients;
    w->attach(&link, web_link_no);
    if (wifi_init_ok)
        ensure_links();
    return true;
}
