/*
 * WifiProvider.h
 *
 *  Created on: 2020年6月10日
 *      Author: josh
 */

#ifndef WIFIPROVIDER_H_
#define WIFIPROVIDER_H_

#include <string>

#include "Module.h"
#include "SoftTimer.h"
#include "StreamOutput.h"
#include "libs/McodeRegistry.h"
#include "SimpleShell.h"

#include "M8266WIFIDrv.h"
#include "WifiLink.h"
#include "modules/communication/ConsoleServer.h"

#define MAX_WLAN_SIGNALS 8
#define WIFI_TCP_WINDOW 8                // the console server's receive window, in segments

class Gcode;
class WebServer;

// A network to join, and how joining it went (the wlan shell command).
struct ap_conn_info {
    char ssid[32];
    char password[64];
    char ip_address[16];
    bool has_error;
    char error_info[64];
    bool disconnect;
};

// The M8266 module: its setup, the networks it joins or offers, the console server on its
// TCP link and the TCP servers other modules ask for. The wifi task (WifiLink) moves the bytes;
// the console server (ConsoleServer) holds the console clients.
class WifiProvider : public Module
{
public:
    std::string scan_wlans();
    void connect_ap(struct ap_conn_info *s);
    void set_ap_channel(uint8_t channel);
    void set_ap_ssid(const char *ssid);
    void set_ap_password(const char *password);
    void set_ap_enabled(bool on);
    void on_module_loaded();
    void service();
    void configure(const void *cfg);

    // a TCP server on its own link for the web server, fed from service(); false: no wifi
    bool add_http(WebServer* web, uint16_t port, uint8_t max_clients);

private:
    WifiLink link;
    ConsoleServer console;

    void on_beacon();
    SoftTimer beacon{"WifiBeacon", 1000, true, this, &WifiProvider::on_beacon};
    volatile bool beacon_due{false};
    void on_second_tick();
    void send_beacon(char* ip, char* netmask, u8 clients);

    void query_sta_param(Gcode *);
    void query_ap_param(Gcode *);
    bool config_ap(AP_PARAM_TYPE type, const void* value, u8 len, const char* what);
    void report_status(Gcode *);
    McodeRegistry::Mcode m482, m483, m489;

    static void shell(void* self, const char* cmd, std::string args, StreamOutput* stream);
    void sub_webserver(std::string args, StreamOutput* stream);
    void sub_tcp(std::string args, StreamOutput* stream);
    void sub_clients(std::string args, StreamOutput* stream);
    void sub_flashread(std::string args, StreamOutput* stream);
    void sub_flashwrite(std::string args, StreamOutput* stream);
    void sub_ota(std::string args, StreamOutput* stream);
    void sub_reset(std::string args, StreamOutput* stream);
    void sub_status(std::string args, StreamOutput* stream);
    void start_flash(bool write, std::string args, StreamOutput* stream);
    void service_flash();
    struct FlashTransfer;
    FlashTransfer* flash_transfer = nullptr;
    static const SimpleShell::Sub<WifiProvider> SUBS[];
    SimpleShell::RegisteredTable shell_table;

    u16 list_status = 0;                // the module's last client list: 0 or why it failed
    u8 list_count = 0;

    void set_wifi_op_mode(u8 op_mode);
    void M8266WIFI_Module_Hardware_Reset(void);
    u8 M8266WIFI_Module_Init_Via_SPI();
    void init_wifi_module();
    void ensure_links();
    bool links_ready() const { return console_ready && beacon_ready && (web == nullptr || web_ready); }
    void kick_sta_reconnect();
    void print_link_status(const char* prefix, StreamOutput* stream) const;
    void query_wifi_status();

    uint32_t ip_to_int(char* ip_addr);
    void int_to_ip(uint32_t i_ip, char *ip_addr);
    void get_broadcast_from_ip_and_netmask(char *broadcast_addr, char *ip_addr, char *netmask);

    bool setup_tcp_server(u8 link_no, u16 port, u8 max_clients);

    WebServer* web = nullptr;
    u8 web_link_no = 2;
    uint16_t web_port = 0;
    uint8_t web_max_clients = 0;
    mbed::InterruptIn* data_pin = nullptr;

    bool wifi_enabled = false;
    bool console_ready = false;
    bool beacon_ready = false;
    bool web_ready = false;
    bool sta_user_disconnected = false;
    uint8_t spi_fail_streak = 0;
    uint8_t retry_ticks = 0;
    uint8_t retry_interval = 10;
    uint8_t sta_down_ticks = 0;
    char ap_address[16];
    char ap_netmask[16];
    char sta_address[16];
    char sta_netmask[16];
    char machine_name[32];
    uint16_t tcp_port, udp_send_port, udp_recv_port, tcp_timeout_s;

    u8 tcp_link_no;
    u8 udp_link_no;
    bool wifi_init_ok;
};

#endif /* WIFIPROVIDER_H_ */

extern WifiProvider wifi_provider;
