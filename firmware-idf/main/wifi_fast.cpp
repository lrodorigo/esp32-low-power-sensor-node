#include "wifi_fast.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <ctime>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_netif_net_stack.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "lwip/dhcp.h"
#include "lwip/etharp.h"
#include "lwip/inet.h"
#include "lwip/netif.h"
#include "lwip/tcpip.h"
#include "mbedtls/md.h"
#include "mbedtls/pkcs5.h"
#include "nvs_flash.h"

namespace wifi_fast {

namespace {

constexpr const char *kTag = "wifi_fast";
constexpr uint32_t kRtcCacheMagic         = 0xC6FA5705UL;
constexpr uint32_t kFallbackLeaseRenewSec = 3600U;
constexpr uint32_t kFastConnectTimeoutMs  = 700U;
constexpr uint32_t kFallbackTimeoutMs     = 4000U;
constexpr uint32_t kDhcpTimeoutMs         = 9000U;
constexpr int8_t   kMinRssiDbm            = -85;
constexpr EventBits_t kBitStaConnected    = BIT0;
constexpr EventBits_t kBitGotIp           = BIT1;
constexpr EventBits_t kBitStaFail         = BIT2;

using MacAddr = std::array<uint8_t, 6>;

struct RtcCache {
    uint32_t magic;
    uint32_t boot_count;
    uint32_t consecutive_fails;
    bool discovery_sent;
    FailReason last_fail_reason;
    uint32_t last_fail_count;
    uint32_t last_fail_ms;

    bool has_ap;
    MacAddr bssid;
    uint8_t channel;

    bool has_pmk;
    std::array<char, 64> pmk_hex;

    bool has_ip;
    esp_netif_ip_info_t ip_info;
    int64_t lease_renew_at_s; // Real RTC timestamp (seconds) for RFC 2131 T1 DHCP renewal

    bool has_gw_mac;
    MacAddr gw_mac;

    bool has_peer_mac;
    uint32_t peer_ip_be;
    MacAddr peer_mac;
};

RTC_DATA_ATTR RtcCache s_rtc{};

EventGroupHandle_t s_ev = nullptr;
esp_netif_t *s_sta_netif = nullptr;
int s_disconnect_count = 0;
bool s_using_cached_ip = false;
bool s_suppress_events = false;

void ensure_rtc_init() {
    if (s_rtc.magic != kRtcCacheMagic) {
        std::memset(&s_rtc, 0, sizeof(s_rtc));
        s_rtc.magic = kRtcCacheMagic;
    }
}

uint32_t parse_ipv4_be(std::string_view ip) {
    if (ip.empty() || ip.size() >= 16) return IPADDR_NONE;
    std::array<char, 16> tmp{};
    std::memcpy(tmp.data(), ip.data(), ip.size());
    return ipaddr_addr(tmp.data());
}

void compute_pmk_hex(std::string_view ssid, std::string_view password) {
    std::array<uint8_t, 32> pmk{};
    const int ret = mbedtls_pkcs5_pbkdf2_hmac_ext(
        MBEDTLS_MD_SHA1,
        reinterpret_cast<const unsigned char *>(password.data()), password.size(),
        reinterpret_cast<const unsigned char *>(ssid.data()), ssid.size(),
        4096, pmk.size(), pmk.data());

    if (ret == 0) {
        constexpr std::string_view kHex = "0123456789abcdef";
        for (std::size_t i = 0; i < pmk.size(); ++i) {
            s_rtc.pmk_hex[i * 2]     = kHex[(pmk[i] >> 4) & 0x0F];
            s_rtc.pmk_hex[i * 2 + 1] = kHex[pmk[i] & 0x0F];
        }
        s_rtc.has_pmk = true;
    } else {
        ESP_LOGW(kTag, "PBKDF2 PMK derivation failed (%d)", ret);
        s_rtc.has_pmk = false;
    }
}

// Read actual DHCP T1 renewal (or T0/2) duration from lwIP's DHCP client state.
uint32_t read_dhcp_renew_sec() {
    if (!s_sta_netif) return kFallbackLeaseRenewSec;
    auto *lwip_netif = static_cast<struct netif *>(esp_netif_get_netif_impl(s_sta_netif));
    if (!lwip_netif) return kFallbackLeaseRenewSec;

    uint32_t t1 = 0;
    uint32_t t0 = 0;
    LOCK_TCPIP_CORE();
    if (const struct dhcp *d = netif_dhcp_data(lwip_netif); d != nullptr) {
        t1 = d->offered_t1_renew;
        t0 = d->offered_t0_lease;
    }
    UNLOCK_TCPIP_CORE();

    if (t1 > 0) return t1;
    if (t0 > 0) return t0 / 2;
    return kFallbackLeaseRenewSec;
}

bool inject_static_arp(uint32_t ip_be, const MacAddr &mac) {
#if ETHARP_SUPPORT_STATIC_ENTRIES
    ip4_addr_t ip4{ip_be};
    eth_addr eth{};
    std::memcpy(eth.addr, mac.data(), mac.size());
    LOCK_TCPIP_CORE();
    const err_t err = etharp_add_static_entry(&ip4, &eth);
    UNLOCK_TCPIP_CORE();
    return err == ERR_OK;
#else
    (void)ip_be;
    (void)mac;
    return false;
#endif
}

bool lookup_arp_mac(uint32_t ip_be, MacAddr &mac_out) {
    if (!s_sta_netif) return false;
    auto *lwip_netif = static_cast<struct netif *>(esp_netif_get_netif_impl(s_sta_netif));
    if (!lwip_netif) return false;

    ip4_addr_t ip4{ip_be};
    eth_addr *eth_ret = nullptr;
    const ip4_addr_t *ip_ret = nullptr;

    LOCK_TCPIP_CORE();
    const ssize_t idx = etharp_find_addr(lwip_netif, &ip4, &eth_ret, &ip_ret);
    const bool found = (idx >= 0 && eth_ret != nullptr);
    if (found) {
        std::memcpy(mac_out.data(), eth_ret->addr, mac_out.size());
    }
    UNLOCK_TCPIP_CORE();
    return found;
}

void wifi_event_handler(void *, esp_event_base_t base, int32_t id, void *data) {
    if (s_suppress_events) return;
    if (base == WIFI_EVENT) {
        if (id == WIFI_EVENT_STA_START) {
            esp_wifi_connect();
        } else if (id == WIFI_EVENT_STA_CONNECTED) {
            xEventGroupSetBits(s_ev, kBitStaConnected);
        } else if (id == WIFI_EVENT_STA_DISCONNECTED) {
            if (++s_disconnect_count <= 1) {
                esp_wifi_connect();
            } else {
                xEventGroupSetBits(s_ev, kBitStaFail);
            }
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        if (!s_using_cached_ip) {
            // Fresh DHCP lease obtained: invalidate static ARP if IP/gw/netmask changed.
            auto *ev = static_cast<ip_event_got_ip_t *>(data);
            if (!s_rtc.has_ip ||
                ev->ip_info.ip.addr != s_rtc.ip_info.ip.addr ||
                ev->ip_info.gw.addr != s_rtc.ip_info.gw.addr ||
                ev->ip_info.netmask.addr != s_rtc.ip_info.netmask.addr) {
                s_rtc.has_gw_mac = false;
                s_rtc.has_peer_mac = false;
            }
            s_rtc.ip_info = ev->ip_info;
            s_rtc.has_ip = true;
            const uint32_t renew_sec = read_dhcp_renew_sec();
            s_rtc.lease_renew_at_s = static_cast<int64_t>(std::time(nullptr)) + renew_sec;
        }
        xEventGroupSetBits(s_ev, kBitGotIp);
    }
}

} // namespace

uint32_t next_boot_count() {
    ensure_rtc_init();
    return ++s_rtc.boot_count;
}

esp_err_t connect(std::string_view ssid, std::string_view password,
                  std::string_view target_ip, Stats &stats) {
    ensure_rtc_init();
    const int64_t t0 = esp_timer_get_time();

    stats = Stats{};
    stats.boot_count = s_rtc.boot_count;
    stats.is_warm_boot = (s_rtc.boot_count > 1);

    // NVS is required for ESP_PHY_CALIBRATION_AND_DATA_STORAGE.
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_err);

    // Derive WPA2 PMK once on cold boot and keep it in RTC memory.
    if (!s_rtc.has_pmk && !password.empty() && password.size() < 64) {
        compute_pmk_hex(ssid, password);
    }

    s_ev = xEventGroupCreate();
    s_disconnect_count = 0;

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    s_sta_netif = esp_netif_create_default_wifi_sta();

    const int64_t now_s = static_cast<int64_t>(std::time(nullptr));
    s_using_cached_ip = (s_rtc.has_ip && now_s < s_rtc.lease_renew_at_s);
    if (s_using_cached_ip) {
        esp_netif_dhcpc_stop(s_sta_netif);
        esp_netif_set_ip_info(s_sta_netif, &s_rtc.ip_info);
        stats.used_cached_ip = true;
    }

    wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init_cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, nullptr, nullptr));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, nullptr, nullptr));

    wifi_config_t wifi_cfg{};
    const std::size_t ssid_len = std::min(ssid.size(), sizeof(wifi_cfg.sta.ssid) - 1);
    std::memcpy(wifi_cfg.sta.ssid, ssid.data(), ssid_len);

    if (s_rtc.has_pmk) {
        // Exact 64 hex chars -> wpa_supplicant uses raw PMK directly and skips PBKDF2.
        std::memcpy(wifi_cfg.sta.password, s_rtc.pmk_hex.data(), s_rtc.pmk_hex.size());
    } else {
        const std::size_t pass_len = std::min(password.size(), sizeof(wifi_cfg.sta.password) - 1);
        std::memcpy(wifi_cfg.sta.password, password.data(), pass_len);
    }
    wifi_cfg.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    wifi_cfg.sta.threshold.rssi = kMinRssiDbm; // Ignore unusable weak APs to save battery

    const bool use_cached_ap = s_rtc.has_ap;
    if (use_cached_ap) {
        wifi_cfg.sta.bssid_set = true;
        std::memcpy(wifi_cfg.sta.bssid, s_rtc.bssid.data(), s_rtc.bssid.size());
        wifi_cfg.sta.channel = s_rtc.channel;
        wifi_cfg.sta.scan_method = WIFI_FAST_SCAN;
    } else {
        // Cold boot: scan all channels and pick the AP with strongest RSSI.
        wifi_cfg.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
        wifi_cfg.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
    }

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_start());

    // Always wait for kBitGotIp: with DHCP stopped, esp_netif emits it locally once link is up.
    // When DHCP is required (!s_using_cached_ip, e.g. cold boot or T1 renewal), allow kDhcpTimeoutMs
    // even when using cached BSSID/channel so slow router DHCP never times out prematurely.
    const uint32_t timeout_ms = !s_using_cached_ip
                                    ? kDhcpTimeoutMs
                                    : (use_cached_ap ? kFastConnectTimeoutMs : kFallbackTimeoutMs);
    EventBits_t got = xEventGroupWaitBits(s_ev, kBitGotIp | kBitStaFail, pdFALSE, pdFALSE,
                                          pdMS_TO_TICKS(timeout_ms));

    // Fallback: stop Wi-Fi synchronously to drain any stale DISCONNECTED events before full scan.
    if (!(got & kBitGotIp) && use_cached_ap) {
        s_rtc.has_ap = false;
        s_suppress_events = true;
        esp_wifi_stop();

        wifi_cfg.sta.bssid_set = false;
        wifi_cfg.sta.channel = 0;
        wifi_cfg.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
        wifi_cfg.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg));

        xEventGroupClearBits(s_ev, kBitStaConnected | kBitGotIp | kBitStaFail);
        s_disconnect_count = 0;
        s_suppress_events = false;
        ESP_ERROR_CHECK(esp_wifi_start());

        const uint32_t fb_timeout_ms = s_using_cached_ip ? kFallbackTimeoutMs : kDhcpTimeoutMs;
        got = xEventGroupWaitBits(s_ev, kBitGotIp | kBitStaFail, pdFALSE, pdFALSE,
                                  pdMS_TO_TICKS(fb_timeout_ms));
    }

    if (!(got & kBitGotIp)) {
        stats.fail_reason = FailReason::WifiTimeout;
        stats.connect_ms = (esp_timer_get_time() - t0) / 1000;
        return ESP_FAIL;
    }

    wifi_ap_record_t ap_info{};
    if (esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK) {
        if (ap_info.rssi < kMinRssiDbm) {
            // Link degraded below threshold after association; abort cleanly rather than burning retries.
            stats.rssi = ap_info.rssi;
            stats.channel = ap_info.primary;
            stats.fail_reason = FailReason::WifiLowRssi;
            stats.connect_ms = (esp_timer_get_time() - t0) / 1000;
            return ESP_FAIL;
        }
        if (s_rtc.has_ap && std::memcmp(s_rtc.bssid.data(), ap_info.bssid, s_rtc.bssid.size()) != 0) {
            // Roamed to a different AP/BSSID: drop cached static ARP entries so they refresh cleanly.
            s_rtc.has_gw_mac = false;
            s_rtc.has_peer_mac = false;
        }
        std::memcpy(s_rtc.bssid.data(), ap_info.bssid, s_rtc.bssid.size());
        s_rtc.channel = ap_info.primary;
        s_rtc.has_ap = true;
        stats.rssi = ap_info.rssi;
        stats.channel = ap_info.primary;
    }

    bool arp_ok = false;
    if (s_rtc.has_gw_mac) {
        arp_ok |= inject_static_arp(s_rtc.ip_info.gw.addr, s_rtc.gw_mac);
    }
    if (!target_ip.empty() && s_rtc.has_peer_mac) {
        const uint32_t target_be = parse_ipv4_be(target_ip);
        if (target_be == s_rtc.peer_ip_be) {
            arp_ok |= inject_static_arp(s_rtc.peer_ip_be, s_rtc.peer_mac);
        }
    }
    stats.used_cached_arp = arp_ok;
    stats.lease_rem_s = std::max<int64_t>(0, s_rtc.lease_renew_at_s - static_cast<int64_t>(std::time(nullptr)));
    stats.connect_ms = (esp_timer_get_time() - t0) / 1000;
    return ESP_OK;
}

void cache_arp(std::string_view target_ip) {
    if (!s_rtc.has_gw_mac && s_rtc.has_ip) {
        if (lookup_arp_mac(s_rtc.ip_info.gw.addr, s_rtc.gw_mac)) {
            s_rtc.has_gw_mac = true;
        }
    }
    if (!target_ip.empty()) {
        const uint32_t target_be = parse_ipv4_be(target_ip);
        if (target_be != IPADDR_NONE && (!s_rtc.has_peer_mac || s_rtc.peer_ip_be != target_be)) {
            if (lookup_arp_mac(target_be, s_rtc.peer_mac)) {
                s_rtc.peer_ip_be = target_be;
                s_rtc.has_peer_mac = true;
            }
        }
    }
}

void invalidate_ip_cache() {
    s_rtc.has_ip = false;
    s_rtc.lease_renew_at_s = 0;
    s_rtc.has_gw_mac = false;
    s_rtc.has_peer_mac = false;
}

void reset_all_cache() {
    std::memset(&s_rtc, 0, sizeof(s_rtc));
}

bool is_discovery_sent() {
    ensure_rtc_init();
    return s_rtc.discovery_sent;
}

void mark_discovery_sent() {
    ensure_rtc_init();
    s_rtc.discovery_sent = true;
}

void clear_discovery_sent() {
    ensure_rtc_init();
    s_rtc.discovery_sent = false;
}

void reset_backoff() {
    ensure_rtc_init();
    s_rtc.consecutive_fails = 0;
}

bool has_pending_backoff() {
    ensure_rtc_init();
    return s_rtc.consecutive_fails > 0;
}

uint32_t record_cycle_result(bool ok, bool used_cached_ip, FailReason reason, uint32_t attempt_ms) {
    ensure_rtc_init();
    if (ok) {
        s_rtc.consecutive_fails = 0;
        return 0;
    }
    ++s_rtc.consecutive_fails;
    s_rtc.last_fail_reason = reason;
    s_rtc.last_fail_count = s_rtc.consecutive_fails;
    s_rtc.last_fail_ms = attempt_ms;
    // Only invalidate IP/ARP cache after 2 consecutive failures so a transient broker restart
    // doesn't trigger an unnecessary DHCP cycle.
    if (used_cached_ip && s_rtc.consecutive_fails >= 2) {
        invalidate_ip_cache();
    }
    return s_rtc.consecutive_fails;
}

std::string format_last_fail() {
    ensure_rtc_init();
    if (s_rtc.last_fail_reason == FailReason::None) {
        return "none";
    }
    std::string_view tag = "err";
    switch (s_rtc.last_fail_reason) {
        case FailReason::WifiTimeout: tag = "wifi"; break;
        case FailReason::WifiLowRssi: tag = "rssi"; break;
        case FailReason::MqttError:   tag = "mqtt"; break;
        case FailReason::OtaError:    tag = "ota"; break;
        default: break;
    }
    std::string out(tag);
    out += " x";
    out += std::to_string(s_rtc.last_fail_count);
    out += " (";
    out += std::to_string(s_rtc.last_fail_ms);
    out += "ms)";
    return out;
}

void clear_last_fail() {
    ensure_rtc_init();
    s_rtc.last_fail_reason = FailReason::None;
    s_rtc.last_fail_count = 0;
    s_rtc.last_fail_ms = 0;
}

uint32_t compute_backoff_sleep_sec(uint32_t base_sec, uint32_t consecutive_fails) {
    switch (consecutive_fails) {
        case 0:  return base_sec;
        case 1:  return 60U;   // 1 min
        case 2:  return 300U;  // 5 min
        case 3:  return 900U;  // 15 min
        default: return 1800U; // 30 min hard cap
    }
}

void stop() {
    s_suppress_events = true;
    esp_wifi_disconnect();
    esp_wifi_stop();
}

} // namespace wifi_fast
