#include "captive_portal.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdio>
#include <cstring>
#include <netinet/in.h>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

#include <ArduinoJson.h>

#include "board_pins.hpp"
#include "node_config.hpp"
#include "wifi_fast.hpp"

#include "driver/gpio.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

namespace captive_portal {

namespace {

constexpr const char *kTag = "portal";

std::atomic<bool> s_dns_stop{false};
std::atomic<bool> s_saved{false};
std::string s_node_label;

// Compact, offline, mobile-friendly provisioning page served from flash.
constexpr std::string_view kIndexHtml = R"HTML(<!doctype html>
<html lang="it"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32-C6 ULP Setup</title>
<link rel="icon" href="data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 44 44'%3E%3Crect width='44' height='44' rx='12' fill='%232563eb'/%3E%3Cpath d='M23.5 22.5L18.5 30h4l-2 6.5L26.5 28h-4z' fill='%23fff'/%3E%3C/svg%3E">
<style>
:root{color-scheme:light dark}
body{font-family:system-ui,-apple-system,sans-serif;max-width:440px;margin:0 auto;padding:16px;background:#111827;color:#f3f4f6}
.hdr{display:flex;align-items:center;gap:12px;margin-bottom:16px}
.logo{flex:0 0 44px;filter:drop-shadow(0 4px 10px rgba(37,99,235,.35))}
h1{font-size:1.2rem;margin:0;letter-spacing:-.01em}
.sub{color:#9ca3af;font-size:.82rem;margin:2px 0 0}
.card{background:#1f2937;border-radius:12px;padding:16px;margin-bottom:14px}
.ctitle{font-size:.8rem;font-weight:700;text-transform:uppercase;letter-spacing:.05em;color:#9ca3af;margin:0 0 10px}
label{display:block;font-size:.85rem;color:#d1d5db;margin:10px 0 4px}
input,select{width:100%;box-sizing:border-box;padding:10px;border-radius:8px;border:1px solid #374151;background:#111827;color:#f9fafb;font-size:.95rem}
input:disabled,select:disabled{opacity:.42;cursor:not-allowed}
.dim{opacity:.42}
.row{display:flex;gap:10px;align-items:center;padding:4px 0}
.row input[type=checkbox]{width:auto;transform:scale(1.2);accent-color:#10b981}
.row label{margin:0;cursor:pointer}
button{width:100%;padding:12px;border:0;border-radius:8px;font-size:1rem;font-weight:600;cursor:pointer;margin-top:12px;background:linear-gradient(135deg,#10b981,#2563eb);color:#fff}
button.sec{background:#374151;margin-top:6px;padding:8px;font-size:.85rem}
#msg{margin-top:10px;font-size:.9rem;text-align:center}
</style></head><body>
<div class="hdr">
  <svg class="logo" width="44" height="44" viewBox="0 0 44 44" fill="none" xmlns="http://www.w3.org/2000/svg">
    <defs><linearGradient id="g" x1="0" y1="0" x2="44" y2="44" gradientUnits="userSpaceOnUse"><stop stop-color="#10b981"/><stop offset="1" stop-color="#2563eb"/></linearGradient></defs>
    <rect width="44" height="44" rx="12" fill="url(#g)"/>
    <path d="M13 17a13 13 0 0 1 18 0" stroke="#fff" stroke-width="2.4" stroke-linecap="round" opacity=".55"/>
    <path d="M16.5 21a8 8 0 0 1 11 0" stroke="#fff" stroke-width="2.4" stroke-linecap="round" opacity=".88"/>
    <path d="M23.5 22.5L18.5 30H22.5L20.5 36.5L26.5 28H22.5Z" fill="#fff"/>
  </svg>
  <div>
    <h1>ESP32-C6 ULP Node</h1>
    <p class="sub" id="nid">Loading...</p>
  </div>
</div>
<div class="card">
  <div class="ctitle">Wi-Fi</div>
  <label>Wi-Fi Network</label>
  <select id="nets" onchange="if(this.value)document.getElementById('ssid').value=this.value">
    <option value="">Scanning...</option>
  </select>
  <button type="button" class="sec" onclick="scan()">Rescan Wi-Fi</button>
  <label>SSID</label><input id="ssid" maxlength="32" required>
  <label>Wi-Fi Password</label><input id="pass" type="password" maxlength="64" placeholder="Leave blank to keep existing">
</div>
<div class="card">
  <div class="ctitle">MQTT</div>
  <div class="row"><input id="mqtt_en" type="checkbox" checked><label for="mqtt_en">Enable MQTT</label></div>
  <label>MQTT Broker IP</label><input id="mqtt_ip" maxlength="39" placeholder="192.168.1.10">
  <label>MQTT Port</label><input id="mqtt_port" type="number" value="1883" min="1" max="65535">
  <label>MQTT Username (optional)</label><input id="mqtt_user" maxlength="32">
  <label>MQTT Password (optional)</label><input id="mqtt_pass" type="password" maxlength="64">
  <label>Topic Prefix</label><input id="prefix" maxlength="32" value="esp32c6">
</div>
<div class="card">
  <div class="ctitle">Temperatura / Umidità</div>
  <div class="row"><input id="en_th" type="checkbox" checked onchange="syncUi()"><label for="en_th">Abilita Sensore Temperatura/Umidità</label></div>
  <div id="th_blk">
    <div class="row" style="margin-top:4px"><input id="adapt_en" type="checkbox" checked onchange="syncUi()"><label for="adapt_en">Adaptive Sampling (T/RH variance)</label></div>
    <label id="sleep_lbl">Temperature/Humidity sampling (seconds)</label><input id="sleep_s" type="number" value="30" min="5" max="86400">
  </div>
</div>
<div class="card">
  <div class="ctitle">Altri Sensori</div>
  <div class="row"><input id="en_door" type="checkbox" checked onchange="syncUi()"><label for="en_door">Abilita Sensore Porta/Finestra</label></div>
  <div class="row"><input id="en_lux" type="checkbox" checked><label for="en_lux">Abilita Sensore Luminosità</label></div>
  <div class="row"><input id="en_shock" type="checkbox" checked onchange="syncUi()"><label for="en_shock">Abilita Sensore Urto/Vibrazione (LIS2DW12)</label></div>
  <label id="shock_lbl">Soglia Urto (mg, 30–3900)</label><input id="shock_mg" type="number" value="350" min="30" max="3900" step="10">
  <div class="row" style="margin-top:8px"><input id="en_tilt" type="checkbox" onchange="syncUi()"><label for="en_tilt">Abilita Inclinazione / Vasistas (Tilt)</label></div>
  <label id="tilt_lbl">Soglia Vasistas (gradi, 3–45)</label><input id="tilt_deg" type="number" value="8" min="3" max="45" step="1">
  <div class="row" id="vas_row" style="margin-top:4px"><input id="vas_door" type="checkbox" checked><label for="vas_door">Riporta finestra aperta su HA se vasistas</label></div>
  <div class="row" style="margin-top:8px"><input id="en_6d" type="checkbox" onchange="syncUi()"><label for="en_6d">Abilita Orientamento 6D (Wakeup rotazione)</label></div>
  <label id="sixd_lbl">Soglia 6D</label>
  <select id="sixd_idx">
    <option value="0">80°</option>
    <option value="1">70°</option>
    <option value="2" selected>60°</option>
    <option value="3">50°</option>
  </select>
</div>
<div class="card">
  <div class="ctitle">Nodo</div>
  <label>Friendly Name (Home Assistant)</label><input id="fname" maxlength="40" placeholder="e.g. Living Room">
  <label>Battery Chemistry (2xAA)</label>
  <select id="bat_type">
    <option value="0">2xAA Lithium (Li-FeS2)</option>
    <option value="1">2xAA Alkaline</option>
  </select>
  <label>Max Heartbeat Interval (seconds)</label><input id="max_int" type="number" value="900" min="60" max="86400">
  <div class="row" style="margin-top:8px"><input id="led" type="checkbox" checked><label for="led">LED blink on TX</label></div>
</div>
<button onclick="save()">Save &amp; Reboot</button>
<div id="msg"></div>
<script>
async function loadCfg(){
  const r=await fetch('/api/config');const c=await r.json();
  document.getElementById('nid').textContent='Node: '+c.node_id;
  document.getElementById('ssid').value=c.wifi_ssid||'';
  document.getElementById('mqtt_en').checked=!!c.mqtt_enabled;
  document.getElementById('mqtt_ip').value=c.mqtt_ip||'';
  document.getElementById('mqtt_port').value=c.mqtt_port||1883;
  document.getElementById('mqtt_user').value=c.mqtt_user||'';
  document.getElementById('prefix').value=c.topic_prefix||'esp32c6';
  document.getElementById('fname').value=c.friendly_name||'';
  document.getElementById('bat_type').value=String(c.battery_type||0);
  document.getElementById('sleep_s').value=c.sleep_sec||30;
  document.getElementById('adapt_en').checked=c.adaptive_enabled!==false;
  document.getElementById('max_int').value=c.max_interval_sec||900;
  document.getElementById('led').checked=!!c.led_blink;
  document.getElementById('en_door').checked=c.enable_door!==false;
  document.getElementById('en_lux').checked=c.enable_lux!==false;
  document.getElementById('en_th').checked=c.enable_temp_hum!==false;
  document.getElementById('en_shock').checked=c.enable_shock!==false;
  document.getElementById('shock_mg').value=c.shock_ths_mg||350;
  document.getElementById('en_tilt').checked=!!c.enable_tilt;
  document.getElementById('tilt_deg').value=c.tilt_ths_deg||8;
  document.getElementById('vas_door').checked=c.vasistas_opens_door!==false;
  document.getElementById('en_6d').checked=!!c.enable_6d;
  document.getElementById('sixd_idx').value=String(c.sixd_ths_idx!==undefined?c.sixd_ths_idx:2);
  syncUi();
}
function syncUi(){
  const th=document.getElementById('en_th').checked;
  const ad=document.getElementById('adapt_en');
  const sl=document.getElementById('sleep_s');
  const blk=document.getElementById('th_blk');
  const slbl=document.getElementById('sleep_lbl');
  ad.disabled=!th;
  sl.disabled=!th||ad.checked;
  blk.classList.toggle('dim',!th);
  slbl.classList.toggle('dim',th&&ad.checked);
  const sh=document.getElementById('en_shock').checked;
  document.getElementById('shock_mg').disabled=!sh;
  document.getElementById('shock_lbl').classList.toggle('dim',!sh);
  const tl=document.getElementById('en_tilt').checked;
  const dr=document.getElementById('en_door').checked;
  document.getElementById('tilt_deg').disabled=!tl;
  document.getElementById('tilt_lbl').classList.toggle('dim',!tl);
  document.getElementById('vas_door').disabled=!(tl&&dr);
  document.getElementById('vas_row').classList.toggle('dim',!(tl&&dr));
  const s6=document.getElementById('en_6d').checked;
  document.getElementById('sixd_idx').disabled=!s6;
  document.getElementById('sixd_lbl').classList.toggle('dim',!s6);
}
async function scan(){
  const sel=document.getElementById('nets');
  sel.innerHTML='<option value="">Scanning...</option>';
  try{
    const r=await fetch('/api/scan');const list=await r.json();
    sel.innerHTML='<option value="">-- Select network --</option>';
    list.forEach(n=>{
      const o=document.createElement('option');
      o.value=n.ssid;o.textContent=n.ssid+' ('+n.rssi+' dBm)';
      sel.appendChild(o);
    });
  }catch(e){sel.innerHTML='<option value="">Scan failed</option>';}
}
async function save(){
  const msg=document.getElementById('msg');
  const ssid=document.getElementById('ssid').value.trim();
  if(!ssid){msg.textContent='SSID is required.';return;}
  msg.textContent='Saving...';
  const body={
    wifi_ssid:ssid,
    wifi_pass:document.getElementById('pass').value,
    mqtt_enabled:document.getElementById('mqtt_en').checked,
    mqtt_ip:document.getElementById('mqtt_ip').value.trim(),
    mqtt_port:parseInt(document.getElementById('mqtt_port').value,10)||1883,
    mqtt_user:document.getElementById('mqtt_user').value.trim(),
    mqtt_pass:document.getElementById('mqtt_pass').value,
    topic_prefix:document.getElementById('prefix').value.trim()||'esp32c6',
    friendly_name:document.getElementById('fname').value.trim(),
    battery_type:parseInt(document.getElementById('bat_type').value,10)||0,
    sleep_sec:parseInt(document.getElementById('sleep_s').value,10)||30,
    adaptive_enabled:document.getElementById('adapt_en').checked,
    max_interval_sec:parseInt(document.getElementById('max_int').value,10)||900,
    led_blink:document.getElementById('led').checked,
    enable_door:document.getElementById('en_door').checked,
    enable_lux:document.getElementById('en_lux').checked,
    enable_temp_hum:document.getElementById('en_th').checked,
    enable_shock:document.getElementById('en_shock').checked,
    shock_ths_mg:parseInt(document.getElementById('shock_mg').value,10)||350,
    enable_tilt:document.getElementById('en_tilt').checked,
    tilt_ths_deg:parseInt(document.getElementById('tilt_deg').value,10)||8,
    vasistas_opens_door:document.getElementById('vas_door').checked,
    enable_6d:document.getElementById('en_6d').checked,
    sixd_ths_idx:parseInt(document.getElementById('sixd_idx').value,10)||0
  };
  const r=await fetch('/api/save',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
  msg.textContent=r.ok?'Saved! Rebooting node...':'Save failed.';
}
loadCfg();scan();
</script></body></html>)HTML";

// Minimal UDP DNS server on port 53: answers every A-record query with 192.168.4.1.
void dns_server_task(void *) {
    const int fd = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (fd < 0) {
        vTaskDelete(nullptr);
        return;
    }

    const timeval tv{0, 500'000}; // 500 ms receive timeout for clean shutdown
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    sockaddr_in bind_addr{};
    bind_addr.sin_family = AF_INET;
    bind_addr.sin_port = htons(53);
    bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    if (::bind(fd, reinterpret_cast<const sockaddr *>(&bind_addr), sizeof(bind_addr)) < 0) {
        ::close(fd);
        vTaskDelete(nullptr);
        return;
    }

    std::array<uint8_t, 512> buf{};
    while (!s_dns_stop.load()) {
        sockaddr_in src{};
        socklen_t src_len = sizeof(src);
        const ssize_t n = ::recvfrom(fd, buf.data(), buf.size() - 16, 0,
                                     reinterpret_cast<sockaddr *>(&src), &src_len);
        if (n < 12) continue;

        // Build DNS response in-place: copy query, set QR|AA|RA flags, 1 answer pointing to 192.168.4.1.
        buf[2] = 0x81; // QR=1, Opcode=0, RD=1
        buf[3] = 0x80; // RA=1, RCODE=0
        buf[6] = 0x00;
        buf[7] = 0x01; // ANCOUNT = 1
        buf[8] = 0x00;
        buf[9] = 0x00; // NSCOUNT = 0
        buf[10] = 0x00;
        buf[11] = 0x00; // ARCOUNT = 0

        constexpr std::array<uint8_t, 16> kAnswer{
            0xC0, 0x0C,             // Name pointer to offset 12
            0x00, 0x01,             // Type A
            0x00, 0x01,             // Class IN
            0x00, 0x00, 0x00, 0x3C, // TTL = 60 s
            0x00, 0x04,             // RDLENGTH = 4
            192, 168, 4, 1          // 192.168.4.1
        };
        std::memcpy(buf.data() + n, kAnswer.data(), kAnswer.size());
        ::sendto(fd, buf.data(), static_cast<std::size_t>(n) + kAnswer.size(), 0,
                 reinterpret_cast<const sockaddr *>(&src), src_len);
    }

    ::close(fd);
    vTaskDelete(nullptr);
}

esp_err_t handle_root(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, kIndexHtml.data(), static_cast<ssize_t>(kIndexHtml.size()));
}

esp_err_t handle_get_config(httpd_req_t *req) {
    const auto &c = node_config::load();
    JsonDocument doc;
    doc["node_id"]       = s_node_label;
    doc["wifi_ssid"]     = c.wifi_ssid;
    doc["mqtt_enabled"]  = c.mqtt_enabled;
    doc["mqtt_ip"]       = c.mqtt_ip;
    doc["mqtt_port"]     = c.mqtt_port;
    doc["mqtt_user"]     = c.mqtt_user;
    doc["topic_prefix"]  = c.topic_prefix;
    doc["friendly_name"]   = c.friendly_name;
    doc["battery_type"]    = static_cast<uint8_t>(c.battery_type);
    doc["sleep_sec"]       = c.sleep_sec;
    doc["led_blink"]       = c.led_blink;
    doc["enable_temp_hum"] = c.enable_temp_hum;
    doc["enable_lux"]      = c.enable_lux;
    doc["enable_door"]     = c.enable_door;
    doc["enable_shock"]     = c.enable_shock;
    doc["shock_ths_mg"]     = c.shock_ths_mg;
    doc["adaptive_enabled"] = c.adaptive_enabled;
    doc["max_interval_sec"] = c.max_interval_sec;
    doc["enable_tilt"]         = c.enable_tilt;
    doc["tilt_ths_deg"]        = c.tilt_ths_deg;
    doc["vasistas_opens_door"] = c.vasistas_opens_door;
    doc["enable_6d"]           = c.enable_6d;
    doc["sixd_ths_idx"]     = c.sixd_ths_idx;

    std::string out;
    out.reserve(512);
    serializeJson(doc, out);

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, out.data(), static_cast<ssize_t>(out.size()));
}

esp_err_t handle_scan(httpd_req_t *req) {
    wifi_scan_config_t scan_cfg{};
    scan_cfg.show_hidden = false;
    esp_wifi_scan_start(&scan_cfg, true);

    uint16_t count = 0;
    esp_wifi_scan_get_ap_num(&count);
    count = std::min<uint16_t>(count, 20);

    std::vector<wifi_ap_record_t> aps(count);
    if (count > 0) {
        esp_wifi_scan_get_ap_records(&count, aps.data());
    }

    std::sort(aps.begin(), aps.end(), [](const wifi_ap_record_t &a, const wifi_ap_record_t &b) {
        return a.rssi > b.rssi;
    });

    JsonDocument doc;
    JsonArray arr = doc.to<JsonArray>();
    std::vector<std::string> seen;
    seen.reserve(count);

    for (const auto &ap : aps) {
        std::string ssid(reinterpret_cast<const char *>(ap.ssid));
        if (ssid.empty()) continue;
        if (std::find(seen.begin(), seen.end(), ssid) != seen.end()) continue;
        seen.push_back(ssid);

        JsonObject obj = arr.add<JsonObject>();
        obj["ssid"] = ssid;
        obj["rssi"] = ap.rssi;
    }

    std::string out;
    out.reserve(512);
    serializeJson(doc, out);

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, out.data(), static_cast<ssize_t>(out.size()));
}

esp_err_t handle_save(httpd_req_t *req) {
    if (req->content_len <= 0 || req->content_len > 1536) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body size");
    }

    std::string body(static_cast<std::size_t>(req->content_len), '\0');
    int received = 0;
    while (received < req->content_len) {
        const int r = httpd_req_recv(req, body.data() + received, req->content_len - received);
        if (r <= 0) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Recv failed");
        received += r;
    }

    JsonDocument doc;
    if (deserializeJson(doc, body) != DeserializationError::Ok) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
    }

    const char *ssid = doc["wifi_ssid"] | "";
    if (ssid[0] == '\0') {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing SSID");
    }

    node_config::Config cfg = node_config::load();
    node_config::copy_str(cfg.wifi_ssid, ssid);

    // Keep existing password if the field was left blank when editing an already-configured node.
    const char *wpass = doc["wifi_pass"] | "";
    if (wpass[0] != '\0' || !cfg.configured) {
        node_config::copy_str(cfg.wifi_pass, wpass);
    }

    cfg.mqtt_enabled = doc["mqtt_enabled"] | true;
    node_config::copy_str(cfg.mqtt_ip, doc["mqtt_ip"] | "192.168.1.10");
    cfg.mqtt_port = doc["mqtt_port"] | static_cast<uint16_t>(1883);
    node_config::copy_str(cfg.mqtt_user, doc["mqtt_user"] | "");
    const char *mpass = doc["mqtt_pass"] | "";
    if (mpass[0] != '\0' || cfg.mqtt_user[0] == '\0') {
        node_config::copy_str(cfg.mqtt_pass, mpass);
    }
    node_config::copy_str(cfg.topic_prefix, doc["topic_prefix"] | "esp32c6");
    node_config::copy_str(cfg.friendly_name, doc["friendly_name"] | "");
    const uint8_t bat   = doc["battery_type"] | 0U;
    cfg.battery_type    = (bat == 1U) ? node_config::BatteryType::Alkaline : node_config::BatteryType::Lithium;
    cfg.sleep_sec       = doc["sleep_sec"] | 30U;
    cfg.led_blink       = doc["led_blink"] | true;
    cfg.enable_temp_hum = doc["enable_temp_hum"] | true;
    cfg.enable_lux      = doc["enable_lux"] | true;
    cfg.enable_door     = doc["enable_door"] | true;
    cfg.enable_shock     = doc["enable_shock"] | true;
    const uint16_t raw_shock_mg = doc["shock_ths_mg"] | static_cast<uint16_t>(350);
    cfg.shock_ths_mg     = std::clamp<uint16_t>(raw_shock_mg, 30U, 3900U);
    cfg.adaptive_enabled = doc["adaptive_enabled"] | true;
    const uint32_t raw_max_int = doc["max_interval_sec"] | 900U;
    cfg.max_interval_sec = std::clamp<uint32_t>(raw_max_int, 60U, 86400U);
    cfg.enable_tilt         = doc["enable_tilt"] | false;
    const uint8_t raw_tilt_deg = doc["tilt_ths_deg"] | static_cast<uint8_t>(8);
    cfg.tilt_ths_deg        = std::clamp<uint8_t>(raw_tilt_deg, 3U, 45U);
    cfg.vasistas_opens_door = doc["vasistas_opens_door"] | true;
    cfg.enable_6d           = doc["enable_6d"] | false;
    const uint8_t raw_6d_idx = doc["sixd_ths_idx"] | static_cast<uint8_t>(2);
    cfg.sixd_ths_idx     = (raw_6d_idx <= 3U) ? raw_6d_idx : 2U;

    if (node_config::save(cfg) != ESP_OK) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "NVS save failed");
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"ok\":true}");
    s_saved.store(true);
    return ESP_OK;
}

// Redirect any unknown path (Android/iOS/Windows captive portal probes) to http://192.168.4.1/
esp_err_t handle_404_redirect(httpd_req_t *req, httpd_err_code_t) {
    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", "http://192.168.4.1/");
    httpd_resp_send(req, nullptr, 0);
    return ESP_OK;
}

} // namespace

bool run(std::string_view mac_suffix_upper, uint32_t timeout_sec) {
    s_dns_stop.store(false);
    s_saved.store(false);
    s_node_label = std::string("ESP32C6-ULP-") + std::string(mac_suffix_upper);

    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_err);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init_cfg));

    wifi_config_t ap_cfg{};
    const std::size_t ssid_len = std::min(s_node_label.size(), sizeof(ap_cfg.ap.ssid) - 1);
    std::memcpy(ap_cfg.ap.ssid, s_node_label.data(), ssid_len);
    ap_cfg.ap.ssid_len = static_cast<uint8_t>(ssid_len);
    ap_cfg.ap.channel = 6;
    ap_cfg.ap.max_connection = 2;
    ap_cfg.ap.authmode = WIFI_AUTH_OPEN;

    // APSTA mode allows scanning nearby Wi-Fi networks while serving the SoftAP portal.
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    xTaskCreate(dns_server_task, "dns_hijack", 3072, nullptr, 5, nullptr);

    httpd_handle_t server = nullptr;
    httpd_config_t http_cfg = HTTPD_DEFAULT_CONFIG();
    http_cfg.max_uri_handlers = 8;
    http_cfg.lru_purge_enable = true;

    if (httpd_start(&server, &http_cfg) == ESP_OK) {
        const httpd_uri_t uri_root{"/", HTTP_GET, handle_root, nullptr};
        const httpd_uri_t uri_cfg{"/api/config", HTTP_GET, handle_get_config, nullptr};
        const httpd_uri_t uri_scan{"/api/scan", HTTP_GET, handle_scan, nullptr};
        const httpd_uri_t uri_save{"/api/save", HTTP_POST, handle_save, nullptr};
        httpd_register_uri_handler(server, &uri_root);
        httpd_register_uri_handler(server, &uri_cfg);
        httpd_register_uri_handler(server, &uri_scan);
        httpd_register_uri_handler(server, &uri_save);
        httpd_register_err_handler(server, HTTPD_404_NOT_FOUND, handle_404_redirect);
    }

    std::printf("[PORTAL] SoftAP '%s' active on http://192.168.4.1/ (timeout %lus)\n",
                s_node_label.c_str(), static_cast<unsigned long>(timeout_sec));
    std::fflush(stdout);

    // Blink LED while portal is active so user has clear visual feedback.
    gpio_config_t led_cfg{};
    led_cfg.pin_bit_mask = (1ULL << board::kPinLed);
    led_cfg.mode = GPIO_MODE_OUTPUT;
    led_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    led_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    led_cfg.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&led_cfg);

    const int64_t deadline_us = esp_timer_get_time() + static_cast<int64_t>(timeout_sec) * 1'000'000LL;
    while (!s_saved.load() && esp_timer_get_time() < deadline_us) {
        gpio_set_level(board::kPinLed, 1);
        vTaskDelay(pdMS_TO_TICKS(60));
        gpio_set_level(board::kPinLed, 0);
        vTaskDelay(pdMS_TO_TICKS(440));
    }

    // Disable LED (no internal pulls).
    gpio_set_level(board::kPinLed, 0);
    led_cfg.mode = GPIO_MODE_DISABLE;
    gpio_config(&led_cfg);

    if (s_saved.load()) {
        // Give the phone browser 1 s to receive the HTTP 200 response before rebooting.
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    s_dns_stop.store(true);
    if (server) httpd_stop(server);
    esp_wifi_stop();

    if (s_saved.load()) {
        // Clear RTC Wi-Fi/PMK/IP/discovery cache so reboot starts cleanly with new credentials.
        wifi_fast::reset_all_cache();
        std::printf("[PORTAL] Config saved, rebooting...\n");
        std::fflush(stdout);
        esp_restart();
    }

    std::printf("[PORTAL] Timeout reached, returning to deep sleep.\n");
    std::fflush(stdout);
    return false;
}

} // namespace captive_portal
