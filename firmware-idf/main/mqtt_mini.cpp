#include "mqtt_mini.hpp"

#include <arpa/inet.h>
#include <array>
#include <cerrno>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <string>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

#include "esp_log.h"

namespace mqtt_mini {

namespace {

constexpr const char *kTag = "mqtt_mini";
constexpr int kConnectTimeoutMs = 600; // Fast abort when broker host is powered off
constexpr int kIoTimeoutMs      = 1000;

void push_u16_be(std::vector<uint8_t> &v, uint16_t val) {
    v.push_back(static_cast<uint8_t>(val >> 8));
    v.push_back(static_cast<uint8_t>(val & 0xFF));
}

void push_sv(std::vector<uint8_t> &v, std::string_view sv) {
    v.insert(v.end(), sv.begin(), sv.end());
}

void push_mqtt_str(std::vector<uint8_t> &v, std::string_view sv) {
    push_u16_be(v, static_cast<uint16_t>(sv.size()));
    push_sv(v, sv);
}

void push_varint(std::vector<uint8_t> &v, std::size_t len) {
    do {
        uint8_t b = static_cast<uint8_t>(len % 128);
        len /= 128;
        if (len > 0) b |= 0x80;
        v.push_back(b);
    } while (len > 0);
}

// Non-blocking TCP connect with strict timeout so a down/unreachable broker never hangs for 20s.
bool connect_with_timeout(int fd, const sockaddr_in &addr, int timeout_ms) {
    const int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags < 0 || ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) return false;

    int rc = ::connect(fd, reinterpret_cast<const sockaddr *>(&addr), sizeof(addr));
    bool ok = false;
    if (rc == 0) {
        ok = true;
    } else if (errno == EINPROGRESS) {
        fd_set wfds;
        FD_ZERO(&wfds);
        FD_SET(fd, &wfds);
        timeval tv{timeout_ms / 1000, (timeout_ms % 1000) * 1000};
        if (::select(fd + 1, nullptr, &wfds, nullptr, &tv) > 0) {
            int so_err = 0;
            socklen_t len = sizeof(so_err);
            if (::getsockopt(fd, SOL_SOCKET, SO_ERROR, &so_err, &len) == 0 && so_err == 0) {
                ok = true;
            }
        }
    }

    ::fcntl(fd, F_SETFL, flags); // Restore blocking mode for bounded recv/send
    return ok;
}

} // namespace

Session::Session(const BrokerConfig &broker) {
    fd_ = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (fd_ < 0) return;

    const int nodelay = 1;
    ::setsockopt(fd_, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));

    const timeval tv{kIoTimeoutMs / 1000, (kIoTimeoutMs % 1000) * 1000};
    ::setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    ::setsockopt(fd_, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    const std::string ip_str(broker.ip);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(broker.port);
    if (::inet_pton(AF_INET, ip_str.c_str(), &addr.sin_addr) != 1) return;

    if (!connect_with_timeout(fd_, addr, kConnectTimeoutMs)) {
        ESP_LOGW(kTag, "TCP connect to %s:%u failed/timed out", ip_str.c_str(), broker.port);
        return;
    }

    const bool has_user = !broker.username.empty();
    const bool has_pass = has_user && !broker.password.empty();
    uint8_t flags = 0x02; // CleanSession
    if (has_user) flags |= 0x80;
    if (has_pass) flags |= 0x40;

    std::vector<uint8_t> body;
    body.reserve(64 + broker.client_id.size() + broker.username.size() + broker.password.size());
    push_mqtt_str(body, "MQTT");
    body.push_back(4);     // Protocol Level 3.1.1
    body.push_back(flags);
    push_u16_be(body, 15); // KeepAlive 15s
    push_mqtt_str(body, broker.client_id);
    if (has_user) push_mqtt_str(body, broker.username);
    if (has_pass) push_mqtt_str(body, broker.password);

    std::vector<uint8_t> pkt;
    pkt.reserve(body.size() + 5);
    pkt.push_back(0x10); // CONNECT
    push_varint(pkt, body.size());
    pkt.insert(pkt.end(), body.begin(), body.end());

    std::array<uint8_t, 4> ack{};
    if (!send_all(pkt.data(), pkt.size()) || !recv_exact(ack.data(), ack.size()) ||
        ack[0] != 0x20 || ack[3] != 0x00) {
        ESP_LOGW(kTag, "MQTT CONNACK failed (0x%02x rc=%u)", ack[0], ack[3]);
        return;
    }

    connected_ = true;
}

Session::~Session() {
    if (connected_) {
        constexpr std::array<uint8_t, 2> kDisconnect{0xE0, 0x00};
        send_all(kDisconnect.data(), kDisconnect.size());
    }
    if (fd_ >= 0) {
        ::close(fd_);
    }
}

bool Session::send_all(const uint8_t *buf, std::size_t len) const {
    std::size_t sent = 0;
    while (sent < len) {
        const ssize_t r = ::send(fd_, buf + sent, len - sent, 0);
        if (r <= 0) return false;
        sent += static_cast<std::size_t>(r);
    }
    return true;
}

bool Session::recv_exact(uint8_t *buf, std::size_t len) const {
    std::size_t got = 0;
    while (got < len) {
        const ssize_t r = ::recv(fd_, buf + got, len - got, 0);
        if (r <= 0) return false;
        got += static_cast<std::size_t>(r);
    }
    return true;
}

esp_err_t Session::publish(std::string_view topic,
                           std::string_view payload,
                           Qos qos,
                           bool retain) {
    if (!connected_) return ESP_FAIL;

    const bool qos1 = (qos == Qos::AtLeastOnce);
    const uint16_t pkt_id = next_pkt_id_++;
    if (next_pkt_id_ == 0) next_pkt_id_ = 1;

    const std::size_t rem_len = 2 + topic.size() + (qos1 ? 2 : 0) + payload.size();

    std::vector<uint8_t> pub;
    pub.reserve(rem_len + 5);
    pub.push_back(static_cast<uint8_t>(0x30 | (qos1 ? 0x02 : 0x00) | (retain ? 0x01 : 0x00)));
    push_varint(pub, rem_len);
    push_mqtt_str(pub, topic);
    if (qos1) push_u16_be(pub, pkt_id);
    push_sv(pub, payload);

    if (!send_all(pub.data(), pub.size())) return ESP_FAIL;

    if (qos1) {
        std::array<uint8_t, 4> ack{};
        if (!recv_exact(ack.data(), ack.size()) || ack[0] != 0x40 ||
            ack[2] != static_cast<uint8_t>(pkt_id >> 8) ||
            ack[3] != static_cast<uint8_t>(pkt_id & 0xFF)) {
            ESP_LOGW(kTag, "MQTT PUBACK failed");
            return ESP_FAIL;
        }
    }

    return ESP_OK;
}

} // namespace mqtt_mini
