#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>
#include "esp_err.h"

namespace mqtt_mini {

enum class Qos : uint8_t {
    AtMostOnce  = 0,
    AtLeastOnce = 1,
};

struct BrokerConfig {
    std::string_view ip;
    uint16_t port{1883};
    std::string_view client_id;
    std::string_view username;
    std::string_view password;
};

struct Message {
    std::string topic;
    std::string payload;
};

// RAII MQTT 3.1.1 session over a single raw lwIP TCP socket (no TLS, TCP_NODELAY).
// Connects on construction, supports multiple publishes and retained topic reads,
// and sends DISCONNECT + closes socket on destruction.
class Session {
public:
    explicit Session(const BrokerConfig &broker);
    ~Session();

    Session(const Session &) = delete;
    Session &operator=(const Session &) = delete;

    [[nodiscard]] bool connected() const noexcept { return connected_; }

    esp_err_t publish(std::string_view topic,
                      std::string_view payload,
                      Qos qos = Qos::AtLeastOnce,
                      bool retain = false);

    // Subscribe (QoS 0) to topic and return any immediately delivered retained payload.
    // Returns std::nullopt if no retained message arrives within wait_ms after SUBACK.
    std::optional<std::string> check_retained(std::string_view topic, int wait_ms = 20);

    // Subscribe (QoS 0) to a topic filter (supports wildcards like "prefix/mac/cmd/#")
    // and collect all retained messages in a single RTT using SUBSCRIBE + PINGREQ pipelining
    // (broker delivers SUBACK + all retained PUBLISHes strictly before PINGRESP -> zero wait timeout).
    std::vector<Message> fetch_retained_multi(std::string_view topic_filter, int max_msgs = 16);

private:
    bool send_all(const uint8_t *buf, std::size_t len) const;
    bool recv_exact(uint8_t *buf, std::size_t len) const;
    bool wait_readable(int timeout_ms) const;
    bool read_varint(std::size_t &out_len) const;
    bool read_packet(uint8_t &hdr, std::vector<uint8_t> &body, int timeout_ms) const;

    int fd_{-1};
    bool connected_{false};
    uint16_t next_pkt_id_{1};
};

} // namespace mqtt_mini
