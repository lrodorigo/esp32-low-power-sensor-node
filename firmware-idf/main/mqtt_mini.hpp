#pragma once

#include <cstdint>
#include <string_view>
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

// RAII MQTT 3.1.1 session over a single raw lwIP TCP socket (no TLS, TCP_NODELAY).
// Connects on construction, supports multiple publishes, sends DISCONNECT and closes on destruction.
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

private:
    bool send_all(const uint8_t *buf, std::size_t len) const;
    bool recv_exact(uint8_t *buf, std::size_t len) const;

    int fd_{-1};
    bool connected_{false};
    uint16_t next_pkt_id_{1};
};

} // namespace mqtt_mini
