#pragma once
// Offline only. Replace the client's socket transport, keep its actual fields and callback.
#include "fields.hpp"
#include <string>
namespace autopilot {
struct Communication {
    bool startSending(std::string*) { return true; }
    template<class Callback>
    bool startReceiving(const std::string&, uint16_t, Callback, std::string*) { return true; }
    bool sendStateData(const StateData&, const std::string&, uint16_t, std::string*) {
        throw std::logic_error("Unexpected state feedback in offline test");
    }
    void stop() {}
};
}
