#pragma once

#include <functional>
#include <string>

// BLE link for the phone dash. One service, three characteristics: a snapshot
// notified a few times a second, a command line in, and a reply out.
//
// The radio is the same one Wi-Fi uses, so this runs alongside the station link
// rather than instead of it: at home the board keeps publishing to MQTT, and
// out on the road the phone in a pocket is the only client that matters.
namespace blebike {

// Applies one JSON command line and returns the reply, which goes back on the
// reply characteristic. "" means no reply.
using CommandFn = std::function<std::string(const std::string&)>;

void init(CommandFn onCommand);
void start();

// Latest decoded value per signal, recorded from the CAN worker. Only the names
// the snapshot carries are used; the rest are ignored.
void noteSignal(const std::string& name, const std::string& text, double value,
                bool isEnum);

// Output state, so the app shows the relay rather than the request.
void noteOutput(const std::string& name, bool on);

}  // namespace blebike
