// Link from a program to the web UI server (apps/fr5_web.cpp).
// Active only when the server started the program: it passes one end of a SOCK_SEQPACKET
// socketpair and names its descriptor in the environment variable FR5_UI_FD. Each message
// is one JSON object. Started from a terminal, active() is false and nothing changes.
#pragma once
#include <string>
#include <vector>

namespace ui {
bool active();
void send(const std::string& json);   // never blocks; dropped if the server is not reading
std::vector<std::string> poll();      // messages from the server since the last call
}  // namespace ui
