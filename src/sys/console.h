#pragma once

// Line-based serial console (115200 baud). Type "help" for commands.
namespace console {
void begin();
void poll();   // non-blocking
}
