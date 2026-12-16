#pragma once
#include <Arduino.h>
#include "sys/input.h"

// Screen stack + render scheduling.
class Screen {
 public:
  virtual ~Screen() = default;
  virtual const char* name() const = 0;
  virtual void enter() {}
  virtual void leave() {}  // called when popped off the stack
  virtual void onKey(Key k) = 0;
  virtual void draw() = 0;
  // Redraw period while visible (ms). 0 = only when invalidated.
  virtual uint32_t refreshMs() const { return 0; }
  // Polled every tick while visible; return true to redraw now. Lets a live
  // screen redraw only when what it shows actually changed.
  virtual bool changed() { return false; }
  // Button-free navigation (nav.h): 0 none, 1 stick press = A, 2 list
  // (stick and flick move through it).
  virtual uint8_t navMode() const { return 0; }
  // Called when this screen is on top again (the screen above was popped).
  virtual void resume() {}
  // true = C-long goes to onKey() instead of jumping home.
  virtual bool ownsLongC() const { return false; }
};

namespace app {

void begin();
void tick(uint32_t nowMs);   // handles input, idle, rendering
void push(Screen* s);
void pop();
void home();                 // back to the home screen
void invalidate();
void toast(const char* msg, uint32_t ms = 1500);
const char* currentName();

}  // namespace app
