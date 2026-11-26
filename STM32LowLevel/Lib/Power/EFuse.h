#pragma once

#include <cstdint>

class EFuse
{
  public:
    void begin();
    void update();

    float getCurrent1() const;
    float getCurrent2() const;
    uint8_t getFaultMask() const;
    void clearFaultMask();

  private:
    float current1_ = 0.0f;
    float current2_ = 0.0f;
    uint8_t faultMask_ = 0U;
};
