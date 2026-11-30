#include "expander_output.h"

namespace expander_output
{

void State::seed(uint8_t readBack)
{
  value_ = readBack;
}

uint8_t State::value() const
{
  return value_;
}

uint8_t State::candidate(uint8_t mask, uint8_t levels) const
{
  return (uint8_t)((value_ & ~mask) | (levels & mask));
}

int State::write(uint8_t mask, uint8_t levels, Transmit transmit, void *ctx)
{
  uint8_t next = candidate(mask, levels);
  int status = transmit(ctx, next);
  if (status == OK)
    value_ = next;
  return status;
}

} // namespace expander_output
