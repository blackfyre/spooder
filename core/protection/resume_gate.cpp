#include "resume_gate.h"

namespace protection
{

void armResumeGate(ResumeGate &g, uint32_t requestSeq)
{
  g.waiting = true;
  g.requestSeqAtLatch = requestSeq;
}

RequestedMode resumeGate(ResumeGate &g, bool faultLatched, bool faultActive, RequestedMode requested,
                         uint32_t requestSeq)
{
  if (faultLatched)
    armResumeGate(g, requestSeq);
  if (faultActive)
    return RequestedMode::Sleep;
  if (g.waiting)
  {
    if (requestSeq == g.requestSeqAtLatch)
      return RequestedMode::Sleep;
    g.waiting = false; // a request made after the fault
  }
  return requested;
}

} // namespace protection
