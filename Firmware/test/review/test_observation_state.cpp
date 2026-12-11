#include "observation_state.h"
#include <cassert>
int main() {
 ObservationState state;
 Observation first{};first.runId=1;first.kh=8.1f;first.samplePH=8.2f;first.sampleTimestamp=1800000000;first.completedTimestamp=1800000600;
 Observation second=first;second.runId=2;second.sampleTimestamp=1800001800;second.completedTimestamp=1800002400;second.kh=8.4f;second.flags=Observation::Flagged;
 state.recordAttempt(first);state.recordAttempt(second);state.accept(first);
 assert(state.accepted.runId==1 && state.latest.runId==2);
 assert(state.accepted.sampleTimestamp==1800000000 && state.accepted.completedTimestamp==1800000600);
 assert(!state.stale(1800002500,7200));assert(state.stale(1800010000,7200));
 assert(state.stale(0,7200));assert(state.stale(1799999999,7200));
 Observation invalid=first;invalid.kh=NAN;assert(!state.accept(invalid));assert(state.accepted.runId==1);
}
