#pragma once
// Proposed direction-test limits. The operator confirms on the bench per pulse.
// Only for boards verified to stop with both inputs LOW.
constexpr unsigned pwmHz=500, maxPercent=100;
constexpr unsigned manualHoldMs=3000, manualRampMs=100;
constexpr unsigned manualRunMs=manualHoldMs+2*manualRampMs;
constexpr unsigned motionCheckMs=250;
// Separate machine protocol keeps its existing duty and duration ceilings.
constexpr unsigned rawMaxDuty=63, rawMaxMs=200, restMs=2000;
constexpr unsigned cycleUs=1000000/pwmHz;
static_assert(pwmHz==500 && maxPercent<=100 &&
              rawMaxMs<=250 && rawMaxMs>=20 && restMs>=2000);
