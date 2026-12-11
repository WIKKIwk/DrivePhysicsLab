import { clamp } from './core.mjs';

export const ARCH_STEP_RAD = Math.PI / 36;

// Samples are centered at zero steering. The midpoint uses the higher of
// the neighboring samples so interpolation does not open up the wheel arch.
export function minimumArchLength({ archLengths, archAngleStep = ARCH_STEP_RAD }, angle) {
  if (!archLengths) return 0;
  const last = archLengths.length - 1;
  const index = clamp(angle / archAngleStep + last / 2, 0, last);
  const i = Math.floor(index), fraction = index - i;
  const a = archLengths[i], b = archLengths[Math.min(last, i + 1)];
  const peak = Math.max(a, b);
  return fraction < .5 ? a + (peak - a) * 2 * fraction : b + (peak - b) * 2 * (1 - fraction);
}
