// Looking a replay up in time: pure functions, no three.js, so node can test them
// (viewer/tests/playback.test.js).

// Last index i with times[i] <= t, or -1.
export function lastAtOrBefore(times, t) {
  let lo = 0, hi = times.length - 1, best = -1;
  while (lo <= hi) {
    const mid = (lo + hi) >> 1;
    if (times[mid] <= t) { best = mid; lo = mid + 1; } else hi = mid - 1;
  }
  return best;
}

// The true pose, speed, state and estimated pose at time t of a run exported by
// tools/export_viewer.py, between the frames around it.
export function poseAt(run, t) {
  const F = run.frames;
  const i = Math.max(0, lastAtOrBefore(F.t, t));
  const j = Math.min(i + 1, F.t.length - 1);
  const u = j > i ? Math.min(1, Math.max(0, (t - F.t[i]) / (F.t[j] - F.t[i]))) : 0;
  const mix = (a, b) => a + u * (b - a);
  const mixAngle = (a, b) => a + u * Math.atan2(Math.sin(b - a), Math.cos(b - a));
  // The estimate too: held at frame i while the car moves on, it would trail the car by up to
  // a frame's travel (1 m at 20 m/s), far more than the centimeters it is off by.
  const E = F.est, a = 3 * i, b = 3 * j;
  return {
    i,
    x: mix(F.x[i], F.x[j]),
    y: mix(F.y[i], F.y[j]),
    yaw: mixAngle(F.yaw[i], F.yaw[j]),
    speed: mix(F.speed[i], F.speed[j]),
    state: run.states[F.state[i]],
    est: [mix(E[a], E[b]), mix(E[a + 1], E[b + 1]), mixAngle(E[a + 2], E[b + 2])],
  };
}
