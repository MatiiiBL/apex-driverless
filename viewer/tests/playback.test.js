// Run: node --test viewer/tests/
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { test } from "node:test";

import { lastAtOrBefore, poseAt } from "../playback.js";

const near = (a, b, eps = 1e-9) => assert.ok(Math.abs(a - b) < eps, `${a} vs ${b}`);

test("lastAtOrBefore", () => {
  const times = [0, 1, 1, 2];
  assert.equal(lastAtOrBefore(times, -0.1), -1);
  assert.equal(lastAtOrBefore(times, 0), 0);
  assert.equal(lastAtOrBefore(times, 1), 2);
  assert.equal(lastAtOrBefore(times, 9), 3);
  assert.equal(lastAtOrBefore([], 0), -1);
});

// 20 m/s along x, the estimate 3 cm to the left; the yaw crosses from +pi to -pi.
const run = {
  states: ["racing"],
  frames: { t: [0, 0.05], x: [0, 1], y: [0, 0], yaw: [Math.PI - 0.1, -Math.PI + 0.1],
            speed: [20, 20], state: [0, 0],
            est: [0, 0.03, Math.PI - 0.1, 1, 0.03, -Math.PI + 0.1] },
};

test("the estimate is interpolated like the true pose", () => {
  const p = poseAt(run, 0.025);
  near(p.x, 0.5);
  near(p.est[0], 0.5);
  near(p.est[1], 0.03);
  near(Math.cos(p.yaw), -1);
  near(Math.cos(p.est[2]), -1);
});

test("clamped to the run", () => {
  near(poseAt(run, -1).est[0], 0);
  near(poseAt(run, 1).est[0], 1);
});

// Between frames the drawn estimation error must stay what the frames recorded (under 10 cm),
// not the distance the car covers in a frame.
test("the checked-in run shows its real localization error", () => {
  const mixed = JSON.parse(readFileSync(new URL("../runs/mixed.json", import.meta.url)));
  const T = mixed.frames.t;
  let worst = 0;
  for (let k = 0; k + 1 < T.length; k++) {
    const p = poseAt(mixed, T[k] + 0.9 * (T[k + 1] - T[k]));
    worst = Math.max(worst, Math.hypot(p.x - p.est[0], p.y - p.est[1]));
  }
  assert.ok(worst < 0.1, `estimate drawn ${worst.toFixed(2)} m from the car`);
});
