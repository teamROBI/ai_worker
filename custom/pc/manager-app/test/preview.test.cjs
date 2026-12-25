"use strict";

const assert = require("node:assert/strict");
const { join } = require("node:path");
const test = require("node:test");
const { PREVIEW_URL, createPreviewHandler } = require("../preview.cjs");

const dashboard = join(__dirname, "../../../robot/manager/static");

function request(handler, path, options) {
  return handler(new Request(new URL(path, PREVIEW_URL), options));
}

async function post(handler, path, body = {}) {
  const response = await request(handler, path, {
    method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body),
  });
  assert.equal(response.status, 200);
  return (await response.json()).result;
}

test("serves the dashboard and sample media only at the preview host", async () => {
  const handler = await createPreviewHandler(dashboard);
  assert.match(await (await request(handler, "/")).text(), /AI Worker Console/);
  for (const url of ["https://robot/api/status", "ai-worker-preview://other/api/status", "/static/../package.json"]) {
    assert.equal((await request(handler, url)).status, 404);
  }
  const frame = await (await request(handler, "/api/camera-preview?camera=left")).json();
  assert.ok(frame.frames.left.data);
  assert.equal(frame.frames.head.data, undefined);
  const video = await request(handler, "/api/videos/file/1/head.mp4", { headers: { Range: "bytes=0-7" } });
  assert.equal(video.status, 206);
  assert.equal((await video.arrayBuffer()).byteLength, 8);
});

test("controls and bringup update only the current simulated session", async () => {
  const handler = await createPreviewHandler(dashboard);
  const readStatus = async (source = handler) => (await (await request(source, "/api/status")).json()).ros;
  await post(handler, "/api/control/enable", { source: "browser" });
  await post(handler, "/api/joints/command", { source: "browser", positions: { lift_joint: -0.2 } });
  assert.equal((await readStatus()).joints.find((joint) => joint.name === "lift_joint").position, -0.2);
  assert.equal((await post(handler, "/api/control/stop", { source: "browser" })).stopped, true);
  assert.equal((await readStatus()).control_owner, null);
  const fullStatus = async () => (await request(handler, "/api/status")).json();
  await post(handler, "/api/vr/start", { model: "sg2" });
  assert.deepEqual((await fullStatus()).vr_publisher, { running: true, model: "sg2" });
  await post(handler, "/api/robot/stop");
  assert.equal((await readStatus()).processes.follower.running, false);
  assert.equal((await fullStatus()).vr_publisher.running, false);
  await post(handler, "/api/robot/start", { profile: "sg2" });
  assert.equal((await readStatus()).processes.follower.profile, "sg2");
  assert.equal((await readStatus(await createPreviewHandler(dashboard))).processes.follower.profile, "sg2l_sh5r");
});
