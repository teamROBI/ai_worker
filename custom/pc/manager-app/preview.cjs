"use strict";

const { readFile } = require("node:fs/promises");
const { join } = require("node:path");

const PREVIEW_SCHEME = "ai-worker-preview";
const PREVIEW_URL = `${PREVIEW_SCHEME}://local/?desktop-app=1`;
const ASSETS = new Map([
  ["/", ["index.html", "text/html; charset=utf-8"]],
  ["/static/app.js", ["app.js", "text/javascript; charset=utf-8"]],
  ["/static/layout.js", ["layout.js", "text/javascript; charset=utf-8"]],
  ["/static/robot_viewer.js", ["robot_viewer.js", "text/javascript; charset=utf-8"]],
  ["/static/style.css", ["style.css", "text/css; charset=utf-8"]],
  ["/static/mobile.css", ["mobile.css", "text/css; charset=utf-8"]],
  ["/static/console.svg", ["console.svg", "image/svg+xml"]],
]);
const PAGE_CSP = "default-src 'none'; script-src 'self'; style-src 'self'; img-src 'self' data:; connect-src 'self'; media-src 'self'; base-uri 'none'; form-action 'none'";
const CAMERAS = { head: "Head camera", left: "Left wrist camera", right: "Right wrist camera" };
const LIDARS = { "/scan_left": "Left lidar", "/scan_right": "Right lidar", "/scan": "Merged lidar" };
const BATTERIES = { "/battery/left/state": { side: "left", percentage: 0.85 }, "/battery/right/state": { side: "right", percentage: 0.73 } };
const SERVICES = new Map([
  ["robot", "follower"], ["leader", "leader"], ["zenoh", "zenoh"],
  ["moveit", "moveit"], ["foxglove", "foxglove"], ["record", "video_record"], ["vr", "vr_controller"],
]);
const TOPIC_TYPES = {
  "/joint_states": "sensor_msgs/msg/JointState", "/cmd_vel": "geometry_msgs/msg/Twist",
  ...Object.fromEntries(Object.keys(BATTERIES).map((topic) => [topic, "sensor_msgs/msg/BatteryState"])),
  ...Object.fromEntries(Object.keys(LIDARS).map((topic) => [topic, "sensor_msgs/msg/LaserScan"])),
  ...Object.fromEntries(Object.keys(CAMERAS).map((camera) => [cameraTopic(camera), "sensor_msgs/msg/Image"])),
};

function isPreviewURL(value) {
  const url = URL.parse(value);
  return url?.protocol === `${PREVIEW_SCHEME}:` && url.host === "local" && !url.username && !url.password;
}

function cameraTopic(camera) {
  return `/camera_${camera}/color/image_raw`;
}

function initialJoints() {
  return [
    { name: "lift_joint", position: -0.16, lower: -0.5, upper: 0, unit: "m" },
    { name: "head_joint1", position: 0.15, lower: -0.35, upper: 0.7, unit: "rad" },
    { name: "head_joint2", position: 0, lower: -0.35, upper: 0.35, unit: "rad" },
    ...["l", "r"].flatMap((side) => Array.from({ length: 7 }, (_, index) => ({
      name: `arm_${side}_joint${index + 1}`, position: index === 3 ? -0.45 : 0,
      lower: -2.6, upper: 2.6, unit: "rad",
    }))),
  ];
}

function sampleModel() {
  const model = [];
  function box(name, size, center, color) {
    model.push(`<link name="${name}"><visual><origin xyz="${center}"/><geometry><box size="${size}"/></geometry><material><color rgba="${color} 1"/></material></visual></link>`);
  }
  function joint(name, parent, child, origin, axis, type = "revolute") {
    model.push(`<joint name="${name}" type="${type}"><parent link="${parent}"/><child link="${child}"/><origin xyz="${origin}"/><axis xyz="${axis}"/></joint>`);
  }
  box("base", ".61 .49 .17", "0 0 .09", ".23 .35 .44");
  box("mast", ".12 .14 .83", "0 0 .415", ".51 .66 .73");
  joint("mast_fixed", "base", "mast", "0 0 .17", "0 0 1", "fixed");
  box("shoulders", ".23 .49 .15", "0 0 0", ".74 .83 .88");
  joint("lift_joint", "base", "shoulders", "0 0 1.06", "0 0 1", "prismatic");
  box("head_mount", ".11 .11 .12", "0 0 .06", ".51 .66 .73");
  joint("head_joint1", "shoulders", "head_mount", "0 0 .07", "0 0 1");
  box("head", ".13 .22 .105", ".025 0 .03", ".23 .47 .60");
  joint("head_joint2", "head_mount", "head", "0 0 .12", "0 1 0");
  for (const [side, offset] of [["l", 0.28], ["r", -0.28]]) {
    let parent = "shoulders";
    for (let index = 1; index <= 7; index += 1) {
      const child = `arm_${side}_link${index}`;
      const color = index === 7 ? ".23 .47 .60" : index % 2 ? ".74 .83 .88" : ".51 .66 .73";
      box(child, index === 7 ? ".085 .095 .10" : ".083 .092 .10", "0 0 -.05", color);
      joint(`arm_${side}_joint${index}`, parent, child, index === 1 ? `0 ${offset} 0` : "0 0 -.10", index % 2 ? "1 0 0" : "0 1 0");
      parent = child;
    }
  }
  return { available: true, name: "Sample AI Worker", description: `<robot name="preview">${model.join("")}</robot>` };
}

function cameraSample(camera, label) {
  const wrist = camera !== "head";
  const [width, height] = wrist ? [360, 480] : [640, 360];
  const viewBox = wrist ? "0 0 480 360" : `0 0 ${width} ${height}`;
  const center = width / 2;
  const image = `<svg xmlns="http://www.w3.org/2000/svg" viewBox="${viewBox}"><g${wrist ? ' transform="translate(480 0) rotate(90)"' : ""}>
    <rect width="${width}" height="${height}" fill="#142638"/>
    <path d="M0 ${height}L${center - 90} ${height / 2}H${center + 90}L${width} ${height}Z" fill="#254354"/>
    <rect x="${center - 55}" y="${height / 2 - 32}" width="110" height="64" rx="4" fill="#224858" stroke="#69d1ee" stroke-width="3"/>
    <path d="M${center - 13} ${height / 2}h26m-13-13v26" stroke="#aeeafa" stroke-width="2"/>
    <text x="20" y="40" font-family="sans-serif" font-size="22" fill="#ecf5fa">${label}</text>
    <text x="20" y="${height - 24}" font-family="sans-serif" font-size="18" fill="#c0d3df">Simulated feed</text>
  </g></svg>`;
  return Buffer.from(image).toString("base64");
}

const MODEL = sampleModel();
const FRAMES = Object.fromEntries(Object.entries(CAMERAS).map(([camera, label]) => [camera, cameraSample(camera, label)]));

function simulation(videoSize) {
  const processes = Object.fromEntries(Array.from(SERVICES.values(), (role) => [role, {
    running: role === "follower" || role === "zenoh", started_at: Date.now() / 1000, managed_by: "preview",
  }]));
  const joints = new Map(initialJoints().map((joint) => [joint.name, joint]));
  const recordings = [{ id: 1, name: "Sample camera session", cameras: Object.keys(CAMERAS), modified: Date.now() / 1000 }];
  const presets = [{ name: "Ready pose", profile: "sg2l_sh5r", positions: Object.fromEntries([...joints].map(([name, joint]) => [name, joint.position])) }];
  let profile = "sg2l_sh5r";
  let vrModel = null;
  let owner = null;
  let leaseEnd = 0;
  let topic = null;

  function activeOwner() {
    return Date.now() < leaseEnd ? owner : null;
  }

  function status() {
    const ready = processes.follower.running;
    return {
      ai_worker: { exists: true, running: true, name: "ai_worker" },
      zenoh: { exists: true, running: processes.zenoh.running, name: "zenoh_daemon" },
      vr_publisher: { running: processes.vr_controller.running, model: processes.vr_controller.running ? vrModel : null },
      ros: {
        ros_connected: true, follower_profile: profile, control_owner: activeOwner(),
        joint_feedback: { available: ready, present: ready, publishers: Number(ready), count: ready ? joints.size : 0 },
        joints: [...joints.values()].map((joint) => ({ ...joint, available: ready })),
        processes: { ...processes, follower: { ...processes.follower, profile } },
        camera_health: Object.entries(CAMERAS).map(([camera, label]) => ({ label, topic: cameraTopic(camera), healthy: ready, present: ready })),
        lidar_health: Object.entries(LIDARS).map(([topic, label]) => ({ label, topic, healthy: ready, present: ready })),
        batteries: Object.fromEntries(Object.entries(BATTERIES).map(([name, battery]) => [name, {
          ...battery, present: ready, fresh: ready, percentage: ready ? battery.percentage : null,
        }])),
        command_routes: Object.fromEntries(Object.entries({ arm_l: "Left arm", arm_r: "Right arm", head: "Head", lift: "Lift" }).map(([route, label]) => [route, {
          label, topic: `/${route}_controller/joint_trajectory`, healthy: ready, subscribers: Number(ready),
        }])),
        cartesian_ready: ready && processes.moveit.running,
        cartesian_status: "Simulated MoveIt ready",
      },
    };
  }

  function dashboard() {
    const gib = 1024 ** 3;
    return {
      host: {
        hostname: "Sample robot PC", os: "Ubuntu 24.04 LTS", architecture: "x86_64", cpu_model: "Sample 16-core CPU",
        cpu_count: 16, load_1m: 1.25, temperature_c: 46,
        memory: { percent: 38, used: 12 * gib, total: 32 * gib }, storage: { percent: 54, free: 230 * gib, total: 500 * gib },
      },
      docker: { available: true, server_version: "28.5" }, internet: { connected: null },
      containers: [
        { name: "ai_worker", image: "robotis/ai_worker:jazzy", state: "running", status: "Sample container" },
        { name: "zenoh_daemon", image: "eclipse/zenoh:latest", state: processes.zenoh.running ? "running" : "exited", status: "Sample container" },
      ],
      versions: [{ component: "ROS 2", installed: "Jazzy", update_status: "Sample data" }],
    };
  }

  function setJoint(name, value) {
    const joint = joints.get(name);
    if (joint && Number.isFinite(value)) joint.position = Math.min(joint.upper, Math.max(joint.lower, value));
  }

  function serviceAction(service, running, body) {
    const role = SERVICES.get(service);
    if (role === "follower" && running) profile = body.profile;
    if (role === "vr_controller" && running) vrModel = body.model;
    if (role === "follower" && !running) {
      for (const other of ["leader", "moveit", "video_record", "vr_controller"]) processes[other].running = false;
      owner = null;
    }
    if (role === "leader" && running) owner = null;
    if (running && ["follower", "leader"].includes(role)) processes.zenoh.running = true;
    const process = processes[role];
    Object.assign(process, { running, started_at: Date.now() / 1000 });
    if (role === "video_record") {
      if (running) {
        process.name = body.name?.trim() || `Sample recording ${recordings.length}`;
        process.cameras = Array.isArray(body.cameras) ? body.cameras.filter((camera) => Object.hasOwn(CAMERAS, camera)) : Object.keys(CAMERAS);
      } else if (process.cameras?.length) {
        recordings.push({ id: recordings.length + 1, name: process.name, cameras: process.cameras, modified: Date.now() / 1000 });
        process.cameras = [];
      }
    }
    return { name: process.name, command: ["preview", role, running ? "start" : "stop"] };
  }

  function change(path, body) {
    const service = /^\/api\/([a-z_]+)\/(start|stop)$/.exec(path);
    if (service && SERVICES.has(service[1])) return serviceAction(service[1], service[2] === "start", body);
    if (path === "/api/control/enable") {
      if (!processes.follower.running || processes.leader.running) throw new Error("Start the simulated follower and stop the leader first.");
      owner = body.source;
      leaseEnd = Date.now() + 3000;
      return { source: owner, enabled: true };
    }
    if (path === "/api/control/stop") {
      owner = null;
      leaseEnd = 0;
      return { stopped: true };
    }
    if (path === "/api/topics/select") {
      topic = Object.hasOwn(TOPIC_TYPES, body.topic) ? body.topic : null;
      return {};
    }
    if (path === "/api/joint-presets/save" || path === "/api/joint-presets/delete") {
      const existing = presets.findIndex((preset) => preset.name === body.name && preset.profile === body.profile);
      if (existing !== -1) presets.splice(existing, 1);
      if (path.endsWith("/save")) presets.push({ name: body.name, profile: body.profile, positions: body.positions });
      return {};
    }
    if (!["/api/control/heartbeat", "/api/joints/command", "/api/joints/jog", "/api/base", "/api/gripper",
      "/api/cartesian/sync", "/api/cartesian/jog", "/api/cartesian/release"].includes(path)) return undefined;
    if (!activeOwner() || activeOwner() !== body.source) throw new Error("Enable simulated controls first.");
    if (path === "/api/control/heartbeat") leaseEnd = Date.now() + 3000;
    if (path === "/api/joints/command") {
      for (const [name, position] of Object.entries(body.positions || {})) setJoint(name, position);
    }
    if (path === "/api/joints/jog" && joints.has(body.joint)) {
      setJoint(body.joint, joints.get(body.joint).position + body.direction * body.increment);
    }
    return {};
  }

  function cameraFrames(params) {
    let since = {};
    try { since = JSON.parse(params.get("since") || "{}"); } catch { /* Start with a full sample frame. */ }
    const camera = params.get("camera");
    const active = processes.follower.running;
    return { active, frames: Object.fromEntries(Object.entries(FRAMES).map(([name, data]) => [name, {
      sequence: 1, updated_at: Date.now() / 1000, age_seconds: active ? 0 : 5, mime_type: "image/svg+xml",
      data: active && (!camera || camera === name) && since?.[name] !== 1 ? data : undefined,
    }])) };
  }

  function read(path, params) {
    switch (path) {
      case "/api/status": return status();
      case "/api/dashboard": return dashboard();
      case "/api/joint-presets": return { presets };
      case "/api/robot/model": return MODEL;
      case "/api/camera-preview": return cameraFrames(params);
      case "/api/topics": return Object.entries(TOPIC_TYPES).map(([name, type]) => ({ name, type, publishers: 1, subscribers: 1 }));
      case "/api/topic-value": {
        const value = topic === "/joint_states"
          ? { name: [...joints.keys()], position: [...joints.values()].map((joint) => joint.position) }
          : BATTERIES[topic] || { frame_id: "preview", source: "Simulated data" };
        return { topic, value };
      }
      case "/api/logs": {
        const role = params.get("role") || "follower";
        const process = Object.hasOwn(processes, role) ? processes[role] : null;
        return {
          running: Boolean(process?.running), started_at: process?.started_at, command: ["preview", role],
          lines: process?.running ? ["[INFO] Simulated robot session", `[INFO] ${role} ready`, `[INFO] Interactive preview for ${profile}`] : [],
        };
      }
      case "/api/videos": return recordings.flatMap(({ id, name, cameras, modified }) => cameras.map((camera) => ({
        path: `${id}/${camera}.mp4`, name: `${camera}.mp4`, recording: name, camera, size: videoSize, modified,
      })));
      default: return undefined;
    }
  }

  return { read, change };
}

function videoResponse(video, range) {
  const headers = { "Content-Type": "video/mp4", "Accept-Ranges": "bytes", "Content-Length": String(video.length) };
  if (!range) return new Response(video, { headers });
  const match = /^bytes=(\d+)-(\d*)$/.exec(range);
  const start = match ? Number(match[1]) : video.length;
  const end = match?.[2] ? Math.min(Number(match[2]), video.length - 1) : video.length - 1;
  if (start > end) return new Response(null, { status: 416, headers: { "Content-Range": `bytes */${video.length}` } });
  headers["Content-Range"] = `bytes ${start}-${end}/${video.length}`;
  headers["Content-Length"] = String(end - start + 1);
  return new Response(video.subarray(start, end + 1), { status: 206, headers });
}

async function createPreviewHandler(dashboardDirectory) {
  const video = await readFile(join(__dirname, "preview-assets", "sample.mp4"));
  const robot = simulation(video.length);
  return async (request) => {
    if (!isPreviewURL(request.url)) return new Response(null, { status: 404 });
    const url = new URL(request.url);
    try {
      if (request.method === "GET") {
        const asset = ASSETS.get(url.pathname);
        if (asset) return new Response(await readFile(join(dashboardDirectory, asset[0])), {
          headers: { "Content-Type": asset[1], "Content-Security-Policy": PAGE_CSP },
        });
        if (/^\/api\/videos\/file\/\d+\/(left|head|right)\.mp4$/.test(url.pathname)) {
          return videoResponse(video, request.headers.get("Range"));
        }
        // HTTP 204 tells EventSource to stop reconnecting. The preview has no gyro stream.
        if (url.pathname === "/api/gyro/stream") return new Response(null, { status: 204 });
        const data = robot.read(url.pathname, url.searchParams);
        if (data !== undefined) return Response.json(data);
      }
      if (request.method === "POST") {
        const result = robot.change(url.pathname, await request.json());
        if (result !== undefined) return Response.json({ ok: true, result });
      }
      return Response.json({ error: "That action is unavailable in the offline preview." }, { status: 404 });
    } catch (error) {
      return Response.json({ error: error.message }, { status: 400 });
    }
  };
}

module.exports = { PREVIEW_SCHEME, PREVIEW_URL, createPreviewHandler, isPreviewURL };
