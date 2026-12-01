"use strict";

const assert = require("node:assert/strict");
const { execFileSync } = require("node:child_process");
const { mkdtempSync, readFileSync, rmSync } = require("node:fs");
const https = require("node:https");
const { tmpdir } = require("node:os");
const { join } = require("node:path");
const test = require("node:test");
const { validateSettings, parseServiceStatus, readRobotCertificate, probeDashboard } = require("../robot.cjs");

test("validates SSH destinations and normalizes HTTPS origins", () => {
  assert.deepEqual(validateSettings({ sshHost: " worker@robot-pc ", url: "https://192.168.6.2:8443/" }), {
    sshHost: "worker@robot-pc", url: "https://192.168.6.2:8443",
  });
  for (const sshHost of ["-oProxyCommand=example", "robot now", "robot;echo", ""]) {
    assert.throws(() => validateSettings({ sshHost, url: "https://robot-pc" }), /SSH alias/);
  }
  for (const url of ["http://robot-pc", "https://user:pw@robot-pc", "https://robot-pc/dashboard", "https://robot-pc/?q=1"]) {
    assert.throws(() => validateSettings({ sshHost: "robot", url }), /HTTPS address/);
  }
});

test("distinguishes a stopped unit from a missing one", () => {
  const status = "Result=success\nLoadState=loaded\nActiveState=inactive\n";
  assert.deepEqual(parseServiceStatus(status), { load: "loaded", active: "inactive", result: "success", pem: undefined });
  assert.equal(parseServiceStatus(status.replace("=loaded", "=not-found")).load, "not-found");
  assert.throws(() => parseServiceStatus("Connected\n"), /did not report/);
});

test("requires the certificate and readiness response from the manager", async (t) => {
  const directory = mkdtempSync(join(tmpdir(), "robot-manager-tls-"));
  t.after(() => rmSync(directory, { recursive: true, force: true }));
  function certificate(name) {
    const pem = join(directory, name + ".pem");
    const key = join(directory, name + ".key");
    execFileSync("openssl", [
      "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "1",
      "-subj", "/CN=Robot test", "-addext", "subjectAltName=IP:127.0.0.1",
      "-keyout", key, "-out", pem,
    ], { stdio: "ignore" });
    return { cert: readFileSync(pem, "utf8"), key: readFileSync(key, "utf8") };
  }

  const trusted = certificate("robot");
  const other = certificate("other");
  assert.throws(() => readRobotCertificate(trusted.cert, "127.0.0.2"), /does not cover/);
  const pin = readRobotCertificate(trusted.cert, "127.0.0.1");
  let service = "ai-worker-custom-manager";
  const server = https.createServer(trusted, (request, response) => {
    assert.equal(request.url, "/api/health");
    response.end(JSON.stringify({ service }));
  });
  await new Promise((resolve) => server.listen(0, "127.0.0.1", resolve));
  t.after(() => server.close());
  const url = "https://127.0.0.1:" + server.address().port;

  await probeDashboard(url, pin);
  service = "other-service";
  await assert.rejects(probeDashboard(url, pin), /did not respond as a Custom Robot Manager/);
  await assert.rejects(probeDashboard(url, readRobotCertificate(other.cert, "127.0.0.1")));
});
