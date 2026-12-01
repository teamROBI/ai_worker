"use strict";

const { execFile } = require("node:child_process");
const { X509Certificate } = require("node:crypto");
const https = require("node:https");
const { isIP } = require("node:net");
const { checkServerIdentity } = require("node:tls");
const { promisify } = require("node:util");

const execute = promisify(execFile);
const SERVICE = "ai-worker-robot-manager.service";
const DEFAULT_SETTINGS = Object.freeze({ sshHost: "ai_worker", url: "https://192.168.6.2:8443" });
const MANAGER_ID = "ai-worker-custom-manager";
const SERVICE_TIMEOUTS = { start: 55_000, stop: 185_000, restart: 235_000 };
const SSH_PREFIX = 'export XDG_RUNTIME_DIR="/run/user/$(id -u)"; export DBUS_SESSION_BUS_ADDRESS="unix:path=$XDG_RUNTIME_DIR/bus"; ';
const READ_SERVICE = [
  "systemctl --user show --no-pager --property=LoadState --property=ActiveState --property=Result -- " + SERVICE + ' || exit $?;',
  'certificate="$XDG_RUNTIME_DIR/ai-worker-robot-manager/manager.crt";',
  'if [ -r "$certificate" ]; then cat -- "$certificate"; fi',
].join("\n");

function validateSettings(input) {
  const sshHost = typeof input?.sshHost === "string" ? input.sshHost.trim() : "";
  if (sshHost.length > 120 || !/^(?:[a-z\d_][a-z\d_.-]*@)?[a-z\d_][a-z\d_.-]*$/i.test(sshHost)) {
    throw new Error("Enter an SSH alias or a destination like user@robot-pc.");
  }
  const url = typeof input.url === "string" ? input.url.trim() : "";
  try {
    const address = new URL(url);
    if (!url.startsWith("https://") || url.length > 256 || address.pathname !== "/" ||
        address.username || address.password || url.includes("?") || url.includes("#")) {
      throw new Error();
    }
    return { sshHost, url: address.origin };
  } catch {
    throw new Error("Enter the robot’s HTTPS address, for example https://192.168.6.2:8443.");
  }
}

async function ssh(settings, command, timeout = 10_000) {
  try {
    const result = await execute("ssh", [
      "-n", "-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
      "-o", "ConnectTimeout=5", "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=2",
      "--", settings.sshHost, SSH_PREFIX + command,
    ], { timeout, maxBuffer: 512 * 1024 });
    return result.stdout;
  } catch (error) {
    if (error.code === "ENOENT") throw new Error("Install OpenSSH Client on the control PC.");
    if (error.killed) throw new Error("The SSH request timed out. Refresh the service status before trying again.");
    const detail = String(error.stderr || "").trim();
    if (error.code === 255) {
      throw new Error(("Could not connect to " + settings.sshHost +
        " over SSH. Check the robot network, trusted host key, and SSH key authentication.\n" + detail).trim());
    }
    throw new Error(detail || "The command failed on the Robot PC. Check the service logs.");
  }
}

function parseServiceStatus(stdout) {
  const load = stdout.match(/^LoadState=([\w-]+)$/m)?.[1];
  const active = stdout.match(/^ActiveState=([\w-]+)$/m)?.[1];
  const result = stdout.match(/^Result=([\w-]+)$/m)?.[1];
  if (!load || !active) throw new Error("The Robot PC did not report its user service state.");
  const pem = stdout.match(/-----BEGIN CERTIFICATE-----[\s\S]+?-----END CERTIFICATE-----/)?.[0];
  return { load, active, result, pem };
}

async function readService(settings) {
  return parseServiceStatus(await ssh(settings, READ_SERVICE));
}

async function changeService(settings, action) {
  if (!Object.hasOwn(SERVICE_TIMEOUTS, action)) throw new Error("Unknown service action.");
  await ssh(settings, "systemctl --user " + action + " -- " + SERVICE, SERVICE_TIMEOUTS[action]);
}

function readServiceLogs(settings) {
  return ssh(settings, "journalctl --user --unit=" + SERVICE + " --lines=100 --no-pager --output=short-iso");
}

function hostnameForURL(url) {
  return new URL(url).hostname.replace(/^\[|\]$/g, "");
}

function readRobotCertificate(pem, hostname) {
  if (!pem) throw new Error("The service has not published its HTTPS certificate. Check that the Robot PC has the current setup.");
  const certificate = new X509Certificate(pem);
  if (Date.now() < Date.parse(certificate.validFrom) || Date.now() > Date.parse(certificate.validTo)) {
    throw new Error("The Robot PC’s HTTPS certificate is outside its validity dates.");
  }
  const matches = isIP(hostname) ? certificate.checkIP(hostname) : certificate.checkHost(hostname);
  if (!matches) throw new Error("The Robot PC’s HTTPS certificate does not cover " + hostname +
    ". Check the dashboard address in Connection settings.");
  return certificate;
}

function probeDashboard(url, certificate) {
  return new Promise((resolve, reject) => {
    const request = https.get(new URL("/api/health", url), {
      agent: false,
      ca: certificate.toString(),
      signal: AbortSignal.timeout(3000),
      checkServerIdentity(host, peer) {
        return checkServerIdentity(host, peer) ||
          (peer.fingerprint256 === certificate.fingerprint256 ? undefined : new Error("The dashboard certificate differs from the Robot PC’s certificate."));
      },
    }, (response) => {
      if (response.statusCode !== 200) {
        response.resume();
        reject(new Error("The dashboard readiness check returned HTTP " + response.statusCode +
          ". Check the address and the Robot PC checkout."));
        return;
      }
      let body = "";
      response.setEncoding("utf8");
      response.on("data", (chunk) => {
        body += chunk;
        if (body.length > 4096) request.destroy(new Error("The dashboard readiness response was too large."));
      });
      response.on("error", reject);
      response.on("end", () => {
        try {
          if (JSON.parse(body).service === MANAGER_ID) {
            resolve();
            return;
          }
        } catch { /* Report the same invalid response below. */ }
        reject(new Error("The HTTPS address did not respond as a Custom Robot Manager."));
      });
    });
    request.on("error", reject);
  });
}

module.exports = {
  DEFAULT_SETTINGS, validateSettings, parseServiceStatus, readService, changeService,
  readServiceLogs, hostnameForURL, readRobotCertificate, probeDashboard,
};
