"use strict";

(function installRobotViewer() {
  const IDENTITY = { r: [1, 0, 0, 0, 1, 0, 0, 0, 1], p: [0, 0, 0] };

  const VERTEX_SHADER = `
    attribute vec3 aPosition;
    attribute vec3 aNormal;
    uniform mat4 uMvp;
    uniform mat3 uNormalMatrix;
    varying vec3 vNormal;
    void main() {
      gl_Position = uMvp * vec4(aPosition, 1.0);
      vNormal = normalize(uNormalMatrix * aNormal);
    }
  `;

  const FRAGMENT_SHADER = `
    precision mediump float;
    uniform vec3 uColor;
    uniform float uUnlit;
    varying vec3 vNormal;
    void main() {
      vec3 lightDirection = normalize(vec3(0.35, -0.45, 0.82));
      float diffuse = max(dot(normalize(vNormal), lightDirection), 0.0);
      float shade = mix(0.42 + 0.58 * diffuse, 1.0, uUnlit);
      gl_FragColor = vec4(uColor * shade, 1.0);
    }
  `;

  function createShader(gl, type, source) {
    const shader = gl.createShader(type);
    if (!shader) throw new Error("Could not create a WebGL shader.");
    gl.shaderSource(shader, source);
    gl.compileShader(shader);
    if (!gl.getShaderParameter(shader, gl.COMPILE_STATUS)) {
      const message = gl.getShaderInfoLog(shader) || "Unknown shader error.";
      gl.deleteShader(shader);
      throw new Error("Could not initialize the robot model renderer: " + message);
    }
    return shader;
  }

  function createProgram(gl) {
    const program = gl.createProgram();
    if (!program) throw new Error("Could not create the WebGL render program.");
    gl.attachShader(program, createShader(gl, gl.VERTEX_SHADER, VERTEX_SHADER));
    gl.attachShader(program, createShader(gl, gl.FRAGMENT_SHADER, FRAGMENT_SHADER));
    gl.linkProgram(program);
    if (!gl.getProgramParameter(program, gl.LINK_STATUS)) {
      const message = gl.getProgramInfoLog(program) || "Unknown program error.";
      gl.deleteProgram(program);
      throw new Error("Could not initialize the robot model renderer: " + message);
    }
    return program;
  }

  function multiply4(a, b) {
    const out = new Float32Array(16);
    for (let column = 0; column < 4; column += 1) {
      for (let row = 0; row < 4; row += 1) {
        out[column * 4 + row] =
          a[row] * b[column * 4] +
          a[4 + row] * b[column * 4 + 1] +
          a[8 + row] * b[column * 4 + 2] +
          a[12 + row] * b[column * 4 + 3];
      }
    }
    return out;
  }

  function modelMatrix(frame, scale) {
    const r = frame.r;
    return new Float32Array([
      r[0] * scale[0], r[3] * scale[0], r[6] * scale[0], 0,
      r[1] * scale[1], r[4] * scale[1], r[7] * scale[1], 0,
      r[2] * scale[2], r[5] * scale[2], r[8] * scale[2], 0,
      frame.p[0], frame.p[1], frame.p[2], 1,
    ]);
  }

  function normalMatrix(frame, scale) {
    const r = frame.r;
    return new Float32Array([
      r[0] / scale[0], r[3] / scale[0], r[6] / scale[0],
      r[1] / scale[1], r[4] / scale[1], r[7] / scale[1],
      r[2] / scale[2], r[5] / scale[2], r[8] / scale[2],
    ]);
  }

  function viewProjectionMatrix(yaw, pitch, center, extent, scale, width, height) {
    const cy = Math.cos(yaw), sy = Math.sin(yaw);
    const cp = Math.cos(pitch), sp = Math.sin(pitch);
    const [cx, cyWorld, cz] = center;
    // Keep the camera basis right-handed; reversing this screen-right axis mirrors the robot.
    const view = new Float32Array([
      -cy, -sp * sy, cp * sy, 0,
      sy, -sp * cy, cp * cy, 0,
      0, cp, sp, 0,
      cy * cx - sy * cyWorld,
      sp * sy * cx + sp * cy * cyWorld - cp * cz,
      -cp * sy * cx - cp * cy * cyWorld - sp * cz,
      1,
    ]);
    const projection = new Float32Array([
      2 * scale / width, 0, 0, 0,
      0, 2 * scale / height, 0, 0,
      0, 0, -1 / (extent * 6), 0,
      0, -0.06, 0, 1,
    ]);
    return multiply4(projection, view);
  }

  function numbers(value, fallback = [0, 0, 0]) {
    if (!value) return fallback.slice();
    const result = value.trim().split(/\s+/).map(Number);
    return result.length === 3 && result.every(Number.isFinite) ? result : fallback.slice();
  }

  function directChildren(element, name) {
    return Array.from(element.children).filter((child) => child.localName === name);
  }

  function multiplyRotation(a, b) {
    const out = Array(9).fill(0);
    for (let row = 0; row < 3; row += 1) {
      for (let col = 0; col < 3; col += 1) {
        for (let index = 0; index < 3; index += 1) out[row * 3 + col] += a[row * 3 + index] * b[index * 3 + col];
      }
    }
    return out;
  }

  function compose(a, b) {
    const p = [
      a.r[0] * b.p[0] + a.r[1] * b.p[1] + a.r[2] * b.p[2] + a.p[0],
      a.r[3] * b.p[0] + a.r[4] * b.p[1] + a.r[5] * b.p[2] + a.p[1],
      a.r[6] * b.p[0] + a.r[7] * b.p[1] + a.r[8] * b.p[2] + a.p[2],
    ];
    return { r: multiplyRotation(a.r, b.r), p };
  }

  function pose(xyz = [0, 0, 0], rpy = [0, 0, 0]) {
    const [roll, pitch, yaw] = rpy;
    const cr = Math.cos(roll), sr = Math.sin(roll);
    const cp = Math.cos(pitch), sp = Math.sin(pitch);
    const cy = Math.cos(yaw), sy = Math.sin(yaw);
    return {
      p: xyz,
      r: [
        cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
        sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
        -sp, cp * sr, cp * cr,
      ],
    };
  }

  function transformPoint(frame, point, scale = [1, 1, 1]) {
    const x = point[0] * scale[0], y = point[1] * scale[1], z = point[2] * scale[2];
    return [
      frame.r[0] * x + frame.r[1] * y + frame.r[2] * z + frame.p[0],
      frame.r[3] * x + frame.r[4] * y + frame.r[5] * z + frame.p[1],
      frame.r[6] * x + frame.r[7] * y + frame.r[8] * z + frame.p[2],
    ];
  }

  function axisPose(axis, angle, translation = 0) {
    const length = Math.hypot(axis[0], axis[1], axis[2]) || 1;
    const [x, y, z] = axis.map((value) => value / length);
    if (translation) return { r: IDENTITY.r.slice(), p: [x * translation, y * translation, z * translation] };
    const c = Math.cos(angle), s = Math.sin(angle), t = 1 - c;
    return {
      p: [0, 0, 0],
      r: [
        t * x * x + c, t * x * y - s * z, t * x * z + s * y,
        t * x * y + s * z, t * y * y + c, t * y * z - s * x,
        t * x * z - s * y, t * y * z + s * x, t * z * z + c,
      ],
    };
  }

  function colorValue(value) {
    const rgba = String(value || "").trim().split(/\s+/).map(Number);
    const rgb = rgba.length >= 3 && rgba.slice(0, 3).every(Number.isFinite) ? rgba.slice(0, 3) : [0.68, 0.72, 0.78];
    return rgb.map((component) => Math.round(Math.max(0, Math.min(1, component)) * 255));
  }

  function colorFor(visual, materials) {
    const colorElement = visual.querySelector("material color");
    if (colorElement) return colorValue(colorElement.getAttribute("rgba"));
    const materialName = visual.querySelector("material")?.getAttribute("name");
    return materials.get(materialName) || [175, 185, 198];
  }

  function pushTriangle(out, a, b, c) {
    out.push(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]);
  }

  function boxGeometry(size) {
    const [x, y, z] = size.map((value) => Math.max(0.001, value / 2));
    const p = [
      [-x, -y, -z], [x, -y, -z], [x, y, -z], [-x, y, -z],
      [-x, -y, z], [x, -y, z], [x, y, z], [-x, y, z],
    ];
    const faces = [[0, 2, 1, 0, 3, 2], [4, 5, 6, 4, 6, 7], [0, 1, 5, 0, 5, 4], [3, 7, 6, 3, 6, 2], [0, 4, 7, 0, 7, 3], [1, 2, 6, 1, 6, 5]];
    const out = [];
    faces.forEach((face) => pushTriangle(out, p[face[0]], p[face[1]], p[face[2]]) || pushTriangle(out, p[face[3]], p[face[4]], p[face[5]]));
    return new Float32Array(out);
  }

  function cylinderGeometry(radius, length, segments = 20) {
    const out = [];
    const half = length / 2;
    for (let index = 0; index < segments; index += 1) {
      const a0 = index * Math.PI * 2 / segments;
      const a1 = (index + 1) * Math.PI * 2 / segments;
      const p0 = [radius * Math.cos(a0), radius * Math.sin(a0), -half];
      const p1 = [radius * Math.cos(a1), radius * Math.sin(a1), -half];
      const p2 = [p1[0], p1[1], half];
      const p3 = [p0[0], p0[1], half];
      pushTriangle(out, p0, p1, p2); pushTriangle(out, p0, p2, p3);
      pushTriangle(out, [0, 0, -half], p1, p0);
      pushTriangle(out, [0, 0, half], p3, p2);
    }
    return new Float32Array(out);
  }

  function sphereGeometry(radius, rows = 10, columns = 18) {
    const out = [];
    const point = (row, column) => {
      const phi = Math.PI * row / rows;
      const theta = Math.PI * 2 * column / columns;
      return [radius * Math.sin(phi) * Math.cos(theta), radius * Math.sin(phi) * Math.sin(theta), radius * Math.cos(phi)];
    };
    for (let row = 0; row < rows; row += 1) {
      for (let column = 0; column < columns; column += 1) {
        const a = point(row, column), b = point(row + 1, column);
        const c = point(row + 1, column + 1), d = point(row, column + 1);
        if (row > 0) pushTriangle(out, a, b, d);
        if (row < rows - 1) pushTriangle(out, d, b, c);
      }
    }
    return new Float32Array(out);
  }

  function parseBinaryStl(buffer) {
    if (buffer.byteLength < 84) return null;
    const view = new DataView(buffer);
    const count = view.getUint32(80, true);
    if (!count || 84 + count * 50 > buffer.byteLength) return null;
    const out = new Float32Array(count * 9);
    let destination = 0;
    for (let face = 0; face < count; face += 1) {
      const start = 84 + face * 50 + 12;
      for (let vertex = 0; vertex < 3; vertex += 1) {
        const offset = start + vertex * 12;
        out[destination++] = view.getFloat32(offset, true);
        out[destination++] = view.getFloat32(offset + 4, true);
        out[destination++] = view.getFloat32(offset + 8, true);
      }
    }
    return out;
  }

  function parseAsciiStl(buffer) {
    const source = new TextDecoder().decode(buffer);
    const matches = source.matchAll(/vertex\s+([-+\deE.]+)\s+([-+\deE.]+)\s+([-+\deE.]+)/gi);
    const points = [];
    for (const match of matches) {
      points.push([Number(match[1]), Number(match[2]), Number(match[3])]);
    }
    const out = [];
    for (let index = 0; index + 2 < points.length; index += 3) pushTriangle(out, points[index], points[index + 1], points[index + 2]);
    return new Float32Array(out);
  }

  function parseObj(buffer) {
    const source = new TextDecoder().decode(buffer);
    const vertices = [];
    const out = [];
    const lines = source.split(/\r?\n/);
    for (const line of lines) {
      const parts = line.trim().split(/\s+/);
      if (parts[0] === "v" && parts.length >= 4) {
        vertices.push([Number(parts[1]), Number(parts[2]), Number(parts[3])]);
      } else if (parts[0] === "f" && parts.length >= 4) {
        const indexes = parts.slice(1).map((part) => {
          const raw = Number(part.split("/")[0]);
          return raw < 0 ? vertices.length + raw : raw - 1;
        });
        for (let index = 1; index + 1 < indexes.length; index += 1) {
          if (vertices[indexes[0]] && vertices[indexes[index]] && vertices[indexes[index + 1]]) {
            pushTriangle(out, vertices[indexes[0]], vertices[indexes[index]], vertices[indexes[index + 1]]);
          }
        }
      }
    }
    return new Float32Array(out);
  }

  function parseCollada(buffer) {
    const documentNode = new DOMParser().parseFromString(new TextDecoder().decode(buffer), "application/xml");
    if (documentNode.querySelector("parsererror")) throw new Error("Could not parse a Collada robot mesh.");
    const elements = (parent, name) => Array.from(parent.getElementsByTagNameNS("*", name));
    const byId = new Map();
    elements(documentNode, "source").forEach((source) => {
      const id = source.getAttribute("id");
      const floats = elements(source, "float_array")[0];
      if (!id || !floats) return;
      const values = floats.textContent.trim().split(/\s+/).map(Number);
      const accessor = elements(source, "accessor")[0];
      byId.set(id, { values, stride: Number(accessor?.getAttribute("stride")) || 3, offset: Number(accessor?.getAttribute("offset")) || 0 });
    });
    const vertexSources = new Map();
    elements(documentNode, "vertices").forEach((vertices) => {
      const id = vertices.getAttribute("id");
      const input = elements(vertices, "input").find((entry) => entry.getAttribute("semantic") === "POSITION");
      if (id && input) vertexSources.set(id, (input.getAttribute("source") || "").replace(/^#/, ""));
    });

    const output = [];
    elements(documentNode, "geometry").forEach((geometry) => {
      const mesh = elements(geometry, "mesh")[0];
      if (!mesh) return;
      const geometryTriangles = [];
      Array.from(mesh.children).filter((child) => ["triangles", "polylist"].includes(child.localName)).forEach((primitive) => {
        const inputs = elements(primitive, "input");
        const positionInput = inputs.find((entry) => ["VERTEX", "POSITION"].includes(entry.getAttribute("semantic")));
        if (!positionInput) return;
        let sourceId = (positionInput.getAttribute("source") || "").replace(/^#/, "");
        sourceId = vertexSources.get(sourceId) || sourceId;
        const source = byId.get(sourceId);
        if (!source) return;
        const vertexOffset = Number(positionInput.getAttribute("offset")) || 0;
        const stride = Math.max(1, ...inputs.map((entry) => (Number(entry.getAttribute("offset")) || 0) + 1));
        const positionAt = (indices, record) => {
          const meshIndex = Number(indices[record * stride + vertexOffset]);
          const start = source.offset + meshIndex * source.stride;
          const point = source.values.slice(start, start + 3);
          return point.length === 3 && point.every(Number.isFinite) ? point : null;
        };
        const addPolygon = (indices, startRecord, count) => {
          const polygon = [];
          for (let index = 0; index < count; index += 1) {
            const point = positionAt(indices, startRecord + index);
            if (!point) return;
            polygon.push(point);
          }
          for (let index = 1; index + 1 < polygon.length; index += 1) {
            pushTriangle(geometryTriangles, polygon[0], polygon[index], polygon[index + 1]);
          }
        };
        elements(primitive, "p").forEach((pElement) => {
          const indices = pElement.textContent.trim().split(/\s+/).map(Number);
          if (primitive.localName === "triangles") {
            const count = Math.floor(indices.length / stride);
            for (let record = 0; record + 2 < count; record += 3) addPolygon(indices, record, 3);
          } else {
            const counts = elements(primitive, "vcount")[0]?.textContent.trim().split(/\s+/).map(Number) || [];
            let record = 0;
            counts.forEach((count) => {
              addPolygon(indices, record, count);
              record += count;
            });
          }
        });
      });
      const faceCount = Math.floor(geometryTriangles.length / 9);
      for (let face = 0; face < faceCount; face += 1) {
        const start = face * 9;
        output.push(...geometryTriangles.slice(start, start + 9));
      }
    });
    return new Float32Array(output);
  }

  class RobotModelViewer {
    constructor(canvas) {
      this.canvas = canvas;
      this.gl = canvas.getContext("webgl", { antialias: true, alpha: false, preserveDrawingBuffer: true });
      if (!this.gl) throw new Error("This browser does not provide WebGL for the robot model.");
      this.program = createProgram(this.gl);
      this.locations = {
        position: this.gl.getAttribLocation(this.program, "aPosition"),
        normal: this.gl.getAttribLocation(this.program, "aNormal"),
        mvp: this.gl.getUniformLocation(this.program, "uMvp"),
        normalMatrix: this.gl.getUniformLocation(this.program, "uNormalMatrix"),
        color: this.gl.getUniformLocation(this.program, "uColor"),
        unlit: this.gl.getUniformLocation(this.program, "uUnlit"),
      };
      this.robot = null;
      this.jointPositions = new Map();
      this.yaw = 0.78;
      this.pitch = 0.42;
      this.zoom = 1;
      this.drag = null;
      this.frameHandle = 0;
      this.meshCache = new Map();
      this.geometryCache = new WeakMap();
      this.gpuBuffers = [];
      this.gridBuffer = this.gl.createBuffer();
      this.bounds = null;
      this.gl.enable(this.gl.DEPTH_TEST);
      this.gl.depthFunc(this.gl.LEQUAL);
      this.gl.clearColor(0.067, 0.075, 0.09, 1);
      this.bindControls();
      this.resizeObserver = new ResizeObserver(() => this.resize());
      this.resizeObserver.observe(canvas.parentElement);
    }

    bindControls() {
      this.canvas.addEventListener("pointerdown", (event) => {
        if (!this.robot || event.button !== 0) return;
        this.drag = { x: event.clientX, y: event.clientY, pointer: event.pointerId };
        this.canvas.setPointerCapture(event.pointerId);
      });
      this.canvas.addEventListener("pointermove", (event) => {
        if (!this.drag || this.drag.pointer !== event.pointerId) return;
        this.yaw += (event.clientX - this.drag.x) * 0.009;
        this.pitch = Math.max(-0.35, Math.min(1.25, this.pitch + (event.clientY - this.drag.y) * 0.009));
        this.drag.x = event.clientX;
        this.drag.y = event.clientY;
        this.scheduleDraw();
      });
      ["pointerup", "pointercancel", "lostpointercapture"].forEach((name) => this.canvas.addEventListener(name, () => { this.drag = null; }));
      this.canvas.addEventListener("wheel", (event) => {
        if (!this.robot) return;
        event.preventDefault();
        this.changeZoom(Math.exp(-event.deltaY * 0.001));
      }, { passive: false });
      this.canvas.addEventListener("keydown", (event) => {
        if (!this.robot || event.altKey || event.ctrlKey || event.metaKey) return;
        const views = {
          ArrowLeft: () => { this.yaw -= 0.09; },
          ArrowRight: () => { this.yaw += 0.09; },
          ArrowUp: () => { this.pitch = Math.max(-0.35, this.pitch - 0.07); },
          ArrowDown: () => { this.pitch = Math.min(1.25, this.pitch + 0.07); },
          "+": () => this.changeZoom(1.15),
          "=": () => this.changeZoom(1.15),
          "-": () => this.changeZoom(1 / 1.15),
        };
        if (!Object.hasOwn(views, event.key)) return;
        event.preventDefault();
        views[event.key]();
        this.scheduleDraw();
      });
      this.canvas.addEventListener("dblclick", () => this.resetView());
    }

    changeZoom(factor) {
      this.zoom = Math.max(0.35, Math.min(4, this.zoom * factor));
      this.scheduleDraw();
    }

    resize() {
      const bounds = this.canvas.getBoundingClientRect();
      if (!bounds.width || !bounds.height) return;
      const ratio = Math.min(2, window.devicePixelRatio || 1);
      const width = Math.round(bounds.width * ratio);
      const height = Math.round(bounds.height * ratio);
      if (this.canvas.width !== width || this.canvas.height !== height) {
        this.canvas.width = width;
        this.canvas.height = height;
      }
      this.scheduleDraw();
    }

    resetView() {
      this.yaw = 0.78;
      this.pitch = 0.42;
      this.zoom = 1;
      this.scheduleDraw();
    }

    clear() {
      this.robot = null;
      this.bounds = null;
      this.disposeBuffers();
      this.scheduleDraw();
    }

    setJoints(joints) {
      const next = new Map();
      (joints || []).forEach((joint) => {
        if (joint && Number.isFinite(joint.position)) next.set(joint.name, joint.position);
      });
      let changed = next.size !== this.jointPositions.size;
      if (!changed) {
        for (const [name, value] of next) {
          if (Math.abs(value - (this.jointPositions.get(name) ?? value)) > 1e-4) {
            changed = true;
            break;
          }
        }
      }
      this.jointPositions = next;
      if (changed) this.scheduleDraw();
    }

    scheduleDraw() {
      if (this.frameHandle) return;
      this.frameHandle = window.requestAnimationFrame(() => {
        this.frameHandle = 0;
        this.draw();
      });
    }

    disposeBuffers() {
      this.gpuBuffers.forEach((buffers) => {
        this.gl.deleteBuffer(buffers.position);
        this.gl.deleteBuffer(buffers.normal);
      });
      this.gpuBuffers = [];
      this.geometryCache = new WeakMap();
    }

    geometryBuffers(vertices) {
      const cached = this.geometryCache.get(vertices);
      if (cached) return cached;
      const gl = this.gl;
      const normals = new Float32Array(vertices.length);
      for (let offset = 0; offset + 8 < vertices.length; offset += 9) {
        const ux = vertices[offset + 3] - vertices[offset];
        const uy = vertices[offset + 4] - vertices[offset + 1];
        const uz = vertices[offset + 5] - vertices[offset + 2];
        const vx = vertices[offset + 6] - vertices[offset];
        const vy = vertices[offset + 7] - vertices[offset + 1];
        const vz = vertices[offset + 8] - vertices[offset + 2];
        const length = Math.hypot(uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx) || 1;
        const normal = [
          (uy * vz - uz * vy) / length,
          (uz * vx - ux * vz) / length,
          (ux * vy - uy * vx) / length,
        ];
        for (let vertex = 0; vertex < 3; vertex += 1) normals.set(normal, offset + vertex * 3);
      }
      const position = gl.createBuffer();
      const normal = gl.createBuffer();
      if (!position || !normal) throw new Error("The browser could not allocate robot mesh buffers.");
      gl.bindBuffer(gl.ARRAY_BUFFER, position);
      gl.bufferData(gl.ARRAY_BUFFER, vertices, gl.STATIC_DRAW);
      gl.bindBuffer(gl.ARRAY_BUFFER, normal);
      gl.bufferData(gl.ARRAY_BUFFER, normals, gl.STATIC_DRAW);
      const result = { position, normal, count: Math.floor(vertices.length / 3) };
      this.geometryCache.set(vertices, result);
      this.gpuBuffers.push(result);
      return result;
    }

    async mesh(uri) {
      if (this.meshCache.has(uri)) return this.meshCache.get(uri);
      const request = fetch("/api/robot/mesh?uri=" + encodeURIComponent(uri), { credentials: "same-origin", cache: "force-cache" });
      const loading = (async () => {
        const response = await request;
        if (!response.ok) {
          let message = "Could not load a robot mesh.";
          try { message = (await response.json()).error || message; } catch { /* response is not JSON */ }
          throw new Error(message);
        }
        const buffer = await response.arrayBuffer();
        const extension = uri.split(/[?#]/)[0].split(".").pop().toLowerCase();
        const vertices = extension === "obj" ? parseObj(buffer) : (extension === "dae" ? parseCollada(buffer) : (parseBinaryStl(buffer) || parseAsciiStl(buffer)));
        if (!vertices.length) throw new Error("The viewer could not parse mesh " + uri.split("/").pop());
        return vertices;
      })();
      this.meshCache.set(uri, loading);
      try {
        const vertices = await loading;
        this.meshCache.set(uri, vertices);
        return vertices;
      } catch (error) {
        this.meshCache.delete(uri);
        throw error;
      }
    }

    async load(description) {
      this.disposeBuffers();
      this.robot = null;
      this.bounds = null;
      const documentNode = new DOMParser().parseFromString(description, "application/xml");
      if (documentNode.querySelector("parsererror")) throw new Error("Could not parse the active robot URDF.");
      const root = documentNode.querySelector("robot");
      if (!root) throw new Error("The active robot description has no robot element.");

      const materials = new Map();
      directChildren(root, "material").forEach((element) => {
        const color = element.querySelector("color");
        if (element.getAttribute("name") && color) materials.set(element.getAttribute("name"), colorValue(color.getAttribute("rgba")));
      });

      const links = new Map();
      const jobs = [];
      directChildren(root, "link").forEach((linkElement) => {
        const linkName = linkElement.getAttribute("name");
        if (!linkName) return;
        const visuals = [];
        linkElement.querySelectorAll(":scope > visual").forEach((visualElement) => {
          const geometry = visualElement.querySelector("geometry");
          const originElement = visualElement.querySelector("origin");
          const origin = pose(
            numbers(originElement?.getAttribute("xyz")),
            numbers(originElement?.getAttribute("rpy")),
          );
          const color = colorFor(visualElement, materials);
          const box = geometry?.querySelector("box");
          const cylinder = geometry?.querySelector("cylinder");
          const sphere = geometry?.querySelector("sphere");
          if (box) {
            visuals.push({ vertices: boxGeometry(numbers(box.getAttribute("size"), [0.1, 0.1, 0.1])), origin, color, scale: [1, 1, 1] });
          } else if (cylinder) {
            visuals.push({
              vertices: cylinderGeometry(Number(cylinder.getAttribute("radius")) || 0.05, Number(cylinder.getAttribute("length")) || 0.1),
              origin, color, scale: [1, 1, 1],
            });
          } else if (sphere) {
            visuals.push({ vertices: sphereGeometry(Number(sphere.getAttribute("radius")) || 0.05), origin, color, scale: [1, 1, 1] });
          } else {
            const meshElement = geometry?.querySelector("mesh");
            const uri = meshElement?.getAttribute("filename");
            if (uri) {
              const visual = { vertices: null, origin, color, scale: numbers(meshElement.getAttribute("scale"), [1, 1, 1]) };
              visuals.push(visual);
              jobs.push(this.mesh(uri).then((vertices) => { visual.vertices = vertices; }));
            }
          }
        });
        links.set(linkName, { name: linkName, visuals });
      });

      const joints = [];
      const childLinks = new Set();
      directChildren(root, "joint").forEach((jointElement) => {
        const parent = jointElement.querySelector("parent")?.getAttribute("link");
        const child = jointElement.querySelector("child")?.getAttribute("link");
        if (!parent || !child) return;
        childLinks.add(child);
        const originElement = jointElement.querySelector("origin");
        joints.push({
          name: jointElement.getAttribute("name"),
          type: jointElement.getAttribute("type") || "fixed",
          parent,
          child,
          axis: numbers(jointElement.querySelector("axis")?.getAttribute("xyz"), [1, 0, 0]),
          origin: pose(numbers(originElement?.getAttribute("xyz")), numbers(originElement?.getAttribute("rpy"))),
        });
      });

      this.robot = { name: root.getAttribute("name") || "Robot", links, joints, childLinks };
      await Promise.all(jobs);
      const renderableVisuals = [...links.values()].reduce(
        (count, link) => count + link.visuals.filter((visual) => visual.vertices && visual.vertices.length >= 9).length,
        0,
      );
      if (!renderableVisuals) {
        this.robot = null;
        throw new Error("The active URDF loaded without any renderable visual geometry.");
      }
      this.robot.links.forEach((link) => link.visuals.forEach((visual) => {
        if (visual.vertices && visual.vertices.length >= 9) visual.buffers = this.geometryBuffers(visual.vertices);
      }));
      this.measureBounds();
      this.robot.links.forEach((link) => link.visuals.forEach((visual) => { visual.vertices = null; }));
      this.meshCache.clear();
      this.scheduleDraw();
      return this.robot.name;
    }

    frames() {
      const frames = new Map();
      if (!this.robot) return frames;
      const children = new Map();
      this.robot.joints.forEach((joint) => {
        if (!children.has(joint.parent)) children.set(joint.parent, []);
        children.get(joint.parent).push(joint);
      });
      const visit = (linkName, frame, seen = new Set()) => {
        if (seen.has(linkName)) return;
        const nextSeen = new Set(seen);
        nextSeen.add(linkName);
        frames.set(linkName, frame);
        (children.get(linkName) || []).forEach((joint) => {
          const position = this.jointPositions.get(joint.name) || 0;
          let motion = IDENTITY;
          if (joint.type === "revolute" || joint.type === "continuous") motion = axisPose(joint.axis, position);
          else if (joint.type === "prismatic") motion = axisPose(joint.axis, 0, position);
          visit(joint.child, compose(compose(frame, joint.origin), motion), nextSeen);
        });
      };
      const roots = [...this.robot.links.keys()].filter((name) => !this.robot.childLinks.has(name));
      roots.forEach((name) => visit(name, IDENTITY));
      this.robot.links.forEach((_link, name) => { if (!frames.has(name)) visit(name, IDENTITY); });
      return frames;
    }

    measureBounds() {
      const frames = this.frames();
      const minimum = [Infinity, Infinity, Infinity];
      const maximum = [-Infinity, -Infinity, -Infinity];
      this.robot.links.forEach((link) => {
        const linkFrame = frames.get(link.name) || IDENTITY;
        link.visuals.forEach((visual) => {
          if (!visual.vertices || visual.vertices.length < 3) return;
          const frame = compose(linkFrame, visual.origin);
          for (let offset = 0; offset + 2 < visual.vertices.length; offset += 3) {
            const point = transformPoint(frame, [visual.vertices[offset], visual.vertices[offset + 1], visual.vertices[offset + 2]], visual.scale);
            point.forEach((value, axis) => {
              minimum[axis] = Math.min(minimum[axis], value);
              maximum[axis] = Math.max(maximum[axis], value);
            });
          }
        });
      });
      if (!minimum.every(Number.isFinite) || !maximum.every(Number.isFinite)) {
        throw new Error("Could not calculate the active robot model bounds.");
      }
      const center = minimum.map((value, axis) => (value + maximum[axis]) / 2);
      const extent = Math.max(maximum[0] - minimum[0], maximum[1] - minimum[1], maximum[2] - minimum[2], 0.2);
      this.bounds = { center, extent, floor: minimum[2] };
    }

    draw() {
      const gl = this.gl;
      if (!gl || !this.canvas.width || !this.canvas.height) return;
      gl.viewport(0, 0, this.canvas.width, this.canvas.height);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
      if (!this.robot || !this.bounds) return;

      const width = this.canvas.width;
      const height = this.canvas.height;
      const { center, extent, floor } = this.bounds;
      const scale = Math.min(width, height) * 0.76 / extent * this.zoom;
      const viewProjection = viewProjectionMatrix(this.yaw, this.pitch, center, extent, scale, width, height);
      const frames = this.frames();
      const glPosition = this.locations.position;
      const glNormal = this.locations.normal;
      gl.useProgram(this.program);
      gl.enableVertexAttribArray(glPosition);
      gl.enableVertexAttribArray(glNormal);
      gl.uniformMatrix4fv(this.locations.mvp, false, viewProjection);
      gl.uniformMatrix3fv(this.locations.normalMatrix, false, new Float32Array([1, 0, 0, 0, 1, 0, 0, 0, 1]));
      gl.uniform1f(this.locations.unlit, 1);
      this.drawGrid(viewProjection, center, extent, floor);
      gl.uniform1f(this.locations.unlit, 0);
      this.robot.links.forEach((link) => {
        const linkFrame = frames.get(link.name) || IDENTITY;
        link.visuals.forEach((visual) => {
          if (!visual.buffers) return;
          const frame = compose(linkFrame, visual.origin);
          gl.bindBuffer(gl.ARRAY_BUFFER, visual.buffers.position);
          gl.vertexAttribPointer(glPosition, 3, gl.FLOAT, false, 0, 0);
          gl.bindBuffer(gl.ARRAY_BUFFER, visual.buffers.normal);
          gl.vertexAttribPointer(glNormal, 3, gl.FLOAT, false, 0, 0);
          gl.uniformMatrix4fv(this.locations.mvp, false, multiply4(viewProjection, modelMatrix(frame, visual.scale)));
          gl.uniformMatrix3fv(this.locations.normalMatrix, false, normalMatrix(frame, visual.scale));
          gl.uniform3f(this.locations.color, visual.color[0] / 255, visual.color[1] / 255, visual.color[2] / 255);
          gl.drawArrays(gl.TRIANGLES, 0, visual.buffers.count);
        });
      });
    }

    drawGrid(viewProjection, center, extent, floor) {
      const gl = this.gl;
      const half = Math.max(1.5, extent * 1.4);
      const divisions = 16;
      const lines = [];
      for (let index = 0; index <= divisions; index += 1) {
        const offset = -half + (2 * half * index) / divisions;
        lines.push(center[0] - half, center[1] + offset, floor, center[0] + half, center[1] + offset, floor);
        lines.push(center[0] + offset, center[1] - half, floor, center[0] + offset, center[1] + half, floor);
      }
      gl.bindBuffer(gl.ARRAY_BUFFER, this.gridBuffer);
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(lines), gl.DYNAMIC_DRAW);
      gl.disableVertexAttribArray(this.locations.normal);
      gl.vertexAttrib3f(this.locations.normal, 0, 0, 1);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.gridBuffer);
      gl.vertexAttribPointer(this.locations.position, 3, gl.FLOAT, false, 0, 0);
      gl.uniformMatrix4fv(this.locations.mvp, false, viewProjection);
      gl.uniform3f(this.locations.color, 0.21, 0.24, 0.28);
      gl.drawArrays(gl.LINES, 0, lines.length / 3);

      const axes = new Float32Array([
        center[0] - half, center[1], floor, center[0] + half, center[1], floor,
        center[0], center[1] - half, floor, center[0], center[1] + half, floor,
      ]);
      gl.bufferData(gl.ARRAY_BUFFER, axes, gl.DYNAMIC_DRAW);
      gl.uniform3f(this.locations.color, 0.2, 0.56, 0.85);
      gl.drawArrays(gl.LINES, 0, 2);
      gl.uniform3f(this.locations.color, 0.88, 0.47, 0.23);
      gl.drawArrays(gl.LINES, 2, 2);
      gl.enableVertexAttribArray(this.locations.normal);
    }
  }

  window.RobotModelViewer = RobotModelViewer;
}());
