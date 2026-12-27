/**
 * Zero-dependency WebGL2 3D Renderer for the Freenove Hexapod V3 Emulator.
 *
 * World coordinate system (millimeters):
 *   +X = Right, +Y = Forward, +Z = Up (Ground plane at Z = 0)
 */

// ---- Minimal 4x4 Column-Major Matrix Helpers ----

function mat4Identity() {
  const m = new Float32Array(16);
  m[0] = m[5] = m[10] = m[15] = 1;
  return m;
}

function mat4Multiply(a, b) {
  const out = new Float32Array(16);
  for (let c = 0; c < 4; c++) {
    const b0 = b[c * 4], b1 = b[c * 4 + 1], b2 = b[c * 4 + 2], b3 = b[c * 4 + 3];
    out[c * 4 + 0] = a[0] * b0 + a[4] * b1 + a[8] * b2 + a[12] * b3;
    out[c * 4 + 1] = a[1] * b0 + a[5] * b1 + a[9] * b2 + a[13] * b3;
    out[c * 4 + 2] = a[2] * b0 + a[6] * b1 + a[10] * b2 + a[14] * b3;
    out[c * 4 + 3] = a[3] * b0 + a[7] * b1 + a[11] * b2 + a[15] * b3;
  }
  return out;
}

function mat4Perspective(fovyRad, aspect, near, far) {
  const f = 1.0 / Math.tan(fovyRad / 2);
  const nf = 1 / (near - far);
  const out = new Float32Array(16);
  out[0] = f / aspect;
  out[5] = f;
  out[10] = (far + near) * nf;
  out[11] = -1;
  out[14] = 2 * far * near * nf;
  return out;
}

function mat4LookAt(eye, target, up) {
  let zx = eye[0] - target[0], zy = eye[1] - target[1], zz = eye[2] - target[2];
  let len = Math.hypot(zx, zy, zz) || 1;
  zx /= len; zy /= len; zz /= len;

  let xx = up[1] * zz - up[2] * zy;
  let xy = up[2] * zx - up[0] * zz;
  let xz = up[0] * zy - up[1] * zx;
  len = Math.hypot(xx, xy, xz) || 1;
  xx /= len; xy /= len; xz /= len;

  const yx = zy * xz - zz * xy;
  const yy = zz * xx - zx * xz;
  const yz = zx * xy - zy * xx;

  const out = new Float32Array(16);
  out[0] = xx; out[4] = xy; out[8] = xz; out[12] = -(xx * eye[0] + xy * eye[1] + xz * eye[2]);
  out[1] = yx; out[5] = yy; out[9] = yz; out[13] = -(yx * eye[0] + yy * eye[1] + yz * eye[2]);
  out[2] = zx; out[6] = zy; out[10] = zz; out[14] = -(zx * eye[0] + zy * eye[1] + zz * eye[2]);
  out[3] = 0;  out[7] = 0;  out[11] = 0;  out[15] = 1;
  return out;
}

function mat4Translate(tx, ty, tz) {
  const m = mat4Identity();
  m[12] = tx; m[13] = ty; m[14] = tz;
  return m;
}

function mat4Scale(sx, sy, sz) {
  const m = mat4Identity();
  m[0] = sx; m[5] = sy; m[10] = sz;
  return m;
}

function mat4RotateX(rad) {
  const m = mat4Identity();
  const c = Math.cos(rad), s = Math.sin(rad);
  m[5] = c; m[6] = s; m[9] = -s; m[10] = c;
  return m;
}

function mat4RotateY(rad) {
  const m = mat4Identity();
  const c = Math.cos(rad), s = Math.sin(rad);
  m[0] = c; m[2] = -s; m[8] = s; m[10] = c;
  return m;
}

function mat4RotateZ(rad) {
  const m = mat4Identity();
  const c = Math.cos(rad), s = Math.sin(rad);
  m[0] = c; m[1] = s; m[4] = -s; m[5] = c;
  return m;
}

/**
 * Builds a transform matrix for a unit-Z segment (from z=0 to z=1) oriented
 * from point A to point B with cross-section scale (sx, sy).
 */
function mat4Segment(ax, ay, az, bx, by, bz, sx, sy) {
  const dx = bx - ax, dy = by - ay, dz = bz - az;
  const len = Math.hypot(dx, dy, dz);
  if (len < 1e-4) return mat4Translate(ax, ay, az);

  const zx = dx / len, zy = dy / len, zz = dz / len;
  // Choose a stable up vector not parallel to Z
  let ux = 0, uy = 0, uz = 1;
  if (Math.abs(zz) > 0.96) {
    ux = 1; uy = 0; uz = 0;
  }
  let xx = uy * zz - uz * zy;
  let xy = uz * zx - ux * zz;
  let xz = ux * zy - uy * zx;
  const xlen = Math.hypot(xx, xy, xz) || 1;
  xx /= xlen; xy /= xlen; xz /= xlen;

  const yx = zy * xz - zz * xy;
  const yy = zz * xx - zx * xz;
  const yz = zx * xy - zy * xx;

  const m = new Float32Array(16);
  m[0] = xx * sx;  m[1] = xy * sx;  m[2] = xz * sx;  m[3] = 0;
  m[4] = yx * sy;  m[5] = yy * sy;  m[6] = yz * sy;  m[7] = 0;
  m[8] = zx * len; m[9] = zy * len; m[10] = zz * len; m[11] = 0;
  m[12] = ax;      m[13] = ay;      m[14] = az;      m[15] = 1;
  return m;
}

// ---- Procedural Geometry Builders ----

function buildBoxMesh() {
  // Unit cube [-0.5, 0.5]^3 with outward normals
  const faces = [
    { n: [0, 0, 1], v: [[-0.5, -0.5, 0.5], [0.5, -0.5, 0.5], [0.5, 0.5, 0.5], [-0.5, 0.5, 0.5]] },
    { n: [0, 0, -1], v: [[-0.5, 0.5, -0.5], [0.5, 0.5, -0.5], [0.5, -0.5, -0.5], [-0.5, -0.5, -0.5]] },
    { n: [0, 1, 0], v: [[-0.5, 0.5, 0.5], [0.5, 0.5, 0.5], [0.5, 0.5, -0.5], [-0.5, 0.5, -0.5]] },
    { n: [0, -1, 0], v: [[-0.5, -0.5, -0.5], [0.5, -0.5, -0.5], [0.5, -0.5, 0.5], [-0.5, -0.5, 0.5]] },
    { n: [1, 0, 0], v: [[0.5, -0.5, 0.5], [0.5, -0.5, -0.5], [0.5, 0.5, -0.5], [0.5, 0.5, 0.5]] },
    { n: [-1, 0, 0], v: [[-0.5, -0.5, -0.5], [-0.5, -0.5, 0.5], [-0.5, 0.5, 0.5], [-0.5, 0.5, -0.5]] },
  ];
  const pos = [];
  const norm = [];
  const idx = [];
  let base = 0;
  for (const f of faces) {
    for (const p of f.v) {
      pos.push(p[0], p[1], p[2]);
      norm.push(f.n[0], f.n[1], f.n[2]);
    }
    idx.push(base, base + 1, base + 2, base, base + 2, base + 3);
    base += 4;
  }
  return { pos: new Float32Array(pos), norm: new Float32Array(norm), idx: new Uint16Array(idx) };
}

function buildUnitZBoxMesh() {
  // Box spanning x,y in [-0.5, 0.5] and z in [0, 1]
  const m = buildBoxMesh();
  for (let i = 2; i < m.pos.length; i += 3) m.pos[i] += 0.5;
  return m;
}

function buildCylinderZMesh(segments = 16, r0 = 0.5, r1 = 0.5) {
  // Cylinder along Z from z=0 to z=1
  const pos = [];
  const norm = [];
  const idx = [];
  for (let i = 0; i <= segments; i++) {
    const a = (i / segments) * Math.PI * 2;
    const ca = Math.cos(a), sa = Math.sin(a);
    pos.push(ca * r0, sa * r0, 0);
    norm.push(ca, sa, 0);
    pos.push(ca * r1, sa * r1, 1);
    norm.push(ca, sa, 0);
  }
  for (let i = 0; i < segments; i++) {
    const p = i * 2;
    idx.push(p, p + 2, p + 1, p + 1, p + 2, p + 3);
  }
  // Caps
  const bottomCenter = pos.length / 3;
  pos.push(0, 0, 0); norm.push(0, 0, -1);
  for (let i = 0; i <= segments; i++) {
    const a = (i / segments) * Math.PI * 2;
    pos.push(Math.cos(a) * r0, Math.sin(a) * r0, 0);
    norm.push(0, 0, -1);
  }
  for (let i = 0; i < segments; i++) {
    idx.push(bottomCenter, bottomCenter + 2 + i, bottomCenter + 1 + i);
  }
  const topCenter = pos.length / 3;
  pos.push(0, 0, 1); norm.push(0, 0, 1);
  for (let i = 0; i <= segments; i++) {
    const a = (i / segments) * Math.PI * 2;
    pos.push(Math.cos(a) * r1, Math.sin(a) * r1, 1);
    norm.push(0, 0, 1);
  }
  for (let i = 0; i < segments; i++) {
    idx.push(topCenter, topCenter + 1 + i, topCenter + 2 + i);
  }
  return { pos: new Float32Array(pos), norm: new Float32Array(norm), idx: new Uint16Array(idx) };
}

function buildSphereMesh(latBands = 10, lonBands = 14) {
  const pos = [];
  const norm = [];
  const idx = [];
  for (let lat = 0; lat <= latBands; lat++) {
    const theta = (lat * Math.PI) / latBands;
    const st = Math.sin(theta), ct = Math.cos(theta);
    for (let lon = 0; lon <= lonBands; lon++) {
      const phi = (lon * 2 * Math.PI) / lonBands;
      const x = Math.cos(phi) * st;
      const y = Math.sin(phi) * st;
      const z = ct;
      pos.push(x, y, z);
      norm.push(x, y, z);
    }
  }
  for (let lat = 0; lat < latBands; lat++) {
    for (let lon = 0; lon < lonBands; lon++) {
      const first = lat * (lonBands + 1) + lon;
      const second = first + lonBands + 1;
      idx.push(first, second, first + 1, second, second + 1, first + 1);
    }
  }
  return { pos: new Float32Array(pos), norm: new Float32Array(norm), idx: new Uint16Array(idx) };
}

function buildExtrudedPolygonMesh(points2D, height) {
  // Convex CCW 2D polygon extruded from z=-height/2 to z=+height/2
  const pos = [];
  const norm = [];
  const idx = [];
  const n = points2D.length;
  const hz = height / 2;

  // Top face
  const topCenter = 0;
  pos.push(0, 0, hz); norm.push(0, 0, 1);
  for (const [x, y] of points2D) {
    pos.push(x, y, hz); norm.push(0, 0, 1);
  }
  for (let i = 0; i < n; i++) {
    idx.push(topCenter, 1 + i, 1 + ((i + 1) % n));
  }

  // Bottom face
  const botCenter = pos.length / 3;
  pos.push(0, 0, -hz); norm.push(0, 0, -1);
  for (const [x, y] of points2D) {
    pos.push(x, y, -hz); norm.push(0, 0, -1);
  }
  for (let i = 0; i < n; i++) {
    idx.push(botCenter, botCenter + 1 + ((i + 1) % n), botCenter + 1 + i);
  }

  // Side walls
  for (let i = 0; i < n; i++) {
    const [x0, y0] = points2D[i];
    const [x1, y1] = points2D[(i + 1) % n];
    const ex = x1 - x0, ey = y1 - y0;
    const elen = Math.hypot(ex, ey) || 1;
    const nx = ey / elen, ny = -ex / elen;
    const base = pos.length / 3;
    pos.push(x0, y0, -hz, x1, y1, -hz, x1, y1, hz, x0, y0, hz);
    norm.push(nx, ny, 0, nx, ny, 0, nx, ny, 0, nx, ny, 0);
    idx.push(base, base + 1, base + 2, base, base + 2, base + 3);
  }
  return { pos: new Float32Array(pos), norm: new Float32Array(norm), idx: new Uint16Array(idx) };
}

function buildRingMesh(innerR, outerR, segments = 24) {
  const pos = [];
  const norm = [];
  const idx = [];
  for (let i = 0; i <= segments; i++) {
    const a = (i / segments) * Math.PI * 2;
    const ca = Math.cos(a), sa = Math.sin(a);
    pos.push(ca * innerR, sa * innerR, 0);
    norm.push(0, 0, 1);
    pos.push(ca * outerR, sa * outerR, 0);
    norm.push(0, 0, 1);
  }
  for (let i = 0; i < segments; i++) {
    const p = i * 2;
    idx.push(p, p + 1, p + 2, p + 1, p + 3, p + 2);
  }
  return { pos: new Float32Array(pos), norm: new Float32Array(norm), idx: new Uint16Array(idx) };
}

// ---- Shaders ----

const LIT_VERT = `#version 300 es
precision highp float;
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNorm;

uniform mat4 uViewProj;
uniform mat4 uModel;

out vec3 vWorldPos;
out vec3 vNormal;

void main() {
  vec4 wp = uModel * vec4(aPos, 1.0);
  vWorldPos = wp.xyz;
  vNormal = normalize(transpose(inverse(mat3(uModel))) * aNorm);
  gl_Position = uViewProj * wp;
}
`;

const LIT_FRAG = `#version 300 es
precision highp float;
in vec3 vWorldPos;
in vec3 vNormal;

uniform vec4 uColor;
uniform vec3 uCamPos;
uniform float uEmissive;

out vec4 fragColor;

void main() {
  vec3 N = normalize(vNormal);
  vec3 L1 = normalize(vec3(0.45, 0.35, 0.82));
  vec3 L2 = normalize(vec3(-0.6, -0.4, 0.5));
  vec3 V = normalize(uCamPos - vWorldPos);

  float diff1 = max(dot(N, L1), 0.0);
  float diff2 = max(dot(N, L2), 0.0) * 0.32;
  vec3 H = normalize(L1 + V);
  float spec = pow(max(dot(N, H), 0.0), 36.0) * 0.28;

  // Hemisphere ambient
  float hemi = N.z * 0.5 + 0.5;
  vec3 amb = mix(vec3(0.14, 0.17, 0.22), vec3(0.30, 0.34, 0.42), hemi);

  vec3 lit = uColor.rgb * (amb + diff1 * 0.78 + diff2) + vec3(spec);
  vec3 finalRgb = mix(lit, uColor.rgb, uEmissive);
  fragColor = vec4(finalRgb, uColor.a);
}
`;

const GROUND_VERT = `#version 300 es
precision highp float;
layout(location = 0) in vec3 aPos;
uniform mat4 uViewProj;
uniform vec2 uCenter;
out vec3 vWorldPos;
void main() {
  vec3 wp = vec3(aPos.x + uCenter.x, aPos.y + uCenter.y, 0.0);
  vWorldPos = wp;
  gl_Position = uViewProj * vec4(wp, 1.0);
}
`;

const GROUND_FRAG = `#version 300 es
precision highp float;
in vec3 vWorldPos;
uniform vec2 uCenter;
uniform vec3 uBodyPos;
out vec4 fragColor;

void main() {
  vec2 coord = vWorldPos.xy;
  // 50 mm minor grid, 250 mm major grid
  vec2 g50 = abs(fract(coord / 50.0 - 0.5) - 0.5) / fwidth(coord / 50.0);
  float line50 = 1.0 - min(min(g50.x, g50.y), 1.0);

  vec2 g250 = abs(fract(coord / 250.0 - 0.5) - 0.5) / fwidth(coord / 250.0);
  float line250 = 1.0 - min(min(g250.x, g250.y), 1.0);

  // Origin axes
  float axisX = 1.0 - min(abs(coord.y) / max(fwidth(coord.y) * 1.8, 0.5), 1.0);
  float axisY = 1.0 - min(abs(coord.x) / max(fwidth(coord.x) * 1.8, 0.5), 1.0);

  float dist = length(coord - uCenter);
  float fade = 1.0 - smoothstep(450.0, 1400.0, dist);

  vec3 base = vec3(0.085, 0.105, 0.140);
  vec3 col = base;
  col = mix(col, vec3(0.14, 0.18, 0.24), line50 * 0.65 * fade);
  col = mix(col, vec3(0.22, 0.30, 0.42), line250 * 0.85 * fade);
  col = mix(col, vec3(0.75, 0.25, 0.28), axisX * 0.75 * fade);
  col = mix(col, vec3(0.22, 0.72, 0.45), axisY * 0.75 * fade);

  // Soft shadow under chassis
  float bodyDist = length(coord - uBodyPos.xy);
  float shadowRadius = 78.0 + uBodyPos.z * 0.4;
  float shadow = 1.0 - smoothstep(20.0, shadowRadius, bodyDist);
  col *= (1.0 - shadow * 0.42);

  fragColor = vec4(col, 1.0);
}
`;

const LINE_VERT = `#version 300 es
precision highp float;
layout(location = 0) in vec3 aPos;
uniform mat4 uViewProj;
void main() {
  gl_Position = uViewProj * vec4(aPos, 1.0);
}
`;

const LINE_FRAG = `#version 300 es
precision highp float;
uniform vec4 uColor;
out vec4 fragColor;
void main() {
  fragColor = uColor;
}
`;

function compileShader(gl, type, src) {
  const s = gl.createShader(type);
  gl.shaderSource(s, src);
  gl.compileShader(s);
  if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) {
    throw new Error(gl.getShaderInfoLog(s) || "Shader compile failed");
  }
  return s;
}

function createProgram(gl, vs, fs) {
  const p = gl.createProgram();
  gl.attachShader(p, compileShader(gl, gl.VERTEX_SHADER, vs));
  gl.attachShader(p, compileShader(gl, gl.FRAGMENT_SHADER, fs));
  gl.linkProgram(p);
  if (!gl.getProgramParameter(p, gl.LINK_STATUS)) {
    throw new Error(gl.getProgramInfoLog(p) || "Program link failed");
  }
  return p;
}

function uploadMesh(gl, mesh) {
  const vao = gl.createVertexArray();
  gl.bindVertexArray(vao);

  const vbo = gl.createBuffer();
  gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
  gl.bufferData(gl.ARRAY_BUFFER, mesh.pos, gl.STATIC_DRAW);
  gl.enableVertexAttribArray(0);
  gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);

  const nbo = gl.createBuffer();
  gl.bindBuffer(gl.ARRAY_BUFFER, nbo);
  gl.bufferData(gl.ARRAY_BUFFER, mesh.norm, gl.STATIC_DRAW);
  gl.enableVertexAttribArray(1);
  gl.vertexAttribPointer(1, 3, gl.FLOAT, false, 0, 0);

  const ebo = gl.createBuffer();
  gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ebo);
  gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, mesh.idx, gl.STATIC_DRAW);

  gl.bindVertexArray(null);
  return { vao, count: mesh.idx.length };
}

export class HexapodRenderer3D {
  constructor(canvas) {
    this.canvas = canvas;
    const gl = canvas.getContext("webgl2", { antialias: true, alpha: false });
    if (!gl) {
      throw new Error("WebGL2 is not supported in this browser.");
    }
    this.gl = gl;

    this.litProg = createProgram(gl, LIT_VERT, LIT_FRAG);
    this.groundProg = createProgram(gl, GROUND_VERT, GROUND_FRAG);
    this.lineProg = createProgram(gl, LINE_VERT, LINE_FRAG);

    this.litLoc = {
      uViewProj: gl.getUniformLocation(this.litProg, "uViewProj"),
      uModel: gl.getUniformLocation(this.litProg, "uModel"),
      uColor: gl.getUniformLocation(this.litProg, "uColor"),
      uCamPos: gl.getUniformLocation(this.litProg, "uCamPos"),
      uEmissive: gl.getUniformLocation(this.litProg, "uEmissive"),
    };
    this.groundLoc = {
      uViewProj: gl.getUniformLocation(this.groundProg, "uViewProj"),
      uCenter: gl.getUniformLocation(this.groundProg, "uCenter"),
      uBodyPos: gl.getUniformLocation(this.groundProg, "uBodyPos"),
    };
    this.lineLoc = {
      uViewProj: gl.getUniformLocation(this.lineProg, "uViewProj"),
      uColor: gl.getUniformLocation(this.lineProg, "uColor"),
    };

    // Meshes
    this.box = uploadMesh(gl, buildBoxMesh());
    this.unitZBox = uploadMesh(gl, buildUnitZBoxMesh());
    this.cylZ = uploadMesh(gl, buildCylinderZMesh(14, 0.5, 0.5));
    this.taperZ = uploadMesh(gl, buildCylinderZMesh(12, 0.55, 0.25));
    this.sphere = uploadMesh(gl, buildSphereMesh(10, 14));
    this.ring = uploadMesh(gl, buildRingMesh(6.5, 11.0, 24));

    // V3 hexagonal acrylic chassis plate matching leg mounts (-35,50), (-49,0), (-35,-50), (35,-50), (49,0), (35,50)
    const platePts = [
      [-26, 62],
      [-43, 50],
      [-55, 0],
      [-43, -50],
      [-26, -62],
      [26, -62],
      [43, -50],
      [55, 0],
      [43, 50],
      [26, 62],
    ];
    this.chassisPlate = uploadMesh(gl, buildExtrudedPolygonMesh(platePts, 3.0));

    // Ground quad
    this.groundVao = gl.createVertexArray();
    gl.bindVertexArray(this.groundVao);
    const gvbo = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, gvbo);
    const G = 1600;
    gl.bufferData(
      gl.ARRAY_BUFFER,
      new Float32Array([-G, -G, 0, G, -G, 0, G, G, 0, -G, -G, 0, G, G, 0, -G, G, 0]),
      gl.STATIC_DRAW
    );
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
    gl.bindVertexArray(null);

    // Dynamic line buffer for foot trails
    this.lineVao = gl.createVertexArray();
    this.lineVbo = gl.createBuffer();
    gl.bindVertexArray(this.lineVao);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.lineVbo);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
    gl.bindVertexArray(null);

    // Orbit camera state
    this.camera = {
      yaw: -0.68,
      pitch: 0.48,
      distance: 410,
      target: [0, 0, 22],
      followRobot: true,
    };

    // Visual toggles
    this.showTrails = true;
    this.showContacts = true;

    this._initPointerControls();
  }

  setCameraPreset(preset, world = { x: 0, y: 0, z: 25 }) {
    const tx = this.camera.followRobot ? world.x : 0;
    const ty = this.camera.followRobot ? world.y : 0;
    this.camera.target = [tx, ty, 22];
    if (preset === "iso") {
      this.camera.yaw = -0.68;
      this.camera.pitch = 0.48;
      this.camera.distance = 410;
    } else if (preset === "top") {
      this.camera.yaw = 0;
      this.camera.pitch = 1.48;
      this.camera.distance = 460;
    } else if (preset === "side") {
      this.camera.yaw = Math.PI / 2;
      this.camera.pitch = 0.14;
      this.camera.distance = 360;
    } else if (preset === "front") {
      this.camera.yaw = Math.PI;
      this.camera.pitch = 0.22;
      this.camera.distance = 350;
    }
  }

  _initPointerControls() {
    let dragging = false;
    let mode = "orbit";
    let lastX = 0, lastY = 0;

    this.canvas.addEventListener("contextmenu", (e) => e.preventDefault());
    this.canvas.addEventListener("pointerdown", (e) => {
      dragging = true;
      mode = e.button === 2 || e.shiftKey ? "pan" : "orbit";
      lastX = e.clientX;
      lastY = e.clientY;
      this.canvas.setPointerCapture(e.pointerId);
    });
    this.canvas.addEventListener("pointermove", (e) => {
      if (!dragging) return;
      const dx = e.clientX - lastX;
      const dy = e.clientY - lastY;
      lastX = e.clientX;
      lastY = e.clientY;

      if (mode === "orbit") {
        this.camera.yaw -= dx * 0.007;
        this.camera.pitch = Math.max(0.06, Math.min(1.52, this.camera.pitch + dy * 0.007));
      } else {
        this.camera.followRobot = false;
        const scale = this.camera.distance * 0.0018;
        const cy = Math.cos(this.camera.yaw);
        const sy = Math.sin(this.camera.yaw);
        this.camera.target[0] -= (dx * cy - dy * sy) * scale;
        this.camera.target[1] -= (dx * sy + dy * cy) * scale;
      }
    });
    this.canvas.addEventListener("pointerup", () => {
      dragging = false;
    });
    this.canvas.addEventListener(
      "wheel",
      (e) => {
        e.preventDefault();
        const factor = e.deltaY > 0 ? 1.1 : 0.91;
        this.camera.distance = Math.max(140, Math.min(1200, this.camera.distance * factor));
      },
      { passive: false }
    );
  }

  resize() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.floor(this.canvas.clientWidth * dpr);
    const h = Math.floor(this.canvas.clientHeight * dpr);
    if (this.canvas.width !== w || this.canvas.height !== h) {
      this.canvas.width = w;
      this.canvas.height = h;
    }
  }

  _drawMesh(mesh, model, color, emissive = 0.0) {
    const gl = this.gl;
    gl.uniformMatrix4fv(this.litLoc.uModel, false, model);
    gl.uniform4fv(this.litLoc.uColor, color);
    gl.uniform1f(this.litLoc.uEmissive, emissive);
    gl.bindVertexArray(mesh.vao);
    gl.drawElements(gl.TRIANGLES, mesh.count, gl.UNSIGNED_SHORT, 0);
  }

  render(snapshot, trails, timeSec) {
    this.resize();
    const gl = this.gl;
    const w = this.canvas.width;
    const h = this.canvas.height;
    if (w === 0 || h === 0) return;

    gl.viewport(0, 0, w, h);
    gl.enable(gl.DEPTH_TEST);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    gl.clearColor(0.06, 0.075, 0.105, 1.0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

    const world = snapshot.world;
    if (this.camera.followRobot) {
      this.camera.target[0] += (world.x - this.camera.target[0]) * 0.12;
      this.camera.target[1] += (world.y - this.camera.target[1]) * 0.12;
      this.camera.target[2] = 22 + world.z * 0.35;
    }

    const cp = Math.cos(this.camera.pitch);
    const sp = Math.sin(this.camera.pitch);
    const cy = Math.cos(this.camera.yaw);
    const sy = Math.sin(this.camera.yaw);
    const eye = [
      this.camera.target[0] + this.camera.distance * cp * sy,
      this.camera.target[1] - this.camera.distance * cp * cy,
      this.camera.target[2] + this.camera.distance * sp,
    ];

    const proj = mat4Perspective((42 * Math.PI) / 180, w / h, 5, 4000);
    const view = mat4LookAt(eye, this.camera.target, [0, 0, 1]);
    const viewProj = mat4Multiply(proj, view);

    // 1. Ground plane with procedural grid + chassis shadow
    gl.useProgram(this.groundProg);
    gl.uniformMatrix4fv(this.groundLoc.uViewProj, false, viewProj);
    gl.uniform2f(this.groundLoc.uCenter, this.camera.target[0], this.camera.target[1]);
    gl.uniform3f(this.groundLoc.uBodyPos, world.x, world.y, world.z);
    gl.bindVertexArray(this.groundVao);
    gl.drawArrays(gl.TRIANGLES, 0, 6);

    // 2. Body transform matrix (matches kinematics.js bodyToWorld)
    let bodyMat = mat4Translate(world.x, world.y, world.z);
    bodyMat = mat4Multiply(bodyMat, mat4RotateZ(world.yaw));
    bodyMat = mat4Multiply(bodyMat, mat4RotateX(world.pitch));
    bodyMat = mat4Multiply(bodyMat, mat4RotateY(world.roll));

    // 3. Lit 3D geometry
    gl.useProgram(this.litProg);
    gl.uniformMatrix4fv(this.litLoc.uViewProj, false, viewProj);
    gl.uniform3fv(this.litLoc.uCamPos, eye);

    // 3a. 3D Obstacles & Steps
    if (snapshot.obstacles && snapshot.obstacles.length > 0) {
      const clippedSet = new Set(snapshot.obstacleStats?.clippedIds || []);
      for (const obs of snapshot.obstacles) {
        const w = obs.xMax - obs.xMin;
        const d = obs.yMax - obs.yMin;
        const h = obs.height;
        const ox = (obs.xMin + obs.xMax) / 2;
        const oy = (obs.yMin + obs.yMax) / 2;
        const isHit = clippedSet.has(obs.id);
        const bodyCol = isHit ? [0.85, 0.24, 0.28, 1.0] : [0.30, 0.36, 0.45, 1.0];
        const capCol = isHit ? [1.0, 0.42, 0.42, 1.0] : [0.22, 0.72, 0.68, 1.0];
        this._drawMesh(
          this.box,
          mat4Multiply(mat4Translate(ox, oy, h / 2), mat4Scale(w, d, h)),
          bodyCol,
          isHit ? 0.35 : 0.0
        );
        // Subtle 1.5 mm top surface cap for clear visual depth perception
        this._drawMesh(
          this.box,
          mat4Multiply(mat4Translate(ox, oy, h + 0.5), mat4Scale(w + 1, d + 1, 1.2)),
          capCol,
          isHit ? 0.45 : 0.15
        );
      }
    }

    // Colors
    const colAcrylic = [0.13, 0.15, 0.18, 1.0];
    const colAcrylicTop = [0.16, 0.18, 0.22, 1.0];
    const colPcb = [0.07, 0.34, 0.56, 1.0];
    const colBattery = [0.14, 0.52, 0.38, 1.0];
    const colBrass = [0.78, 0.62, 0.26, 1.0];
    const colServo = [0.22, 0.25, 0.30, 1.0];
    const colHorn = [0.85, 0.88, 0.92, 1.0];
    const colCoxa = [0.26, 0.31, 0.38, 1.0];
    const colFemur = [0.20, 0.56, 0.86, 1.0];
    const colTibia = [0.82, 0.86, 0.92, 1.0];
    const colFoot = [0.12, 0.13, 0.15, 1.0];
    const colNose = [0.15, 0.85, 0.95, 1.0];

    // Bottom & top acrylic chassis plates (bottom plate spans z = 0..3 mm so it rests flush in Sleep/Boot)
    this._drawMesh(this.chassisPlate, mat4Multiply(bodyMat, mat4Translate(0, 0, 1.5)), colAcrylic);
    this._drawMesh(this.chassisPlate, mat4Multiply(bodyMat, mat4Translate(0, 0, 26)), colAcrylicTop);

    // 6 Brass standoffs
    const standoffs = [
      [-28, 48], [-44, 0], [-28, -48],
      [28, 48], [44, 0], [28, -48],
    ];
    for (const [sx, sy] of standoffs) {
      const m = mat4Multiply(
        bodyMat,
        mat4Multiply(mat4Translate(sx, sy, 1.5), mat4Scale(4.5, 4.5, 24.5))
      );
      this._drawMesh(this.cylZ, m, colBrass);
    }

    // Controller PCB inside chassis
    this._drawMesh(
      this.box,
      mat4Multiply(bodyMat, mat4Multiply(mat4Translate(0, 2, 18), mat4Scale(62, 82, 3.5))),
      colPcb
    );

    // Dual 18650 battery pack
    this._drawMesh(
      this.box,
      mat4Multiply(bodyMat, mat4Multiply(mat4Translate(0, -4, 5), mat4Scale(40, 68, 18))),
      colBattery
    );

    // Front (+Y) direction chevron / eyes so orientation is unmistakable
    this._drawMesh(
      this.box,
      mat4Multiply(bodyMat, mat4Multiply(mat4Translate(-11, 59, 13), mat4Scale(11, 5, 9))),
      colNose,
      0.55
    );
    this._drawMesh(
      this.box,
      mat4Multiply(bodyMat, mat4Multiply(mat4Translate(11, 59, 13), mat4Scale(11, 5, 9))),
      colNose,
      0.55
    );
    this._drawMesh(
      this.box,
      mat4Multiply(bodyMat, mat4Multiply(mat4Translate(0, 48, 28.5), mat4Scale(16, 18, 2.2))),
      colNose,
      0.45
    );

    // Status LED on top plate
    const blinkOn = Math.sin(timeSec * 5.0) > -0.2;
    let ledCol = [0.2, 0.9, 0.45, 1.0]; // Active green
    if (snapshot.state === 0) ledCol = [0.95, 0.35, 0.85, 1.0]; // Install
    else if (snapshot.state === 1) ledCol = [0.2, 0.85, 0.95, 1.0]; // Calibrate
    else if (snapshot.mode === 0) ledCol = [0.98, 0.7, 0.18, 1.0]; // Sleep / Boot
    this._drawMesh(
      this.sphere,
      mat4Multiply(bodyMat, mat4Multiply(mat4Translate(0, -28, 29), mat4Scale(4.2, 4.2, 4.2))),
      blinkOn ? ledCol : [0.2, 0.22, 0.25, 1.0],
      blinkOn ? 0.85 : 0.0
    );

    // 4. All 6 Legs
    for (const leg of snapshot.legs) {
      const { p0, p1, p2, p3 } = leg.joints;

      // Joint A servo housing at hip p0
      this._drawMesh(
        this.box,
        mat4Multiply(bodyMat, mat4Multiply(mat4Translate(p0.x, p0.y, 10), mat4Scale(14, 14, 20))),
        colServo
      );
      this._drawMesh(
        this.sphere,
        mat4Multiply(bodyMat, mat4Multiply(mat4Translate(p0.x, p0.y, 0), mat4Scale(5.5, 5.5, 5.5))),
        colHorn
      );

      // Coxa link (p0 -> p1)
      this._drawMesh(
        this.unitZBox,
        mat4Multiply(bodyMat, mat4Segment(p0.x, p0.y, p0.z, p1.x, p1.y, p1.z, 9.5, 11.0)),
        colCoxa
      );

      // Joint B servo housing at femur pivot p1
      this._drawMesh(
        this.sphere,
        mat4Multiply(bodyMat, mat4Multiply(mat4Translate(p1.x, p1.y, p1.z), mat4Scale(7.2, 7.2, 7.2))),
        colServo
      );

      // Femur link (p1 -> p2, e = 55 mm)
      this._drawMesh(
        this.unitZBox,
        mat4Multiply(bodyMat, mat4Segment(p1.x, p1.y, p1.z, p2.x, p2.y, p2.z, 8.5, 12.0)),
        colFemur
      );

      // Joint C knee pivot at p2
      this._drawMesh(
        this.sphere,
        mat4Multiply(bodyMat, mat4Multiply(mat4Translate(p2.x, p2.y, p2.z), mat4Scale(6.5, 6.5, 6.5))),
        colHorn
      );

      // Tibia link (p2 -> p3, f = 70 mm)
      this._drawMesh(
        this.taperZ,
        mat4Multiply(bodyMat, mat4Segment(p2.x, p2.y, p2.z, p3.x, p3.y, p3.z, 11.5, 11.5)),
        colTibia
      );

      // Foot rubber tip at p3
      const footCol = leg.clipped
        ? [1.0, 0.22, 0.25, 1.0]
        : leg.grounded
        ? [0.18, 0.9, 0.55, 1.0]
        : [0.98, 0.65, 0.2, 1.0];
      this._drawMesh(
        this.sphere,
        mat4Multiply(bodyMat, mat4Multiply(mat4Translate(p3.x, p3.y, p3.z), mat4Scale(4.6, 4.6, 4.6))),
        footCol,
        leg.clipped ? 0.75 : 0.35
      );

      // Ground contact indicator ring on terrain surface
      if (this.showContacts) {
        const wx = bodyMat[0] * p3.x + bodyMat[4] * p3.y + bodyMat[8] * p3.z + bodyMat[12];
        const wy = bodyMat[1] * p3.x + bodyMat[5] * p3.y + bodyMat[9] * p3.z + bodyMat[13];
        const ringZ = (leg.terrainZ || 0) + 0.4;
        const ringColor = leg.clipped
          ? [1.0, 0.22, 0.25, 0.95]
          : leg.grounded
          ? [0.18, 0.92, 0.55, 0.85]
          : [0.98, 0.68, 0.20, 0.35];
        this._drawMesh(
          this.ring,
          mat4Translate(wx, wy, ringZ),
          ringColor,
          0.75
        );
      }
    }

    // 5. Optional 3D foot trajectory trails
    if (this.showTrails && trails) {
      gl.useProgram(this.lineProg);
      gl.uniformMatrix4fv(this.lineLoc.uViewProj, false, viewProj);
      gl.bindVertexArray(this.lineVao);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.lineVbo);

      const trailColors = [
        [0.30, 0.85, 1.0, 0.72],
        [0.30, 0.95, 0.65, 0.72],
        [0.55, 0.75, 1.0, 0.72],
        [1.0, 0.65, 0.30, 0.72],
        [1.0, 0.85, 0.35, 0.72],
        [1.0, 0.48, 0.55, 0.72],
      ];

      for (let i = 0; i < 6; i++) {
        const pts = trails[i];
        if (!pts || pts.length < 2) continue;
        const data = new Float32Array(pts.length * 3);
        for (let k = 0; k < pts.length; k++) {
          data[k * 3 + 0] = pts[k].x;
          data[k * 3 + 1] = pts[k].y;
          data[k * 3 + 2] = Math.max(0.8, pts[k].z);
        }
        gl.bufferData(gl.ARRAY_BUFFER, data, gl.DYNAMIC_DRAW);
        gl.uniform4fv(this.lineLoc.uColor, trailColors[i]);
        gl.drawArrays(gl.LINE_STRIP, 0, pts.length);
      }
    }

    gl.bindVertexArray(null);
  }
}
