(() => {
  'use strict';

  // ============================================================================
  // Constants & Palette
  // ============================================================================

  const CUBE_COLORS_RGB = [
    [0.95, 0.96, 0.98], // 0: White (U)
    [0.98, 0.82, 0.07], // 1: Yellow (D)
    [0.98, 0.40, 0.06], // 2: Orange (L)
    [0.86, 0.12, 0.15], // 3: Red (R)
    [0.07, 0.66, 0.28], // 4: Green (F)
    [0.09, 0.36, 0.88]  // 5: Blue (B)
  ];

  const CUBE_COLORS_CSS = [
    '#f2f5fa', // 0: White
    '#fad112', // 1: Yellow
    '#fa660f', // 2: Orange
    '#db1f26', // 3: Red
    '#12a847', // 4: Green
    '#175ce0'  // 5: Blue
  ];

  const CUBE_TRAIL_COLORS = [
    [0.22, 0.78, 0.98], // Cube 0: Cyan
    [0.98, 0.68, 0.20], // Cube 1: Amber
    [0.52, 0.88, 0.44]  // Cube 2: Mint
  ];

  // Cubie local face directions matching SPEC.md §5.1: [+X, -X, +Y, -Y, +Z, -Z]
  const LOCAL_FACE_DIRS = [
    [ 1,  0,  0],
    [-1,  0,  0],
    [ 0,  1,  0],
    [ 0, -1,  0],
    [ 0,  0,  1],
    [ 0,  0, -1]
  ];

  const TRAIL_MAX_POINTS = 45;

  const CAMERA_PRESETS = {
    front: { target: [0.0, 1.14, 0.24], yaw: 0.0,   pitch: 0.14, dist: 2.05 },
    left:  { target: [0.20, 0.98, 0.30], yaw: 0.55,  pitch: 0.22, dist: 0.68 },
    right: { target: [-0.20, 0.98, 0.30], yaw: -0.55, pitch: 0.22, dist: 0.68 },
    side:  { target: [0.0, 1.14, 0.20], yaw: 1.5708, pitch: 0.12, dist: 2.05 },
    top:   { target: [0.0, 1.10, 0.25], yaw: 0.0,   pitch: 1.38, dist: 2.15 }
  };

  // ============================================================================
  // Vector, Matrix & Quaternion Math
  // ============================================================================

  function clamp(v, lo, hi) {
    return v < lo ? lo : (v > hi ? hi : v);
  }

  function lerp(a, b, t) {
    return a + (b - a) * t;
  }

  function vec3Sub(a, b) {
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  }

  function vec3Add(a, b) {
    return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  }

  function vec3Scale(v, s) {
    return [v[0] * s, v[1] * s, v[2] * s];
  }

  function vec3Dot(a, b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  }

  function vec3Cross(a, b) {
    return [
      a[1] * b[2] - a[2] * b[1],
      a[2] * b[0] - a[0] * b[2],
      a[0] * b[1] - a[1] * b[0]
    ];
  }

  function vec3Len(v) {
    return Math.hypot(v[0], v[1], v[2]);
  }

  function vec3Norm(v) {
    const l = Math.hypot(v[0], v[1], v[2]);
    return l > 1e-8 ? [v[0] / l, v[1] / l, v[2] / l] : [0, 1, 0];
  }

  // SPEC.md quaternions are [w, x, y, z]
  function quatNorm(q) {
    const l = Math.hypot(q[0], q[1], q[2], q[3]);
    if (l < 1e-8) return [1, 0, 0, 0];
    const inv = 1 / l;
    return [q[0] * inv, q[1] * inv, q[2] * inv, q[3] * inv];
  }

  function quatConj(q) {
    return [q[0], -q[1], -q[2], -q[3]];
  }

  function quatMul(a, b) {
    const aw = a[0], ax = a[1], ay = a[2], az = a[3];
    const bw = b[0], bx = b[1], by = b[2], bz = b[3];
    return [
      aw * bw - ax * bx - ay * by - az * bz,
      aw * bx + ax * bw + ay * bz - az * by,
      aw * by - ax * bz + ay * bw + az * bx,
      aw * bz + ax * by - ay * bx + az * bw
    ];
  }

  function quatRotateVec(q, v) {
    const w = q[0], x = q[1], y = q[2], z = q[3];
    const vx = v[0], vy = v[1], vz = v[2];
    const tx = 2 * (y * vz - z * vy);
    const ty = 2 * (z * vx - x * vz);
    const tz = 2 * (x * vy - y * vx);
    return [
      vx + w * tx + (y * tz - z * ty),
      vy + w * ty + (z * tx - x * tz),
      vz + w * tz + (x * ty - y * tx)
    ];
  }

  // Quaternion rotating +Y [0, 1, 0] to unit vector dir
  function quatFromUpToDir(dir) {
    const d = vec3Norm(dir);
    const dot = d[1];
    if (dot > 0.99999) return [1, 0, 0, 0];
    if (dot < -0.99999) return [0, 1, 0, 0]; // 180 deg around X
    // cross([0,1,0], d) = [d[2], 0, -d[0]]
    return quatNorm([1 + dot, d[2], 0, -d[0]]);
  }

  // Quaternion rotating +Z [0, 0, 1] to unit vector dir (with safe orthogonal fallback)
  function quatFromAxisAngle(axis, angle) {
    const a = vec3Norm(axis);
    const half = 0.5 * angle;
    const s = Math.sin(half);
    return [Math.cos(half), a[0] * s, a[1] * s, a[2] * s];
  }

  function mat4Create() {
    return new Float32Array(16);
  }

  function mat4Identity(out) {
    out.fill(0);
    out[0] = 1;
    out[5] = 1;
    out[10] = 1;
    out[15] = 1;
    return out;
  }

  function mat4Perspective(out, fovy, aspect, near, far) {
    const f = 1.0 / Math.tan(fovy * 0.5);
    const nf = 1.0 / (near - far);
    out.fill(0);
    out[0] = f / aspect;
    out[5] = f;
    out[10] = (far + near) * nf;
    out[11] = -1;
    out[14] = 2 * far * near * nf;
    return out;
  }

  function mat4LookAt(out, eye, target, up) {
    const zx = eye[0] - target[0];
    const zy = eye[1] - target[1];
    const zz = eye[2] - target[2];
    let zLen = Math.hypot(zx, zy, zz);
    const z0 = zLen > 1e-8 ? zx / zLen : 0;
    const z1 = zLen > 1e-8 ? zy / zLen : 0;
    const z2 = zLen > 1e-8 ? zz / zLen : 1;

    let xx = up[1] * z2 - up[2] * z1;
    let xy = up[2] * z0 - up[0] * z2;
    let xz = up[0] * z1 - up[1] * z0;
    let xLen = Math.hypot(xx, xy, xz);
    if (xLen < 1e-8) {
      xx = 1; xy = 0; xz = 0; xLen = 1;
    }
    const x0 = xx / xLen, x1 = xy / xLen, x2 = xz / xLen;

    const y0 = z1 * x2 - z2 * x1;
    const y1 = z2 * x0 - z0 * x2;
    const y2 = z0 * x1 - z1 * x0;

    out[0] = x0; out[4] = x1; out[8]  = x2; out[12] = -(x0 * eye[0] + x1 * eye[1] + x2 * eye[2]);
    out[1] = y0; out[5] = y1; out[9]  = y2; out[13] = -(y0 * eye[0] + y1 * eye[1] + y2 * eye[2]);
    out[2] = z0; out[6] = z1; out[10] = z2; out[14] = -(z0 * eye[0] + z1 * eye[1] + z2 * eye[2]);
    out[3] = 0;  out[7] = 0;  out[11] = 0;  out[15] = 1;
    return out;
  }

  function mat4FromPosQuatScale(out, pos, quat, scale) {
    const q = quatNorm(quat);
    const w = q[0], x = q[1], y = q[2], z = q[3];
    const x2 = x + x, y2 = y + y, z2 = z + z;
    const xx = x * x2, xy = x * y2, xz = x * z2;
    const yy = y * y2, yz = y * z2, zz = z * z2;
    const wx = w * x2, wy = w * y2, wz = w * z2;

    const sx = scale[0], sy = scale[1], sz = scale[2];

    out[0]  = (1 - (yy + zz)) * sx;
    out[1]  = (xy + wz) * sx;
    out[2]  = (xz - wy) * sx;
    out[3]  = 0;

    out[4]  = (xy - wz) * sy;
    out[5]  = (1 - (xx + zz)) * sy;
    out[6]  = (yz + wx) * sy;
    out[7]  = 0;

    out[8]  = (xz + wy) * sz;
    out[9]  = (yz - wx) * sz;
    out[10] = (1 - (xx + yy)) * sz;
    out[11] = 0;

    out[12] = pos[0];
    out[13] = pos[1];
    out[14] = pos[2];
    out[15] = 1;
    return out;
  }

  function mat3NormalFromMat4(out, m) {
    const a00 = m[0], a01 = m[1], a02 = m[2];
    const a10 = m[4], a11 = m[5], a12 = m[6];
    const a20 = m[8], a21 = m[9], a22 = m[10];

    const b01 = a22 * a11 - a12 * a21;
    const b11 = -a22 * a10 + a12 * a20;
    const b21 = a21 * a10 - a11 * a20;

    let det = a00 * b01 + a01 * b11 + a02 * b21;
    if (Math.abs(det) < 1e-12) {
      out[0] = 1; out[1] = 0; out[2] = 0;
      out[3] = 0; out[4] = 1; out[5] = 0;
      out[6] = 0; out[7] = 0; out[8] = 1;
      return out;
    }
    det = 1.0 / det;
    out[0] = b01 * det;
    out[1] = b11 * det;
    out[2] = b21 * det;
    out[3] = (-a22 * a01 + a02 * a21) * det;
    out[4] = (a22 * a00 - a02 * a20) * det;
    out[5] = (-a21 * a00 + a01 * a20) * det;
    out[6] = (a12 * a01 - a02 * a11) * det;
    out[7] = (-a12 * a00 + a02 * a10) * det;
    out[8] = (a11 * a00 - a01 * a10) * det;
    return out;
  }

  // ============================================================================
  // GLSL ES 3.00 Shaders
  // ============================================================================

  const LIT_VS = `#version 300 es
layout(location = 0) in vec3 a_pos;
layout(location = 1) in vec3 a_normal;

uniform mat4 u_proj;
uniform mat4 u_view;
uniform mat4 u_model;
uniform mat3 u_normalMat;

out vec3 v_worldPos;
out vec3 v_normal;

void main() {
  vec4 world = u_model * vec4(a_pos, 1.0);
  v_worldPos = world.xyz;
  v_normal = normalize(u_normalMat * a_normal);
  gl_Position = u_proj * u_view * world;
}
`;

  const LIT_FS = `#version 300 es
precision highp float;

in vec3 v_worldPos;
in vec3 v_normal;

uniform vec3 u_camPos;
uniform vec3 u_color;
uniform float u_roughness;
uniform float u_metalness;
uniform vec3 u_emissive;
uniform float u_alpha;

out vec4 fragColor;

void main() {
  vec3 N = normalize(v_normal);
  vec3 V = normalize(u_camPos - v_worldPos);

  // Studio 3-point lighting
  vec3 L1 = normalize(vec3(0.55, 0.85, 0.65));
  vec3 C1 = vec3(1.05, 1.02, 0.98);

  vec3 L2 = normalize(vec3(-0.70, 0.45, -0.55));
  vec3 C2 = vec3(0.45, 0.62, 0.85);

  vec3 L3 = normalize(vec3(0.0, -0.60, 0.80));
  vec3 C3 = vec3(0.22, 0.28, 0.36);

  float rough = clamp(u_roughness, 0.06, 1.0);
  float shininess = mix(180.0, 12.0, rough);
  float specGain = mix(0.95, 0.12, rough);

  vec3 base = u_color;
  vec3 diffColor = base * (1.0 - 0.65 * u_metalness);
  vec3 specTint = mix(vec3(1.0), base, u_metalness);

  // Key light
  float ndl1 = max(dot(N, L1), 0.0);
  vec3 H1 = normalize(L1 + V);
  float spec1 = pow(max(dot(N, H1), 0.0), shininess) * specGain * (ndl1 > 0.0 ? 1.0 : 0.0);

  // Cool rim / fill
  float ndl2 = max(dot(N, L2), 0.0);
  vec3 H2 = normalize(L2 + V);
  float spec2 = pow(max(dot(N, H2), 0.0), shininess * 0.6) * specGain * 0.5 * (ndl2 > 0.0 ? 1.0 : 0.0);

  // Subtle bounce
  float ndl3 = max(dot(N, L3), 0.0);

  // Sky / ground hemisphere ambient
  float hemi = 0.5 * N.y + 0.5;
  vec3 ambient = mix(vec3(0.08, 0.10, 0.14), vec3(0.24, 0.29, 0.38), hemi) * base;

  // Fresnel rim
  float fresnel = pow(1.0 - max(dot(N, V), 0.0), 4.0);
  vec3 rim = mix(vec3(0.22, 0.32, 0.48), specTint, 0.5) * fresnel * (0.28 * (1.0 - 0.5 * rough));

  vec3 lit = ambient
    + C1 * (diffColor * ndl1 + specTint * spec1)
    + C2 * (diffColor * ndl2 * 0.55 + specTint * spec2)
    + C3 * (diffColor * ndl3 * 0.45)
    + rim
    + u_emissive;

  // Soft tone map + sRGB gamma
  vec3 mapped = lit / (lit + vec3(0.85));
  vec3 gamma = pow(max(mapped, vec3(0.0)), vec3(1.0 / 2.2));
  fragColor = vec4(gamma, u_alpha);
}
`;

  const FLOOR_VS = `#version 300 es
layout(location = 0) in vec3 a_pos;

uniform mat4 u_proj;
uniform mat4 u_view;

out vec2 v_xz;

void main() {
  v_xz = a_pos.xz;
  gl_Position = u_proj * u_view * vec4(a_pos, 1.0);
}
`;

  const FLOOR_FS = `#version 300 es
precision highp float;

in vec2 v_xz;

out vec4 fragColor;

float gridLine(vec2 coord, float scale, float thickness) {
  vec2 p = coord / scale;
  vec2 grid = abs(fract(p - 0.5) - 0.5) / max(fwidth(p), vec2(0.0002));
  float d = min(grid.x, grid.y);
  return 1.0 - clamp(d / thickness, 0.0, 1.0);
}

void main() {
  float r = length(v_xz);
  float fade = 1.0 - smoothstep(1.2, 4.2, r);
  if (fade <= 0.002) discard;

  float minor = gridLine(v_xz, 0.10, 1.1);
  float major = gridLine(v_xz, 0.50, 1.4);

  vec3 base = vec3(0.048, 0.064, 0.095);
  vec3 col = mix(base, vec3(0.11, 0.15, 0.22), minor * 0.55);
  col = mix(col, vec3(0.20, 0.28, 0.40), major * 0.78);

  // Subtle origin axis highlights
  vec2 axisWidth = max(fwidth(v_xz), vec2(0.0005));
  float xAxis = 1.0 - clamp(abs(v_xz.y) / (axisWidth.y * 1.6), 0.0, 1.0);
  float zAxis = 1.0 - clamp(abs(v_xz.x) / (axisWidth.x * 1.6), 0.0, 1.0);
  col = mix(col, vec3(0.65, 0.24, 0.26), xAxis * 0.55);
  col = mix(col, vec3(0.22, 0.48, 0.78), zAxis * 0.55);

  fragColor = vec4(col, fade * 0.85);
}
`;

  const LINE_VS = `#version 300 es
layout(location = 0) in vec3 a_pos;
layout(location = 1) in vec4 a_color;

uniform mat4 u_proj;
uniform mat4 u_view;

out vec4 v_color;

void main() {
  v_color = a_color;
  gl_Position = u_proj * u_view * vec4(a_pos, 1.0);
}
`;

  const LINE_FS = `#version 300 es
precision highp float;

in vec4 v_color;
out vec4 fragColor;

void main() {
  fragColor = v_color;
}
`;

  // ============================================================================
  // WebGL2 Helpers & Procedural Geometry
  // ============================================================================

  function compileShader(gl, type, source, label) {
    const shader = gl.createShader(type);
    gl.shaderSource(shader, source);
    gl.compileShader(shader);
    if (!gl.getShaderParameter(shader, gl.COMPILE_STATUS)) {
      const log = gl.getShaderInfoLog(shader) || 'Unknown shader compile error';
      gl.deleteShader(shader);
      throw new Error(`Shader compile error (${label}): ${log}`);
    }
    return shader;
  }

  function createProgram(gl, vsSrc, fsSrc, label) {
    const vs = compileShader(gl, gl.VERTEX_SHADER, vsSrc, `${label}:VS`);
    const fs = compileShader(gl, gl.FRAGMENT_SHADER, fsSrc, `${label}:FS`);
    const prog = gl.createProgram();
    gl.attachShader(prog, vs);
    gl.attachShader(prog, fs);
    gl.linkProgram(prog);
    gl.deleteShader(vs);
    gl.deleteShader(fs);
    if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) {
      const log = gl.getProgramInfoLog(prog) || 'Unknown program link error';
      gl.deleteProgram(prog);
      throw new Error(`Program link error (${label}): ${log}`);
    }
    return prog;
  }

  function buildIndexedMesh(gl, positions, normals, indices) {
    const vao = gl.createVertexArray();
    gl.bindVertexArray(vao);

    const posBuf = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, posBuf);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(positions), gl.STATIC_DRAW);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);

    const normBuf = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, normBuf);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(normals), gl.STATIC_DRAW);
    gl.enableVertexAttribArray(1);
    gl.vertexAttribPointer(1, 3, gl.FLOAT, false, 0, 0);

    const idxBuf = gl.createBuffer();
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, idxBuf);
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, new Uint16Array(indices), gl.STATIC_DRAW);

    gl.bindVertexArray(null);
    return { vao, count: indices.length };
  }

  function createUnitBoxMesh(gl) {
    const p = [];
    const n = [];
    const idx = [];
    const faces = [
      // +X
      { norm: [1, 0, 0], verts: [[0.5, -0.5, 0.5], [0.5, -0.5, -0.5], [0.5, 0.5, -0.5], [0.5, 0.5, 0.5]] },
      // -X
      { norm: [-1, 0, 0], verts: [[-0.5, -0.5, -0.5], [-0.5, -0.5, 0.5], [-0.5, 0.5, 0.5], [-0.5, 0.5, -0.5]] },
      // +Y
      { norm: [0, 1, 0], verts: [[-0.5, 0.5, 0.5], [0.5, 0.5, 0.5], [0.5, 0.5, -0.5], [-0.5, 0.5, -0.5]] },
      // -Y
      { norm: [0, -1, 0], verts: [[-0.5, -0.5, -0.5], [0.5, -0.5, -0.5], [0.5, -0.5, 0.5], [-0.5, -0.5, 0.5]] },
      // +Z
      { norm: [0, 0, 1], verts: [[-0.5, -0.5, 0.5], [0.5, -0.5, 0.5], [0.5, 0.5, 0.5], [-0.5, 0.5, 0.5]] },
      // -Z
      { norm: [0, 0, -1], verts: [[0.5, -0.5, -0.5], [-0.5, -0.5, -0.5], [-0.5, 0.5, -0.5], [0.5, 0.5, -0.5]] }
    ];
    for (let f = 0; f < 6; f++) {
      const base = f * 4;
      const face = faces[f];
      for (let v = 0; v < 4; v++) {
        p.push(face.verts[v][0], face.verts[v][1], face.verts[v][2]);
        n.push(face.norm[0], face.norm[1], face.norm[2]);
      }
      idx.push(base, base + 1, base + 2, base, base + 2, base + 3);
    }
    return buildIndexedMesh(gl, p, n, idx);
  }

  function createUnitQuadMesh(gl) {
    // 1x1 quad at z = 0 facing +Z
    const p = [
      -0.5, -0.5, 0,
       0.5, -0.5, 0,
       0.5,  0.5, 0,
      -0.5,  0.5, 0
    ];
    const n = [
      0, 0, 1,
      0, 0, 1,
      0, 0, 1,
      0, 0, 1
    ];
    const idx = [0, 1, 2, 0, 2, 3];
    return buildIndexedMesh(gl, p, n, idx);
  }

  function createUnitCylinderMesh(gl, segments = 20) {
    const p = [];
    const n = [];
    const idx = [];

    // Side ring vertices
    for (let i = 0; i <= segments; i++) {
      const theta = (i / segments) * Math.PI * 2;
      const cx = Math.cos(theta);
      const cz = Math.sin(theta);
      p.push(cx, -0.5, cz);
      n.push(cx, 0, cz);
      p.push(cx, 0.5, cz);
      n.push(cx, 0, cz);
    }
    for (let i = 0; i < segments; i++) {
      const a = i * 2;
      const b = a + 1;
      const c = a + 2;
      const d = a + 3;
      idx.push(a, b, d, a, d, c);
    }

    // Top cap
    const topCenter = p.length / 3;
    p.push(0, 0.5, 0);
    n.push(0, 1, 0);
    for (let i = 0; i <= segments; i++) {
      const theta = (i / segments) * Math.PI * 2;
      p.push(Math.cos(theta), 0.5, Math.sin(theta));
      n.push(0, 1, 0);
    }
    for (let i = 0; i < segments; i++) {
      idx.push(topCenter, topCenter + i + 2, topCenter + i + 1);
    }

    // Bottom cap
    const botCenter = p.length / 3;
    p.push(0, -0.5, 0);
    n.push(0, -1, 0);
    for (let i = 0; i <= segments; i++) {
      const theta = (i / segments) * Math.PI * 2;
      p.push(Math.cos(theta), -0.5, Math.sin(theta));
      n.push(0, -1, 0);
    }
    for (let i = 0; i < segments; i++) {
      idx.push(botCenter, botCenter + i + 1, botCenter + i + 2);
    }

    return buildIndexedMesh(gl, p, n, idx);
  }

  function createUnitSphereMesh(gl, latBands = 12, lonBands = 20) {
    const p = [];
    const n = [];
    const idx = [];

    for (let lat = 0; lat <= latBands; lat++) {
      const theta = (lat * Math.PI) / latBands;
      const sinT = Math.sin(theta);
      const cosT = Math.cos(theta);
      for (let lon = 0; lon <= lonBands; lon++) {
        const phi = (lon * 2 * Math.PI) / lonBands;
        const x = Math.cos(phi) * sinT;
        const y = cosT;
        const z = Math.sin(phi) * sinT;
        p.push(x, y, z);
        n.push(x, y, z);
      }
    }

    const stride = lonBands + 1;
    for (let lat = 0; lat < latBands; lat++) {
      for (let lon = 0; lon < lonBands; lon++) {
        const first = lat * stride + lon;
        const second = first + stride;
        idx.push(first, first + 1, second, second, first + 1, second + 1);
      }
    }
    return buildIndexedMesh(gl, p, n, idx);
  }

  function createUnitConeMesh(gl, segments = 16) {
    // Base at y = 0 (radius 1), apex at y = 1
    const p = [];
    const n = [];
    const idx = [];

    const slope = 1.0 / Math.hypot(1.0, 1.0);
    for (let i = 0; i <= segments; i++) {
      const theta = (i / segments) * Math.PI * 2;
      const cx = Math.cos(theta);
      const cz = Math.sin(theta);
      p.push(cx, 0, cz);
      n.push(cx * slope, slope, cz * slope);
      p.push(0, 1, 0);
      n.push(cx * slope, slope, cz * slope);
    }
    for (let i = 0; i < segments; i++) {
      const a = i * 2;
      const b = a + 1;
      const c = a + 2;
      idx.push(a, b, c);
    }

    const baseCenter = p.length / 3;
    p.push(0, 0, 0);
    n.push(0, -1, 0);
    for (let i = 0; i <= segments; i++) {
      const theta = (i / segments) * Math.PI * 2;
      p.push(Math.cos(theta), 0, Math.sin(theta));
      n.push(0, -1, 0);
    }
    for (let i = 0; i < segments; i++) {
      idx.push(baseCenter, baseCenter + i + 1, baseCenter + i + 2);
    }

    return buildIndexedMesh(gl, p, n, idx);
  }

  function createDiscMesh(gl, segments = 24) {
    // Unit disc in XZ plane at y = 0 facing +Y
    const p = [0, 0, 0];
    const n = [0, 1, 0];
    const idx = [];
    for (let i = 0; i <= segments; i++) {
      const theta = (i / segments) * Math.PI * 2;
      p.push(Math.cos(theta), 0, Math.sin(theta));
      n.push(0, 1, 0);
    }
    for (let i = 0; i < segments; i++) {
      idx.push(0, i + 2, i + 1);
    }
    return buildIndexedMesh(gl, p, n, idx);
  }

  function createFloorMesh(gl) {
    const S = 4.6;
    const vao = gl.createVertexArray();
    gl.bindVertexArray(vao);
    const buf = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, buf);
    gl.bufferData(
      gl.ARRAY_BUFFER,
      new Float32Array([
        -S, 0, -S,
         S, 0, -S,
         S, 0,  S,
        -S, 0, -S,
         S, 0,  S,
        -S, 0,  S
      ]),
      gl.STATIC_DRAW
    );
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
    gl.bindVertexArray(null);
    return { vao, count: 6 };
  }

  // Local sticker face rotation quaternions (taking +Z quad to each of 6 faces)
  const STICKER_FACE_QUATS = [
    quatFromAxisAngle([0, 1, 0],  Math.PI * 0.5),  // +X
    quatFromAxisAngle([0, 1, 0], -Math.PI * 0.5),  // -X
    quatFromAxisAngle([1, 0, 0], -Math.PI * 0.5),  // +Y
    quatFromAxisAngle([1, 0, 0],  Math.PI * 0.5),  // -Y
    [1, 0, 0, 0],                                  // +Z
    quatFromAxisAngle([0, 1, 0],  Math.PI)         // -Z
  ];

  // ============================================================================
  // Main Viewer State & Application
  // ============================================================================

  const state = {
    simState: null,
    telemetry: null,
    connected: false,
    lastSimTime: -1,

    showForces: true,
    showTrails: true,
    showGrid: true,

    trails: [[], [], []],

    // Camera orbit/pan/zoom
    cam: {
      target: [0.0, 1.14, 0.24],
      yaw: 0.0,
      pitch: 0.14,
      dist: 2.05,
      animGoal: null
    },

    pointer: {
      dragging: false,
      mode: 'orbit',
      lastX: 0,
      lastY: 0
    },

    userEditingSeed: false,
    userDraggingSpeed: false
  };

  // DOM References
  const dom = {
    canvas: document.getElementById('gl-canvas'),
    webglError: document.getElementById('webgl-error'),
    connPill: document.getElementById('conn-pill'),
    connText: document.getElementById('conn-text'),
    btnPlay: document.getElementById('btn-play'),
    btnStep: document.getElementById('btn-step'),
    speedPresets: document.getElementById('speed-presets'),
    speedSlider: document.getElementById('speed-slider'),
    speedVal: document.getElementById('speed-val'),
    seedInput: document.getElementById('seed-input'),
    btnScramble: document.getElementById('btn-scramble'),
    btnForces: document.getElementById('btn-forces'),
    btnTrails: document.getElementById('btn-trails'),
    btnGrid: document.getElementById('btn-grid'),
    camPresets: document.getElementById('cam-presets'),
    chipActiveCube: document.getElementById('chip-active-cube'),
    chipSimTime: document.getElementById('chip-sim-time'),
    chipContacts: document.getElementById('chip-contacts'),
    integrityBadge: document.getElementById('integrity-badge'),
    statSimTime: document.getElementById('stat-sim-time'),
    statSteps: document.getElementById('stat-steps'),
    statDrops: document.getElementById('stat-drops'),
    statMultiplexes: document.getElementById('stat-multiplexes'),
    statCatchesThrows: document.getElementById('stat-catches-throws'),
    statTurns: document.getElementById('stat-turns'),
    audSnap: document.getElementById('aud-snap'),
    audMut: document.getElementById('aud-mut'),
    audZero: document.getElementById('aud-zero'),
    audCone: document.getElementById('aud-cone'),
    audFk: document.getElementById('aud-fk'),
    audRes: document.getElementById('aud-res'),
    cubesContainer: document.getElementById('cubes-container')
  };

  // ============================================================================
  // HUD Cube Cards Builder (Stable DOM Elements, Zero InnerHTML Churn)
  // ============================================================================

  const cubeCardNodes = [];

  function initCubeCards() {
    const faceNames = ['u', 'l', 'f', 'r', 'b', 'd'];
    dom.cubesContainer.innerHTML = '';

    for (let i = 0; i < 3; i++) {
      const card = document.createElement('div');
      card.className = 'cube-card';

      const header = document.createElement('div');
      header.className = 'card-header';
      const title = document.createElement('h3');
      title.className = 'cube-title';
      title.textContent = `Cube ${i}`;
      const badge = document.createElement('span');
      badge.className = 'badge badge-queued';
      badge.textContent = 'QUEUED';
      header.appendChild(title);
      header.appendChild(badge);

      const body = document.createElement('div');
      body.className = 'cube-body';

      const info = document.createElement('div');
      info.className = 'cube-info';

      const rowFaces = document.createElement('div');
      rowFaces.className = 'cube-stat-row';
      rowFaces.innerHTML = '<span>Solved Faces</span>';
      const valFaces = document.createElement('span');
      valFaces.className = 'mono';
      valFaces.textContent = '0 / 6';
      rowFaces.appendChild(valFaces);

      const rowMoves = document.createElement('div');
      rowMoves.className = 'cube-stat-row';
      rowMoves.innerHTML = '<span>Moves Remaining</span>';
      const valMoves = document.createElement('span');
      valMoves.className = 'mono';
      valMoves.textContent = '0';
      rowMoves.appendChild(valMoves);

      const rowNext = document.createElement('div');
      rowNext.className = 'cube-stat-row';
      rowNext.innerHTML = '<span>Next Move</span>';
      const valNext = document.createElement('span');
      valNext.className = 'move-pill empty mono';
      valNext.textContent = '--';
      rowNext.appendChild(valNext);

      const progress = document.createElement('div');
      progress.className = 'face-progress';
      const segs = [];
      for (let s = 0; s < 6; s++) {
        const seg = document.createElement('div');
        seg.className = 'face-seg';
        progress.appendChild(seg);
        segs.push(seg);
      }

      info.appendChild(rowFaces);
      info.appendChild(rowMoves);
      info.appendChild(rowNext);
      info.appendChild(progress);

      const net = document.createElement('div');
      net.className = 'cube-net';
      const faceCells = {};
      for (const fname of faceNames) {
        const fDiv = document.createElement('div');
        fDiv.className = `net-face net-face-${fname}`;
        fDiv.title = fname.toUpperCase();
        const cells = [];
        for (let c = 0; c < 9; c++) {
          const cell = document.createElement('div');
          cell.className = 'net-cell';
          fDiv.appendChild(cell);
          cells.push(cell);
        }
        net.appendChild(fDiv);
        faceCells[fname] = cells;
      }

      body.appendChild(info);
      body.appendChild(net);
      card.appendChild(header);
      card.appendChild(body);
      dom.cubesContainer.appendChild(card);

      cubeCardNodes.push({
        card,
        badge,
        valFaces,
        valMoves,
        valNext,
        segs,
        faceCells
      });
    }
  }

  // Extract 6 x 9 sticker grid from cubies in cube-local space
  function updateCubeNetDOM(cube, faceCells) {
    if (!cube || !Array.isArray(cube.cubies) || cube.cubies.length === 0) return;

    const cPos = cube.pos || [0, 0, 0];
    const cQuat = quatNorm(cube.quat || [1, 0, 0, 0]);
    const cQuatInv = quatConj(cQuat);

    // Detect if cubie.pos is already world-space or cube-local
    const p0 = cube.cubies[0].pos || [0, 0, 0];
    const isWorld = vec3Len(vec3Sub(p0, cPos)) < 0.06;

    // 6 faces: normal in cube local frame, right axis, down axis
    // Matches cube_state.hpp (U:+Y, D:-Y, L:+X, R:-X, F:+Z, B:-Z) and CSS net (.net-face-l left of f, r right of f)
    const netSpec = [
      { key: 'u', n: [ 0,  1,  0], r: [-1,  0,  0], d: [ 0,  0,  1] },
      { key: 'd', n: [ 0, -1,  0], r: [-1,  0,  0], d: [ 0,  0, -1] },
      { key: 'f', n: [ 0,  0,  1], r: [-1,  0,  0], d: [ 0, -1,  0] },
      { key: 'b', n: [ 0,  0, -1], r: [ 1,  0,  0], d: [ 0, -1,  0] },
      { key: 'l', n: [ 1,  0,  0], r: [ 0,  0,  1], d: [ 0, -1,  0] },
      { key: 'r', n: [-1,  0,  0], r: [ 0,  0, -1], d: [ 0, -1,  0] }
    ];

    const grids = {
      u: new Array(9).fill(-1),
      d: new Array(9).fill(-1),
      f: new Array(9).fill(-1),
      b: new Array(9).fill(-1),
      l: new Array(9).fill(-1),
      r: new Array(9).fill(-1)
    };

    for (let i = 0; i < cube.cubies.length; i++) {
      const cubie = cube.cubies[i];
      if (!cubie.stickers || cubie.stickers.length < 6) continue;

      let localPos;
      let localQuat;
      if (isWorld) {
        localPos = quatRotateVec(cQuatInv, vec3Sub(cubie.pos, cPos));
        localQuat = quatMul(cQuatInv, quatNorm(cubie.quat || [1, 0, 0, 0]));
      } else {
        localPos = cubie.pos;
        localQuat = quatNorm(cubie.quat || [1, 0, 0, 0]);
      }

      const ix = clamp(Math.round(localPos[0] / 0.019), -1, 1);
      const iy = clamp(Math.round(localPos[1] / 0.019), -1, 1);
      const iz = clamp(Math.round(localPos[2] / 0.019), -1, 1);
      const lattice = [ix, iy, iz];

      for (let f = 0; f < 6; f++) {
        const sticker = cubie.stickers[f];
        if (sticker < 0) continue;

        const dirInCube = quatRotateVec(localQuat, LOCAL_FACE_DIRS[f]);
        // Find matching cube face
        for (let s = 0; s < 6; s++) {
          const spec = netSpec[s];
          if (vec3Dot(dirInCube, spec.n) > 0.7) {
            const col = clamp(Math.round(vec3Dot(lattice, spec.r)) + 1, 0, 2);
            const row = clamp(Math.round(vec3Dot(lattice, spec.d)) + 1, 0, 2);
            grids[spec.key][row * 3 + col] = sticker;
            break;
          }
        }
      }
    }

    for (let s = 0; s < 6; s++) {
      const key = netSpec[s].key;
      const cells = faceCells[key];
      const arr = grids[key];
      for (let k = 0; k < 9; k++) {
        const cid = arr[k];
        cells[k].style.backgroundColor = (cid >= 0 && cid < 6) ? CUBE_COLORS_CSS[cid] : '#1e293b';
      }
    }
  }

  // ============================================================================
  // WebGL2 Renderer
  // ============================================================================

  class StudioRenderer {
    constructor(canvas) {
      this.canvas = canvas;
      const gl = canvas.getContext('webgl2', {
        antialias: true,
        alpha: false,
        powerPreference: 'high-performance'
      });
      if (!gl) {
        throw new Error('WebGL2 is not supported or disabled in this browser.');
      }
      this.gl = gl;

      // Compile programs
      this.litProg = createProgram(gl, LIT_VS, LIT_FS, 'LitStudio');
      this.floorProg = createProgram(gl, FLOOR_VS, FLOOR_FS, 'FloorGrid');
      this.lineProg = createProgram(gl, LINE_VS, LINE_FS, 'LineVectors');

      // Cache uniform locations
      this.uLit = {
        proj: gl.getUniformLocation(this.litProg, 'u_proj'),
        view: gl.getUniformLocation(this.litProg, 'u_view'),
        model: gl.getUniformLocation(this.litProg, 'u_model'),
        normalMat: gl.getUniformLocation(this.litProg, 'u_normalMat'),
        camPos: gl.getUniformLocation(this.litProg, 'u_camPos'),
        color: gl.getUniformLocation(this.litProg, 'u_color'),
        roughness: gl.getUniformLocation(this.litProg, 'u_roughness'),
        metalness: gl.getUniformLocation(this.litProg, 'u_metalness'),
        emissive: gl.getUniformLocation(this.litProg, 'u_emissive'),
        alpha: gl.getUniformLocation(this.litProg, 'u_alpha')
      };
      this.uFloor = {
        proj: gl.getUniformLocation(this.floorProg, 'u_proj'),
        view: gl.getUniformLocation(this.floorProg, 'u_view')
      };
      this.uLine = {
        proj: gl.getUniformLocation(this.lineProg, 'u_proj'),
        view: gl.getUniformLocation(this.lineProg, 'u_view')
      };

      // Build static procedural meshes
      this.meshes = {
        box: createUnitBoxMesh(gl),
        quad: createUnitQuadMesh(gl),
        cylinder: createUnitCylinderMesh(gl, 20),
        sphere: createUnitSphereMesh(gl, 12, 18),
        cone: createUnitConeMesh(gl, 14),
        disc: createDiscMesh(gl, 24),
        floor: createFloorMesh(gl)
      };

      // Dynamic line vertex buffer: [x, y, z, r, g, b, a]
      this.lineVao = gl.createVertexArray();
      gl.bindVertexArray(this.lineVao);
      this.lineBuf = gl.createBuffer();
      gl.bindBuffer(gl.ARRAY_BUFFER, this.lineBuf);
      gl.bufferData(gl.ARRAY_BUFFER, 4096 * 7 * 4, gl.DYNAMIC_DRAW);
      gl.enableVertexAttribArray(0);
      gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 28, 0);
      gl.enableVertexAttribArray(1);
      gl.vertexAttribPointer(1, 4, gl.FLOAT, false, 28, 12);
      gl.bindVertexArray(null);

      // Scratch matrices
      this.projMat = mat4Create();
      this.viewMat = mat4Create();
      this.modelMat = mat4Create();
      this.normalMat = new Float32Array(9);
      this.camPos = [0, 1.4, 2.2];

      gl.enable(gl.DEPTH_TEST);
      gl.enable(gl.CULL_FACE);
      gl.cullFace(gl.BACK);
    }

    resizeIfNeeded() {
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      const w = Math.max(1, Math.floor(this.canvas.clientWidth * dpr));
      const h = Math.max(1, Math.floor(this.canvas.clientHeight * dpr));
      if (this.canvas.width !== w || this.canvas.height !== h) {
        this.canvas.width = w;
        this.canvas.height = h;
      }
      this.gl.viewport(0, 0, w, h);
      return w / h;
    }

    drawMesh(mesh, pos, quat, scale, color, roughness = 0.45, metalness = 0.0, emissive = [0, 0, 0], alpha = 1.0) {
      const gl = this.gl;
      mat4FromPosQuatScale(this.modelMat, pos, quat, scale);
      mat3NormalFromMat4(this.normalMat, this.modelMat);

      gl.uniformMatrix4fv(this.uLit.model, false, this.modelMat);
      gl.uniformMatrix3fv(this.uLit.normalMat, false, this.normalMat);
      gl.uniform3fv(this.uLit.color, color);
      gl.uniform1f(this.uLit.roughness, roughness);
      gl.uniform1f(this.uLit.metalness, metalness);
      gl.uniform3fv(this.uLit.emissive, emissive);
      gl.uniform1f(this.uLit.alpha, alpha);

      gl.bindVertexArray(mesh.vao);
      gl.drawElements(gl.TRIANGLES, mesh.count, gl.UNSIGNED_SHORT, 0);
    }

    drawFloor() {
      const gl = this.gl;
      gl.useProgram(this.floorProg);
      gl.uniformMatrix4fv(this.uFloor.proj, false, this.projMat);
      gl.uniformMatrix4fv(this.uFloor.view, false, this.viewMat);
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.depthMask(false);
      gl.disable(gl.CULL_FACE);
      gl.bindVertexArray(this.meshes.floor.vao);
      gl.drawArrays(gl.TRIANGLES, 0, this.meshes.floor.count);
      gl.enable(gl.CULL_FACE);
      gl.depthMask(true);
      gl.disable(gl.BLEND);
    }

    drawTorsoPedestal() {
      const gunmetal = [0.16, 0.20, 0.26];
      const darkSteel = [0.10, 0.13, 0.18];
      const accent = [0.22, 0.72, 0.94];
      const idQ = [1, 0, 0, 0];

      // Base flange
      this.drawMesh(this.meshes.cylinder, [0, 0.02, 0], idQ, [0.23, 0.04, 0.23], darkSteel, 0.35, 0.85);
      // Lower pedestal column
      this.drawMesh(this.meshes.cylinder, [0, 0.42, -0.02], idQ, [0.095, 0.78, 0.095], gunmetal, 0.32, 0.85);
      // Upper chest torso housing
      this.drawMesh(this.meshes.box, [0, 1.08, -0.01], idQ, [0.26, 0.52, 0.15], gunmetal, 0.38, 0.75);
      // Shoulder crossbar (spans X = -0.23..+0.23 at y=1.32, z=0.02)
      const qZtoX = quatFromAxisAngle([0, 0, 1], Math.PI * 0.5);
      this.drawMesh(this.meshes.cylinder, [0, 1.32, 0.02], qZtoX, [0.036, 0.48, 0.036], darkSteel, 0.28, 0.9);
      // Shoulder mounts
      this.drawMesh(this.meshes.sphere, [0.23, 1.32, 0.02], idQ, [0.052, 0.052, 0.052], darkSteel, 0.25, 0.9);
      this.drawMesh(this.meshes.sphere, [-0.23, 1.32, 0.02], idQ, [0.052, 0.052, 0.052], darkSteel, 0.25, 0.9);
      // Sensor neck & head
      this.drawMesh(this.meshes.cylinder, [0, 1.40, 0.01], idQ, [0.032, 0.12, 0.032], darkSteel, 0.3, 0.85);
      this.drawMesh(this.meshes.box, [0, 1.49, 0.02], idQ, [0.14, 0.075, 0.09], gunmetal, 0.32, 0.7);
      // Glowing sensor visor
      this.drawMesh(this.meshes.box, [0, 1.495, 0.068], idQ, [0.105, 0.022, 0.01], accent, 0.15, 0.1, [0.10, 0.45, 0.65]);
    }

    resolveLinkPose(link, nextPos, shoulderAnchor, isFinger, tipPos, isLast) {
      const q = quatNorm(link.quat || [1, 0, 0, 0]);
      const p = link.pos || [0, 0, 0];
      const len = Math.max(0.005, link.len || 0.05);
      const rad = Math.max(0.003, link.rad || 0.01);

      // Basis axes of link frame
      const axes = [
        quatRotateVec(q, [1, 0, 0]),
        quatRotateVec(q, [0, 1, 0]),
        quatRotateVec(q, [0, 0, 1])
      ];

      // Determine which axis points along the bone
      let boneAxis = axes[1]; // default +Y
      let targetDir = null;
      if (nextPos) {
        const d = vec3Sub(nextPos, p);
        if (vec3Len(d) > 1e-4) targetDir = vec3Norm(d);
      } else if (isFinger && isLast && tipPos) {
        const d = vec3Sub(tipPos, p);
        if (vec3Len(d) > 1e-4) targetDir = vec3Norm(d);
      }

      if (targetDir) {
        let bestDot = -1;
        for (let i = 0; i < 3; i++) {
          const d = vec3Dot(axes[i], targetDir);
          if (Math.abs(d) > bestDot) {
            bestDot = Math.abs(d);
            boneAxis = d >= 0 ? axes[i] : vec3Scale(axes[i], -1);
          }
        }
      }

      // Determine if p is midpoint or proximal joint
      let center = p;
      if (!isFinger && shoulderAnchor) {
        // If link[0] sits right at shoulderAnchor, positions are proximal joints
        const distToShoulder = vec3Len(vec3Sub(p, shoulderAnchor));
        if (distToShoulder < 0.055) {
          center = vec3Add(p, vec3Scale(boneAxis, 0.5 * len));
        }
      } else if (isFinger && isLast && tipPos) {
        const distToTip = vec3Len(vec3Sub(tipPos, p));
        if (distToTip > 0.72 * len) {
          center = vec3Add(p, vec3Scale(boneAxis, 0.5 * len));
        }
      }

      return { center, boneAxis, q, len, rad };
    }

    drawRobotSide(sideData, sideName) {
      if (!sideData) return;

      const armMetal = [0.68, 0.73, 0.80];
      const jointColor = [0.16, 0.21, 0.28];
      const palmColor = [0.14, 0.17, 0.23];
      const phalanxColor = [0.56, 0.62, 0.70];
      const tipColor = sideName === 'left' ? [0.18, 0.72, 0.90] : [0.92, 0.62, 0.20];
      const shoulderAnchor = [sideName === 'left' ? 0.23 : -0.23, 1.32, 0.02];

      const links = Array.isArray(sideData.links) ? sideData.links : [];
      const firstIsProximal = links.length > 0 &&
        vec3Len(vec3Sub(links[0].pos || [0, 0, 0], shoulderAnchor)) < 0.055;

      for (let i = 0; i < links.length; i++) {
        const link = links[i];
        const nextPos = i + 1 < links.length ? links[i + 1].pos : null;
        const pose = this.resolveLinkPose(
          link,
          nextPos,
          firstIsProximal ? link.pos : null,
          false,
          null,
          i === links.length - 1
        );

        const isLast = i === links.length - 1;
        const looksLikePalm = isLast && (pose.len <= 0.095 || pose.rad >= 0.028);

        if (looksLikePalm) {
          // Palm pad oriented box
          const palmThickness = Math.min(0.020, Math.max(0.014, pose.rad * 0.75));
          const palmW = Math.max(0.058, pose.rad * 2.0);
          const palmD = Math.max(0.058, pose.len);
          this.drawMesh(
            this.meshes.box,
            pose.center,
            pose.q,
            [palmW, palmThickness, palmD],
            palmColor,
            0.55,
            0.25
          );
          const wristPos = vec3Sub(pose.center, vec3Scale(pose.boneAxis, 0.5 * pose.len));
          this.drawMesh(this.meshes.sphere, wristPos, [1, 0, 0, 0], [0.026, 0.026, 0.026], jointColor, 0.3, 0.85);
        } else {
          const cylQuat = quatFromUpToDir(pose.boneAxis);
          this.drawMesh(
            this.meshes.cylinder,
            pose.center,
            cylQuat,
            [pose.rad, pose.len, pose.rad],
            armMetal,
            0.28,
            0.88
          );
          const pA = vec3Sub(pose.center, vec3Scale(pose.boneAxis, 0.5 * pose.len));
          const pB = vec3Add(pose.center, vec3Scale(pose.boneAxis, 0.5 * pose.len));
          const jr = pose.rad * 1.18;
          this.drawMesh(this.meshes.sphere, pA, [1, 0, 0, 0], [jr, jr, jr], jointColor, 0.3, 0.85);
          this.drawMesh(this.meshes.sphere, pB, [1, 0, 0, 0], [jr, jr, jr], jointColor, 0.3, 0.85);
        }
      }

      // Fingers
      const fingers = Array.isArray(sideData.fingers) ? sideData.fingers : [];
      for (let f = 0; f < fingers.length; f++) {
        const finger = fingers[f];
        const fLinks = Array.isArray(finger.links) ? finger.links : [];
        const tip = finger.tip || null;

        let fingerProximalMode = false;
        if (fLinks.length > 0 && tip) {
          const lastL = fLinks[fLinks.length - 1];
          if (vec3Len(vec3Sub(tip, lastL.pos || [0, 0, 0])) > 0.72 * (lastL.len || 0.03)) {
            fingerProximalMode = true;
          }
        }

        for (let k = 0; k < fLinks.length; k++) {
          const fl = fLinks[k];
          const nextP = k + 1 < fLinks.length ? fLinks[k + 1].pos : null;
          const q = quatNorm(fl.quat || [1, 0, 0, 0]);
          const p = fl.pos || [0, 0, 0];
          const len = Math.max(0.005, fl.len || 0.03);
          const rad = Math.max(0.004, fl.rad || 0.0085);

          const axes = [
            quatRotateVec(q, [1, 0, 0]),
            quatRotateVec(q, [0, 1, 0]),
            quatRotateVec(q, [0, 0, 1])
          ];
          let boneAxis = axes[1];
          let targetDir = null;
          if (nextP) {
            const d = vec3Sub(nextP, p);
            if (vec3Len(d) > 1e-4) targetDir = vec3Norm(d);
          } else if (tip) {
            const d = vec3Sub(tip, p);
            if (vec3Len(d) > 1e-4) targetDir = vec3Norm(d);
          }
          if (targetDir) {
            let bestDot = -1;
            for (let a = 0; a < 3; a++) {
              const dotVal = vec3Dot(axes[a], targetDir);
              if (Math.abs(dotVal) > bestDot) {
                bestDot = Math.abs(dotVal);
                boneAxis = dotVal >= 0 ? axes[a] : vec3Scale(axes[a], -1);
              }
            }
          }

          const center = fingerProximalMode ? vec3Add(p, vec3Scale(boneAxis, 0.5 * len)) : p;
          const cylQuat = quatFromUpToDir(boneAxis);
          this.drawMesh(this.meshes.cylinder, center, cylQuat, [rad, len, rad], phalanxColor, 0.35, 0.78);

          const pStart = vec3Sub(center, vec3Scale(boneAxis, 0.5 * len));
          const jr = rad * 1.08;
          this.drawMesh(this.meshes.sphere, pStart, [1, 0, 0, 0], [jr, jr, jr], jointColor, 0.35, 0.8);
        }

        if (tip) {
          const tipRad = fLinks.length > 0 ? Math.max(0.008, (fLinks[fLinks.length - 1].rad || 0.0085) * 1.06) : 0.009;
          this.drawMesh(this.meshes.sphere, tip, [1, 0, 0, 0], [tipRad, tipRad, tipRad], tipColor, 0.65, 0.05);
        }
      }
    }

    drawCubeShadowDiscs(cubes) {
      if (!cubes || cubes.length === 0) return;
      const gl = this.gl;
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.depthMask(false);

      for (let i = 0; i < cubes.length; i++) {
        const c = cubes[i];
        if (!c || !c.pos) continue;
        const h = Math.max(0.0, c.pos[1]);
        const r = 0.045 + 0.030 * Math.min(h, 2.0);
        const alpha = clamp(0.45 / (1.0 + h * 1.4), 0.06, 0.42);
        this.drawMesh(
          this.meshes.disc,
          [c.pos[0], 0.002, c.pos[2]],
          [1, 0, 0, 0],
          [r, 1.0, r],
          [0.01, 0.015, 0.02],
          1.0,
          0.0,
          [0, 0, 0],
          alpha
        );
      }

      gl.depthMask(true);
      gl.disable(gl.BLEND);
    }

    drawCubes(cubes, activeCubeId) {
      if (!cubes || cubes.length === 0) return;
      const blackPlastic = [0.06, 0.065, 0.075];
      const cubieSize = 0.0184;
      const stickerSize = 0.0152;
      const stickerOffset = 0.00935;

      for (let ci = 0; ci < cubes.length; ci++) {
        const cube = cubes[ci];
        if (!cube) continue;
        const cubies = Array.isArray(cube.cubies) ? cube.cubies : [];

        if (cubies.length === 0 && cube.pos) {
          // Fallback solid box if cubies array absent
          this.drawMesh(
            this.meshes.box,
            cube.pos,
            cube.quat || [1, 0, 0, 0],
            [0.057, 0.057, 0.057],
            [0.25, 0.30, 0.40],
            0.35,
            0.1
          );
          continue;
        }

        const cPos = cube.pos || [0, 0, 0];
        const cQuat = quatNorm(cube.quat || [1, 0, 0, 0]);
        const isWorld = vec3Len(vec3Sub(cubies[0].pos || [0, 0, 0], cPos)) < 0.06;
        const isActive = cube.id === activeCubeId && !cube.solved;
        const bodyEmissive = isActive ? [0.012, 0.022, 0.032] : [0, 0, 0];

        for (let k = 0; k < cubies.length; k++) {
          const cubie = cubies[k];
          let wPos, wQuat;
          if (isWorld) {
            wPos = cubie.pos;
            wQuat = quatNorm(cubie.quat || [1, 0, 0, 0]);
          } else {
            wPos = vec3Add(cPos, quatRotateVec(cQuat, cubie.pos || [0, 0, 0]));
            wQuat = quatMul(cQuat, quatNorm(cubie.quat || [1, 0, 0, 0]));
          }

          // Cubie plastic body
          this.drawMesh(
            this.meshes.box,
            wPos,
            wQuat,
            [cubieSize, cubieSize, cubieSize],
            blackPlastic,
            0.38,
            0.05,
            bodyEmissive
          );

          // Exposed colored stickers
          const stickers = cubie.stickers;
          if (!stickers || stickers.length < 6) continue;
          for (let f = 0; f < 6; f++) {
            const colorIdx = stickers[f];
            if (colorIdx < 0 || colorIdx > 5) continue;

            const worldDir = quatRotateVec(wQuat, LOCAL_FACE_DIRS[f]);
            const sPos = vec3Add(wPos, vec3Scale(worldDir, stickerOffset));
            const sQuat = quatMul(wQuat, STICKER_FACE_QUATS[f]);
            const sColor = CUBE_COLORS_RGB[colorIdx];

            this.drawMesh(
              this.meshes.quad,
              sPos,
              sQuat,
              [stickerSize, stickerSize, 1.0],
              sColor,
              0.16,
              0.02
            );
          }
        }
      }
    }

    drawContactArrowheads(contacts) {
      if (!contacts || contacts.length === 0) return;
      for (let i = 0; i < contacts.length; i++) {
        const ct = contacts[i];
        if (!ct || !ct.pos) continue;
        const f = ct.force || [0, 0, 0];
        const fMag = vec3Len(f);
        const n = ct.normal || [0, 1, 0];
        const dir = fMag > 1e-4 ? vec3Scale(f, 1.0 / fMag) : vec3Norm(n);
        const len = fMag > 1e-4 ? clamp(0.035 + 0.032 * fMag, 0.04, 0.26) : 0.035;

        const tipBase = vec3Add(ct.pos, vec3Scale(dir, len));
        const q = quatFromUpToDir(dir);
        let col = [1.0, 0.30, 0.30];
        if (ct.hand === 0) col = [0.22, 0.88, 1.0];
        else if (ct.hand === 1) col = [1.0, 0.68, 0.16];

        this.drawMesh(
          this.meshes.cone,
          tipBase,
          q,
          [0.0065, 0.018, 0.0065],
          col,
          0.3,
          0.1,
          vec3Scale(col, 0.25)
        );
      }
    }

    drawLinesAndTrails(contacts, trails, showForces, showTrails) {
      const gl = this.gl;
      const verts = [];

      if (showForces && contacts) {
        for (let i = 0; i < contacts.length; i++) {
          const ct = contacts[i];
          if (!ct || !ct.pos) continue;
          const f = ct.force || [0, 0, 0];
          const fMag = vec3Len(f);
          const n = ct.normal || [0, 1, 0];
          const dir = fMag > 1e-4 ? vec3Scale(f, 1.0 / fMag) : vec3Norm(n);
          const len = fMag > 1e-4 ? clamp(0.035 + 0.032 * fMag, 0.04, 0.26) : 0.035;
          const end = vec3Add(ct.pos, vec3Scale(dir, len));

          let r = 1.0, g = 0.30, b = 0.30;
          if (ct.hand === 0) { r = 0.22; g = 0.88; b = 1.0; }
          else if (ct.hand === 1) { r = 1.0; g = 0.68; b = 0.16; }

          verts.push(
            ct.pos[0], ct.pos[1], ct.pos[2], r, g, b, 0.95,
            end[0], end[1], end[2], r, g, b, 0.95
          );
        }
      }

      const forceVertCount = verts.length / 7;
      const trailRanges = [];

      if (showTrails && trails) {
        for (let t = 0; t < trails.length; t++) {
          const pts = trails[t];
          if (!pts || pts.length < 2) continue;
          const col = CUBE_TRAIL_COLORS[t % CUBE_TRAIL_COLORS.length];
          const startIdx = verts.length / 7;
          for (let k = 0; k < pts.length; k++) {
            const p = pts[k];
            const frac = k / (pts.length - 1);
            const alpha = 0.06 + 0.72 * frac * frac;
            verts.push(p[0], p[1], p[2], col[0], col[1], col[2], alpha);
          }
          trailRanges.push({ start: startIdx, count: pts.length });
        }
      }

      if (verts.length === 0) return;

      gl.useProgram(this.lineProg);
      gl.uniformMatrix4fv(this.uLine.proj, false, this.projMat);
      gl.uniformMatrix4fv(this.uLine.view, false, this.viewMat);

      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.depthMask(false);

      gl.bindVertexArray(this.lineVao);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.lineBuf);
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(verts), gl.DYNAMIC_DRAW);

      if (forceVertCount > 0) {
        gl.drawArrays(gl.LINES, 0, forceVertCount);
      }
      for (let i = 0; i < trailRanges.length; i++) {
        gl.drawArrays(gl.LINE_STRIP, trailRanges[i].start, trailRanges[i].count);
      }

      gl.bindVertexArray(null);
      gl.depthMask(true);
      gl.disable(gl.BLEND);
    }

    render(appState, dt) {
      const gl = this.gl;
      const aspect = this.resizeIfNeeded();

      // Update camera preset smooth animation
      const cam = appState.cam;
      if (cam.animGoal) {
        const alpha = 1.0 - Math.exp(-10.0 * dt);
        cam.target[0] = lerp(cam.target[0], cam.animGoal.target[0], alpha);
        cam.target[1] = lerp(cam.target[1], cam.animGoal.target[1], alpha);
        cam.target[2] = lerp(cam.target[2], cam.animGoal.target[2], alpha);
        cam.yaw = lerp(cam.yaw, cam.animGoal.yaw, alpha);
        cam.pitch = lerp(cam.pitch, cam.animGoal.pitch, alpha);
        cam.dist = lerp(cam.dist, cam.animGoal.dist, alpha);
        if (
          Math.abs(cam.yaw - cam.animGoal.yaw) < 0.002 &&
          Math.abs(cam.pitch - cam.animGoal.pitch) < 0.002 &&
          Math.abs(cam.dist - cam.animGoal.dist) < 0.004
        ) {
          cam.target = [...cam.animGoal.target];
          cam.yaw = cam.animGoal.yaw;
          cam.pitch = cam.animGoal.pitch;
          cam.dist = cam.animGoal.dist;
          cam.animGoal = null;
        }
      }

      const cosP = Math.cos(cam.pitch);
      this.camPos = [
        cam.target[0] + cam.dist * cosP * Math.sin(cam.yaw),
        cam.target[1] + cam.dist * Math.sin(cam.pitch),
        cam.target[2] + cam.dist * cosP * Math.cos(cam.yaw)
      ];

      mat4Perspective(this.projMat, (42 * Math.PI) / 180, aspect, 0.04, 30.0);
      mat4LookAt(this.viewMat, this.camPos, cam.target, [0, 1, 0]);

      gl.clearColor(0.036, 0.050, 0.078, 1.0);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

      // 1. Floor Grid
      if (appState.showGrid) {
        this.drawFloor();
      }

      // 2. Lit Studio Pass
      gl.useProgram(this.litProg);
      gl.uniformMatrix4fv(this.uLit.proj, false, this.projMat);
      gl.uniformMatrix4fv(this.uLit.view, false, this.viewMat);
      gl.uniform3fv(this.uLit.camPos, this.camPos);

      this.drawTorsoPedestal();

      const sim = appState.simState;
      if (sim) {
        if (sim.robot) {
          this.drawRobotSide(sim.robot.left, 'left');
          this.drawRobotSide(sim.robot.right, 'right');
        }
        this.drawCubeShadowDiscs(sim.cubes);
        this.drawCubes(sim.cubes, sim.active_cube);
        if (appState.showForces) {
          this.drawContactArrowheads(sim.contacts);
        }
      }

      // 3. Trajectory Trails & Force Vector Shafts
      this.drawLinesAndTrails(
        sim ? sim.contacts : null,
        appState.trails,
        appState.showForces,
        appState.showTrails
      );
    }
  }

  // ============================================================================
  // HUD Updates & API Polling
  // ============================================================================

  function setConnectionStatus(ok, text) {
    state.connected = ok;
    dom.connPill.classList.remove('connected', 'disconnected');
    dom.connPill.classList.add(ok ? 'connected' : 'disconnected');
    dom.connText.textContent = text;
  }

  function updateSpeedUI(speed) {
    const val = clamp(Number(speed) || 1.0, 0.25, 8.0);
    if (!state.userDraggingSpeed) {
      dom.speedSlider.value = String(val);
    }
    dom.speedVal.textContent = `${val.toFixed(2)}x`;
    const buttons = dom.speedPresets.querySelectorAll('button[data-speed]');
    for (const btn of buttons) {
      const bs = parseFloat(btn.dataset.speed);
      btn.classList.toggle('active', Math.abs(bs - val) < 0.01);
    }
  }

  function updateStateUI(sim) {
    if (!sim) return;

    // Play / Pause button
    const isPaused = Boolean(sim.paused);
    dom.btnPlay.textContent = isPaused ? 'Play' : 'Pause';
    dom.btnPlay.classList.toggle('paused', isPaused);

    // Speed & Seed sync
    if (typeof sim.speed === 'number') {
      updateSpeedUI(sim.speed);
    }
    if (typeof sim.seed === 'number' && !state.userEditingSeed && document.activeElement !== dom.seedInput) {
      dom.seedInput.value = String(sim.seed);
    }

    // Viewport overlay chips
    if (sim.all_solved) {
      dom.chipActiveCube.textContent = 'ALL SOLVED';
    } else {
      dom.chipActiveCube.textContent = `Cube ${sim.active_cube ?? 0}`;
    }
    dom.chipSimTime.textContent = `${(sim.sim_time || 0).toFixed(3)} s`;
    dom.chipContacts.textContent = String(Array.isArray(sim.contacts) ? sim.contacts.length : 0);

    // Trails update (clear if sim_time jumped backwards on reset/scramble)
    if (typeof sim.sim_time === 'number') {
      if (state.lastSimTime >= 0 && sim.sim_time + 1e-4 < state.lastSimTime) {
        state.trails = [[], [], []];
      }
      state.lastSimTime = sim.sim_time;
    }

    if (Array.isArray(sim.cubes)) {
      for (let i = 0; i < 3; i++) {
        const c = sim.cubes[i];
        if (!c) continue;

        if (Array.isArray(c.pos)) {
          const ring = state.trails[i];
          const last = ring.length > 0 ? ring[ring.length - 1] : null;
          if (!last || vec3Len(vec3Sub(c.pos, last)) > 0.004) {
            ring.push([c.pos[0], c.pos[1], c.pos[2]]);
            if (ring.length > TRAIL_MAX_POINTS) ring.shift();
          }
        }

        const node = cubeCardNodes[i];
        if (!node) continue;

        const isSolved = Boolean(c.solved);
        const isActive = !isSolved && c.id === sim.active_cube;
        node.card.classList.toggle('is-active', isActive);
        node.card.classList.toggle('is-solved', isSolved);

        node.badge.className = 'badge ' + (isSolved ? 'badge-solved' : (isActive ? 'badge-active' : 'badge-queued'));
        node.badge.textContent = isSolved ? 'SOLVED' : (isActive ? 'ACTIVE' : 'QUEUED');

        const solvedFaces = clamp(Number(c.solved_faces ?? 0), 0, 6);
        node.valFaces.textContent = `${solvedFaces} / 6`;
        node.valMoves.textContent = String(c.moves_remaining ?? 0);

        const nm = c.next_move || '';
        node.valNext.textContent = nm || (isSolved ? 'DONE' : '--');
        node.valNext.classList.toggle('empty', !nm);

        for (let s = 0; s < 6; s++) {
          node.segs[s].classList.toggle('done', s < solvedFaces);
        }

        updateCubeNetDOM(c, node.faceCells);
      }
    }
  }

  function formatSci(val) {
    if (typeof val !== 'number' || !Number.isFinite(val)) return '0';
    if (val === 0) return '0';
    if (Math.abs(val) < 1e-2) return val.toExponential(1);
    return val.toFixed(4);
  }

  function updateTelemetryUI(tel) {
    if (!tel) return;

    dom.statSimTime.textContent = `${(tel.sim_time || 0).toFixed(3)} s`;
    dom.statSteps.textContent = String(tel.steps ?? 0);

    const drops = Number(tel.drops ?? 0);
    dom.statDrops.textContent = String(drops);
    dom.statDrops.classList.toggle('metric-ok', drops === 0);
    dom.statDrops.classList.toggle('metric-bad', drops > 0);

    const mux = Number(tel.multiplexes ?? 0);
    dom.statMultiplexes.textContent = String(mux);
    dom.statMultiplexes.classList.toggle('metric-ok', mux === 0);
    dom.statMultiplexes.classList.toggle('metric-bad', mux > 0);

    dom.statCatchesThrows.textContent = `${tel.catches ?? 0} / ${tel.throws ?? 0}`;
    dom.statTurns.textContent = String(tel.physical_turns_committed ?? 0);

    const integ = tel.integrity || {};
    const passed = Boolean(integ.passed) && drops === 0 && mux === 0;
    dom.integrityBadge.className = 'badge ' + (passed ? 'badge-verified' : 'badge-violation');
    dom.integrityBadge.textContent = passed ? 'VERIFIED' : 'VIOLATION';

    dom.audSnap.textContent = String(integ.pose_snap_violations ?? 0);
    dom.audMut.textContent = String(integ.direct_state_mutations ?? 0);
    dom.audZero.textContent = String(integ.zero_contact_turns ?? 0);
    dom.audCone.textContent = String(integ.cone_violations ?? 0);
    dom.audFk.textContent = String(integ.fk_alignment_violations ?? 0);
    dom.audRes.textContent = `${formatSci(integ.max_momentum_residual)} / ${formatSci(integ.max_angular_momentum_residual)}`;
  }

  // Non-overlapping async polling
  let stateInFlight = false;
  let telemetryInFlight = false;
  let frameCounter = 0;

  async function pollState() {
    if (stateInFlight) return;
    stateInFlight = true;
    try {
      const resp = await fetch('/api/state', { cache: 'no-store' });
      if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
      const json = await resp.json();
      state.simState = json;
      setConnectionStatus(true, 'Live');
      updateStateUI(json);
    } catch (_err) {
      setConnectionStatus(false, 'Reconnecting');
    } finally {
      stateInFlight = false;
    }
  }

  async function pollTelemetry() {
    if (telemetryInFlight) return;
    telemetryInFlight = true;
    try {
      const resp = await fetch('/api/telemetry', { cache: 'no-store' });
      if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
      const json = await resp.json();
      state.telemetry = json;
      updateTelemetryUI(json);
    } catch (_err) {
      // Handled gracefully by pollState connection badge
    } finally {
      telemetryInFlight = false;
    }
  }

  async function sendControl(payload) {
    try {
      const resp = await fetch('/api/control', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(payload)
      });
      if (!resp.ok) {
        const text = await resp.text();
        console.warn('Control error:', resp.status, text);
        return null;
      }
      const res = await resp.json();
      if (payload.action === 'reset' || payload.action === 'scramble') {
        state.trails = [[], [], []];
        state.lastSimTime = -1;
      }
      // Refresh immediately so UI reacts crisply even when paused
      await Promise.all([pollState(), pollTelemetry()]);
      return res;
    } catch (err) {
      console.warn('Control request failed:', err);
      return null;
    }
  }

  // ============================================================================
  // Interactive Controls & Mouse Camera
  // ============================================================================

  function setCameraPreset(name) {
    const preset = CAMERA_PRESETS[name];
    if (!preset) return;
    state.cam.animGoal = {
      target: [...preset.target],
      yaw: preset.yaw,
      pitch: preset.pitch,
      dist: preset.dist
    };
    const buttons = dom.camPresets.querySelectorAll('button[data-cam]');
    for (const btn of buttons) {
      btn.classList.toggle('active', btn.dataset.cam === name);
    }
  }

  function setupInteractions() {
    // Play / Pause
    dom.btnPlay.addEventListener('click', () => {
      const isPaused = state.simState ? Boolean(state.simState.paused) : false;
      sendControl({ action: isPaused ? 'play' : 'pause' });
    });

    // Step
    dom.btnStep.addEventListener('click', () => {
      sendControl({ action: 'step' });
    });

    // Speed presets
    dom.speedPresets.addEventListener('click', (e) => {
      const btn = e.target.closest('button[data-speed]');
      if (!btn) return;
      const spd = parseFloat(btn.dataset.speed);
      updateSpeedUI(spd);
      sendControl({ action: 'set_speed', speed: spd });
    });

    // Speed slider
    dom.speedSlider.addEventListener('pointerdown', () => {
      state.userDraggingSpeed = true;
    });
    window.addEventListener('pointerup', () => {
      state.userDraggingSpeed = false;
    });
    dom.speedSlider.addEventListener('input', () => {
      const spd = parseFloat(dom.speedSlider.value);
      dom.speedVal.textContent = `${spd.toFixed(2)}x`;
      sendControl({ action: 'set_speed', speed: spd });
    });

    // Seed + Scramble / Reset
    dom.seedInput.addEventListener('focus', () => { state.userEditingSeed = true; });
    dom.seedInput.addEventListener('blur', () => { state.userEditingSeed = false; });

    dom.btnScramble.addEventListener('click', () => {
      const parsed = parseInt(dom.seedInput.value, 10);
      const seed = Number.isFinite(parsed) && parsed >= 0 ? parsed : 42;
      dom.seedInput.value = String(seed);
      sendControl({ action: 'scramble', seed, scramble_moves: 20 });
    });

    // Visual toggles
    dom.btnForces.addEventListener('click', () => {
      state.showForces = !state.showForces;
      dom.btnForces.classList.toggle('active', state.showForces);
      dom.btnForces.setAttribute('aria-pressed', String(state.showForces));
    });

    dom.btnTrails.addEventListener('click', () => {
      state.showTrails = !state.showTrails;
      dom.btnTrails.classList.toggle('active', state.showTrails);
      dom.btnTrails.setAttribute('aria-pressed', String(state.showTrails));
    });

    dom.btnGrid.addEventListener('click', () => {
      state.showGrid = !state.showGrid;
      dom.btnGrid.classList.toggle('active', state.showGrid);
      dom.btnGrid.setAttribute('aria-pressed', String(state.showGrid));
    });

    // Camera presets
    dom.camPresets.addEventListener('click', (e) => {
      const btn = e.target.closest('button[data-cam]');
      if (!btn) return;
      setCameraPreset(btn.dataset.cam);
    });

    // Mouse Orbit / Pan / Zoom on canvas
    dom.canvas.addEventListener('contextmenu', (e) => e.preventDefault());

    dom.canvas.addEventListener('pointerdown', (e) => {
      dom.canvas.setPointerCapture(e.pointerId);
      state.cam.animGoal = null;
      state.pointer.dragging = true;
      state.pointer.mode = (e.button === 2 || e.button === 1 || e.shiftKey) ? 'pan' : 'orbit';
      state.pointer.lastX = e.clientX;
      state.pointer.lastY = e.clientY;
    });

    dom.canvas.addEventListener('pointermove', (e) => {
      if (!state.pointer.dragging) return;
      const dx = e.clientX - state.pointer.lastX;
      const dy = e.clientY - state.pointer.lastY;
      state.pointer.lastX = e.clientX;
      state.pointer.lastY = e.clientY;

      if (state.pointer.mode === 'orbit') {
        state.cam.yaw -= dx * 0.0065;
        state.cam.pitch = clamp(state.cam.pitch + dy * 0.0065, -1.42, 1.48);
      } else {
        const panScale = state.cam.dist * 0.0014;
        const cosY = Math.cos(state.cam.yaw);
        const sinY = Math.sin(state.cam.yaw);
        const right = [cosY, 0, -sinY];
        const sinP = Math.sin(state.cam.pitch);
        const cosP = Math.cos(state.cam.pitch);
        const up = [-sinY * sinP, cosP, -cosY * sinP];

        state.cam.target[0] -= right[0] * dx * panScale - up[0] * dy * panScale;
        state.cam.target[1] -= right[1] * dx * panScale - up[1] * dy * panScale;
        state.cam.target[2] -= right[2] * dx * panScale - up[2] * dy * panScale;
      }
    });

    const endDrag = () => { state.pointer.dragging = false; };
    dom.canvas.addEventListener('pointerup', endDrag);
    dom.canvas.addEventListener('pointercancel', endDrag);

    dom.canvas.addEventListener('wheel', (e) => {
      e.preventDefault();
      state.cam.animGoal = null;
      const factor = Math.exp(e.deltaY * 0.0011);
      state.cam.dist = clamp(state.cam.dist * factor, 0.32, 7.5);
    }, { passive: false });

    // Keyboard shortcuts
    window.addEventListener('keydown', (e) => {
      if (e.target && (e.target.tagName === 'INPUT' || e.target.tagName === 'TEXTAREA')) return;
      if (e.code === 'Space') {
        e.preventDefault();
        dom.btnPlay.click();
      } else if (e.key === 's' || e.key === 'S' || e.key === '.') {
        dom.btnStep.click();
      } else if (e.key === 'r' || e.key === 'R') {
        dom.btnScramble.click();
      } else if (e.key === 'f' || e.key === 'F') {
        dom.btnForces.click();
      } else if (e.key === 't' || e.key === 'T') {
        dom.btnTrails.click();
      } else if (e.key === 'g' || e.key === 'G') {
        dom.btnGrid.click();
      } else if (e.key === '1') setCameraPreset('front');
      else if (e.key === '2') setCameraPreset('left');
      else if (e.key === '3') setCameraPreset('right');
      else if (e.key === '4') setCameraPreset('side');
      else if (e.key === '5') setCameraPreset('top');
    });
  }

  // ============================================================================
  // Bootstrap & Main Render Loop
  // ============================================================================

  function main() {
    initCubeCards();
    setupInteractions();

    let renderer;
    try {
      renderer = new StudioRenderer(dom.canvas);
    } catch (err) {
      dom.webglError.textContent = `3D Renderer initialization failed: ${err.message}`;
      dom.webglError.classList.remove('hidden');
      console.error(err);
      return;
    }

    // Initial fetch
    pollState();
    pollTelemetry();

    let lastTimestamp = performance.now();
    function frame(now) {
      const dt = clamp((now - lastTimestamp) * 0.001, 0.001, 0.1);
      lastTimestamp = now;
      frameCounter++;

      // Non-overlapping up to 60 Hz state polling, ~15 Hz telemetry polling
      pollState();
      if (frameCounter % 4 === 0) {
        pollTelemetry();
      }

      renderer.render(state, dt);
      requestAnimationFrame(frame);
    }

    requestAnimationFrame(frame);
  }

  window.addEventListener('DOMContentLoaded', main);
})();
