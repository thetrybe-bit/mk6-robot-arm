// ==================== WebGL2 Solid 3D Studio Engine + Tip Gizmo ====================

function computeCameraBasis() {
  const cp = Math.cos(camPitch), sp = Math.sin(camPitch);
  const cy = Math.cos(camYaw), sy = Math.sin(camYaw);
  const eye = [
    camTarget[0] - camDist * cp * cy,
    camTarget[1] - camDist * cp * sy,
    camTarget[2] + camDist * sp
  ];
  let fx = camTarget[0] - eye[0], fy = camTarget[1] - eye[1], fz = camTarget[2] - eye[2];
  const fl = Math.hypot(fx, fy, fz) || 1;
  fx /= fl; fy /= fl; fz /= fl;
  let rx = fy, ry = -fx, rz = 0;
  const rl = Math.hypot(rx, ry, rz) || 1;
  rx /= rl; ry /= rl;
  const ux = ry * fz, uy = -rx * fz, uz = rx * fy - ry * fx;
  return { eye, fwd: [fx, fy, fz], right: [rx, ry, rz], up: [ux, uy, uz] };
}

function projectToScreen(pt, viewProj, cssW, cssH) {
  const x = pt[0], y = pt[1], z = pt[2];
  const cx = viewProj[0]*x + viewProj[4]*y + viewProj[8]*z + viewProj[12];
  const cy = viewProj[1]*x + viewProj[5]*y + viewProj[9]*z + viewProj[13];
  const cw = viewProj[3]*x + viewProj[7]*y + viewProj[11]*z + viewProj[15];
  if (cw <= 0.1) return null;
  return [(cx / cw * 0.5 + 0.5) * cssW, (0.5 - cy / cw * 0.5) * cssH];
}

function pointSegDist2D(px, py, ax, ay, bx, by) {
  const abx = bx - ax, aby = by - ay;
  const len2 = abx * abx + aby * aby;
  if (len2 < 1e-4) return Math.hypot(px - ax, py - ay);
  const t = Math.max(0, Math.min(1, ((px - ax)*abx + (py - ay)*aby) / len2));
  return Math.hypot(px - (ax + t * abx), py - (ay + t * aby));
}

const AXIS_VECS = { x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };
function pickGizmoAxis(mx, my) {
  if (!gizmoEnabled || !latestViewProj || ctrlMode === 'joint') return null;
  const rect = armCanvas.getBoundingClientRect();
  const p0 = projectToScreen(latestTipWorld, latestViewProj, rect.width, rect.height);
  if (!p0) return null;
  let best = null, bestD = 14.0;
  for (const ax of ['x', 'y', 'z']) {
    const v = AXIS_VECS[ax];
    const p1 = projectToScreen(
      [latestTipWorld[0] + v[0]*56, latestTipWorld[1] + v[1]*56, latestTipWorld[2] + v[2]*56],
      latestViewProj, rect.width, rect.height
    );
    if (!p1) continue;
    const d = pointSegDist2D(mx, my, p0[0], p0[1], p1[0], p1[1]);
    if (d < bestD) { bestD = d; best = ax; }
  }
  return best;
}

armCanvas.addEventListener('contextmenu', e => e.preventDefault());
armCanvas.addEventListener('mousedown', e => {
  const rect = armCanvas.getBoundingClientRect();
  const mx = e.clientX - rect.left, my = e.clientY - rect.top;
  if (e.button === 0 && !e.shiftKey) {
    const hit = pickGizmoAxis(mx, my);
    if (hit && latestViewProj) {
      const p0 = projectToScreen(latestTipWorld, latestViewProj, rect.width, rect.height);
      const v = AXIS_VECS[hit];
      const p1 = projectToScreen(
        [latestTipWorld[0] + v[0]*56, latestTipWorld[1] + v[1]*56, latestTipWorld[2] + v[2]*56],
        latestViewProj, rect.width, rect.height
      );
      if (p0 && p1) {
        const dx = p1[0] - p0[0], dy = p1[1] - p0[1];
        const segLen = Math.hypot(dx, dy);
        if (segLen > 4.0) {
          dragMode = 'gizmo';
          gizmoAxis = hit;
          gizmoStartTip = latestState ? latestState.cart_target.slice() : latestTipWorld.slice();
          gizmoStartMX = mx;
          gizmoStartMY = my;
          gizmoScreenDir = [dx / segLen, dy / segLen];
          gizmoPxPerMm = Math.max(0.35, segLen / 56.0);
          armCanvas.style.cursor = 'move';
          return;
        }
      }
    }
  }
  dragMode = (e.button === 2 || e.button === 1 || e.shiftKey) ? 'pan' : 'orbit';
  lastMX = e.clientX;
  lastMY = e.clientY;
});

window.addEventListener('mouseup', () => {
  if (dragMode === 'gizmo') armCanvas.style.cursor = hoveredAxis ? 'move' : 'grab';
  dragMode = null;
  gizmoAxis = null;
});

window.addEventListener('mousemove', e => {
  const rect = armCanvas.getBoundingClientRect();
  if (!dragMode) {
    const inside = e.target === armCanvas;
    const hit = inside ? pickGizmoAxis(e.clientX - rect.left, e.clientY - rect.top) : null;
    if (hit !== hoveredAxis) {
      hoveredAxis = hit;
      armCanvas.style.cursor = hit ? 'move' : 'grab';
    }
    return;
  }
  if (dragMode === 'gizmo' && gizmoAxis) {
    const now = performance.now();
    if (now - lastGizmoSend < 32) return;
    const mx = e.clientX - rect.left, my = e.clientY - rect.top;
    const dPx = (mx - gizmoStartMX) * gizmoScreenDir[0] + (my - gizmoStartMY) * gizmoScreenDir[1];
    const deltaMm = dPx / gizmoPxPerMm;
    const v = AXIS_VECS[gizmoAxis];
    wsSend({
      type: 'drag_target',
      x: gizmoStartTip[0] + v[0] * deltaMm,
      y: gizmoStartTip[1] + v[1] * deltaMm,
      z: gizmoStartTip[2] + v[2] * deltaMm,
      speed: 1050,
    });
    lastGizmoSend = now;
    return;
  }
  const dx = e.clientX - lastMX, dy = e.clientY - lastMY;
  lastMX = e.clientX; lastMY = e.clientY;
  if (dragMode === 'orbit') {
    camYaw -= dx * 0.008;
    camPitch = Math.max(-0.30, Math.min(1.54, camPitch + dy * 0.008));
  } else {
    const cam = computeCameraBasis();
    const scale = camDist * 0.0016;
    camTarget[0] += (-cam.right[0] * dx + cam.up[0] * dy) * scale;
    camTarget[1] += (-cam.right[1] * dx + cam.up[1] * dy) * scale;
    camTarget[2] = Math.max(-60, Math.min(340, camTarget[2] + (-cam.right[2] * dx + cam.up[2] * dy) * scale));
  }
});

armCanvas.addEventListener('wheel', e => {
  e.preventDefault();
  camDist = Math.max(140, Math.min(960, camDist + e.deltaY * 0.35));
}, { passive: false });

// Column-major 4x4 matrix math (m[col*4 + row])
function m4Ident() { return new Float32Array([1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]); }
function m4Mul(A, B) {
  const C = new Float32Array(16);
  for (let col = 0; col < 4; col++) {
    const b0 = B[col*4], b1 = B[col*4+1], b2 = B[col*4+2], b3 = B[col*4+3];
    for (let row = 0; row < 4; row++) {
      C[col*4 + row] = A[row]*b0 + A[4+row]*b1 + A[8+row]*b2 + A[12+row]*b3;
    }
  }
  return C;
}
function m4Trans(x, y, z) { return new Float32Array([1,0,0,0, 0,1,0,0, 0,0,1,0, x,y,z,1]); }
function m4Scale(sx, sy, sz) { return new Float32Array([sx,0,0,0, 0,sy,0,0, 0,0,sz,0, 0,0,0,1]); }
function m4RotX(rad) {
  const c = Math.cos(rad), s = Math.sin(rad);
  return new Float32Array([1,0,0,0, 0,c,s,0, 0,-s,c,0, 0,0,0,1]);
}
function m4RotY(rad) {
  const c = Math.cos(rad), s = Math.sin(rad);
  return new Float32Array([c,0,-s,0, 0,1,0,0, s,0,c,0, 0,0,0,1]);
}
function m4RotZ(rad) {
  const c = Math.cos(rad), s = Math.sin(rad);
  return new Float32Array([c,s,0,0, -s,c,0,0, 0,0,1,0, 0,0,0,1]);
}
function m4FromQuatPos(q, pos) {
  const w = q[0], x = q[1], y = q[2], z = q[3];
  return new Float32Array([
    1 - 2*(y*y + z*z), 2*(x*y + w*z), 2*(x*z - w*y), 0,
    2*(x*y - w*z), 1 - 2*(x*x + z*z), 2*(y*z + w*x), 0,
    2*(x*z + w*y), 2*(y*z - w*x), 1 - 2*(x*x + y*y), 0,
    pos[0], pos[1], pos[2], 1
  ]);
}
function m4Perspective(fovRad, aspect, near, far) {
  const f = 1.0 / Math.tan(fovRad * 0.5);
  const nf = 1.0 / (near - far);
  return new Float32Array([
    f / aspect, 0, 0, 0, 0, f, 0, 0,
    0, 0, (far + near) * nf, -1, 0, 0, 2 * far * near * nf, 0
  ]);
}
function m4LookAt(eye, target) {
  let fx = target[0] - eye[0], fy = target[1] - eye[1], fz = target[2] - eye[2];
  const fl = Math.hypot(fx, fy, fz) || 1;
  fx /= fl; fy /= fl; fz /= fl;
  let sx = fy, sy = -fx, sz = 0;
  const sl = Math.hypot(sx, sy, sz) || 1;
  sx /= sl; sy /= sl;
  const ux = sy * fz, uy = -sx * fz, uz = sx * fy - sy * fx;
  return new Float32Array([
    sx, ux, -fx, 0, sy, uy, -fy, 0, sz, uz, -fz, 0,
    -(sx*eye[0] + sy*eye[1]),
    -(ux*eye[0] + uy*eye[1] + uz*eye[2]),
    (fx*eye[0] + fy*eye[1] + fz*eye[2]), 1
  ]);
}
function m3NormalFromM4(m) {
  const a00 = m[0], a01 = m[4], a02 = m[8];
  const a10 = m[1], a11 = m[5], a12 = m[9];
  const a20 = m[2], a21 = m[6], a22 = m[10];
  const b01 = a22*a11 - a12*a21, b11 = -a22*a10 + a12*a20, b21 = a21*a10 - a11*a20;
  let det = a00*b01 + a01*b11 + a02*b21;
  if (Math.abs(det) < 1e-10) return new Float32Array([1,0,0, 0,1,0, 0,0,1]);
  det = 1.0 / det;
  return new Float32Array([
    b01 * det, b11 * det, b21 * det,
    (-a22*a01 + a02*a21) * det, (a22*a00 - a02*a20) * det, (-a21*a00 + a01*a20) * det,
    (a12*a01 - a02*a11) * det, (-a12*a00 + a02*a10) * det, (a11*a00 - a01*a10) * det
  ]);
}
function hexToRgb01(hex) {
  const n = parseInt(hex.slice(1), 16);
  return [((n >> 16) & 255) / 255, ((n >> 8) & 255) / 255, (n & 255) / 255];
}
function slerpQuat(a, b, t) {
  let dot = a[0]*b[0] + a[1]*b[1] + a[2]*b[2] + a[3]*b[3];
  let bw = b[0], bx = b[1], by = b[2], bz = b[3];
  if (dot < 0) { dot = -dot; bw = -bw; bx = -bx; by = -by; bz = -bz; }
  const w = a[0] + (bw - a[0]) * t, x = a[1] + (bx - a[1]) * t;
  const y = a[2] + (by - a[2]) * t, z = a[3] + (bz - a[3]) * t;
  const l = Math.hypot(w, x, y, z) || 1;
  return [w/l, x/l, y/l, z/l];
}

const gl = armCanvas.getContext('webgl2', { antialias: true, alpha: true, stencil: true, depth: true });
let solidProg = null, shadowProg = null, lineProg = null, deskProg = null;
let solidLocs = null, shadowLocs = null, lineLocs = null, deskLocs = null;
let boxMesh = null, cylMesh = null, coneMesh = null, paperMesh = null;
let deskTopMesh = null, deskSlabMesh = null, deskApronMesh = null;
let smoothContactForce = 0.0;
let staticLineVao = null, staticLineCount = 0;
let dynLineVao = null, dynLineBuf = null, dynLineCount = 0;
const stlMeshes = {};
let stlLoadedCount = 0;
const STL_IDS = ['01A', '01B', '01C', '02', '03', '04A', '04B', '05A', '05B', '06P_A', '06P_B', '06P_CL', '06P_CR', '06P_D', '06P_EL', '06P_ER', '07', '08'];

function compileShader(type, src) {
  const s = gl.createShader(type);
  gl.shaderSource(s, src);
  gl.compileShader(s);
  if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s) || 'Shader error');
  return s;
}
function createProgram(vsSrc, fsSrc) {
  const p = gl.createProgram();
  gl.attachShader(p, compileShader(gl.VERTEX_SHADER, vsSrc));
  gl.attachShader(p, compileShader(gl.FRAGMENT_SHADER, fsSrc));
  gl.linkProgram(p);
  if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(p) || 'Link error');
  return p;
}
function uploadSolidData(floats) {
  const vao = gl.createVertexArray();
  const vbo = gl.createBuffer();
  gl.bindVertexArray(vao);
  gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
  gl.bufferData(gl.ARRAY_BUFFER, floats, gl.STATIC_DRAW);
  gl.enableVertexAttribArray(0);
  gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 24, 0);
  gl.enableVertexAttribArray(1);
  gl.vertexAttribPointer(1, 3, gl.FLOAT, false, 24, 12);
  gl.bindVertexArray(null);
  return { vao, count: floats.length / 6 };
}
function buildUnitBoxMesh() {
  const faces = [
    [[0.5,-0.5,-0.5],[0.5,0.5,-0.5],[0.5,0.5,0.5],[0.5,-0.5,0.5], [1,0,0]],
    [[-0.5,-0.5,0.5],[-0.5,0.5,0.5],[-0.5,0.5,-0.5],[-0.5,-0.5,-0.5], [-1,0,0]],
    [[-0.5,0.5,-0.5],[-0.5,0.5,0.5],[0.5,0.5,0.5],[0.5,0.5,-0.5], [0,1,0]],
    [[0.5,-0.5,-0.5],[0.5,-0.5,0.5],[-0.5,-0.5,0.5],[-0.5,-0.5,-0.5], [0,-1,0]],
    [[-0.5,-0.5,0.5],[0.5,-0.5,0.5],[0.5,0.5,0.5],[-0.5,0.5,0.5], [0,0,1]],
    [[-0.5,0.5,-0.5],[0.5,0.5,-0.5],[0.5,-0.5,-0.5],[-0.5,-0.5,-0.5], [0,0,-1]],
  ];
  const arr = [];
  for (const [a, b, c, d, n] of faces) {
    for (const p of [a, b, c, a, c, d]) arr.push(p[0], p[1], p[2], n[0], n[1], n[2]);
  }
  return uploadSolidData(new Float32Array(arr));
}
function buildUnitCylMesh(segs) {
  const arr = [];
  const push = (p, n) => arr.push(p[0], p[1], p[2], n[0], n[1], n[2]);
  for (let i = 0; i < segs; i++) {
    const a0 = (i / segs) * Math.PI * 2, a1 = ((i + 1) / segs) * Math.PI * 2, am = 0.5 * (a0 + a1);
    const x0 = Math.cos(a0), y0 = Math.sin(a0), x1 = Math.cos(a1), y1 = Math.sin(a1);
    const nx = Math.cos(am), ny = Math.sin(am);
    push([0,0,1], [0,0,1]); push([x0,y0,1], [0,0,1]); push([x1,y1,1], [0,0,1]);
    push([0,0,0], [0,0,-1]); push([x1,y1,0], [0,0,-1]); push([x0,y0,0], [0,0,-1]);
    push([x0,y0,0], [nx,ny,0]); push([x1,y1,0], [nx,ny,0]); push([x1,y1,1], [nx,ny,0]);
    push([x0,y0,0], [nx,ny,0]); push([x1,y1,1], [nx,ny,0]); push([x0,y0,1], [nx,ny,0]);
  }
  return uploadSolidData(new Float32Array(arr));
}
function buildUnitConeMesh(segs) {
  const arr = [];
  const push = (p, n) => arr.push(p[0], p[1], p[2], n[0], n[1], n[2]);
  for (let i = 0; i < segs; i++) {
    const a0 = (i / segs) * Math.PI * 2, a1 = ((i + 1) / segs) * Math.PI * 2, am = 0.5 * (a0 + a1);
    const x0 = Math.cos(a0), y0 = Math.sin(a0), x1 = Math.cos(a1), y1 = Math.sin(a1);
    const nx = Math.cos(am) * 0.89, ny = Math.sin(am) * 0.89;
    push([0,0,0], [0,0,-1]); push([x1,y1,0], [0,0,-1]); push([x0,y0,0], [0,0,-1]);
    push([x0,y0,0], [nx,ny,0.45]); push([x1,y1,0], [nx,ny,0.45]); push([0,0,1], [nx,ny,0.45]);
  }
  return uploadSolidData(new Float32Array(arr));
}
function buildPaperMesh() {
  const arr = [
    125,-88,0.20, 0,0,1,  215,-88,0.20, 0,0,1,  215,88,0.20, 0,0,1,
    125,-88,0.20, 0,0,1,  215,88,0.20, 0,0,1,   125,88,0.20, 0,0,1
  ];
  return uploadSolidData(new Float32Array(arr));
}
function pushQuad(arr, a, b, c, d, n) {
  for (const p of [a, b, c, a, c, d]) arr.push(p[0], p[1], p[2], n[0], n[1], n[2]);
}
function pushBox(arr, x0, x1, y0, y1, z0, z1) {
  pushQuad(arr, [x1,y0,z0],[x1,y1,z0],[x1,y1,z1],[x1,y0,z1], [1,0,0]);
  pushQuad(arr, [x0,y0,z1],[x0,y1,z1],[x0,y1,z0],[x0,y0,z0], [-1,0,0]);
  pushQuad(arr, [x0,y1,z0],[x0,y1,z1],[x1,y1,z1],[x1,y1,z0], [0,1,0]);
  pushQuad(arr, [x1,y0,z0],[x1,y0,z1],[x0,y0,z1],[x0,y0,z0], [0,-1,0]);
  pushQuad(arr, [x0,y0,z1],[x1,y0,z1],[x1,y1,z1],[x0,y1,z1], [0,0,1]);
  pushQuad(arr, [x0,y1,z0],[x1,y1,z0],[x1,y0,z0],[x0,y0,z0], [0,0,-1]);
}
function buildDeskTopMesh() {
  const x0 = -316, x1 = 356, y0 = -316, y1 = 316, z = 0.0;
  const arr = [];
  pushQuad(arr, [x0,y0,z], [x1,y0,z], [x1,y1,z], [x0,y1,z], [0,0,1]);
  return uploadSolidData(new Float32Array(arr));
}
function buildDeskSlabMesh() {
  const xi0 = -316, xi1 = 356, yi0 = -316, yi1 = 316;
  const x0 = -320, x1 = 360, y0 = -320, y1 = 320;
  const zc = -3.2, zb = -22.0;
  const arr = [];
  const s = 1 / Math.SQRT2;
  // 45-deg chamfered bevel perimeter
  pushQuad(arr, [x1,y0,zc], [x1,y1,zc], [xi1,yi1,0], [xi1,yi0,0], [s,0,s]);
  pushQuad(arr, [x0,y1,zc], [x0,y0,zc], [xi0,yi0,0], [xi0,yi1,0], [-s,0,s]);
  pushQuad(arr, [x1,y1,zc], [x0,y1,zc], [xi0,yi1,0], [xi1,yi1,0], [0,s,s]);
  pushQuad(arr, [x0,y0,zc], [x1,y0,zc], [xi1,yi0,0], [xi0,yi0,0], [0,-s,s]);
  // Vertical slab walls & underside
  pushQuad(arr, [x1,y0,zb], [x1,y1,zb], [x1,y1,zc], [x1,y0,zc], [1,0,0]);
  pushQuad(arr, [x0,y1,zb], [x0,y0,zb], [x0,y0,zc], [x0,y1,zc], [-1,0,0]);
  pushQuad(arr, [x1,y1,zb], [x0,y1,zb], [x0,y1,zc], [x1,y1,zc], [0,1,0]);
  pushQuad(arr, [x0,y0,zb], [x1,y0,zb], [x1,y0,zc], [x0,y0,zc], [0,-1,0]);
  pushQuad(arr, [x0,y1,zb], [x1,y1,zb], [x1,y0,zb], [x0,y0,zb], [0,0,-1]);
  return uploadSolidData(new Float32Array(arr));
}
function buildDeskApronMesh() {
  const arr = [];
  // Recessed structural steel under-frame apron (-22mm..-46mm)
  pushBox(arr, -290, 330, -290, 290, -46, -22);
  // 4 corner bench legs (-46mm..-76mm)
  const legs = [
    [-286, -254, -286, -254],
    [294, 326, -286, -254],
    [-286, -254, 254, 286],
    [294, 326, 254, 286],
  ];
  for (const [lx0, lx1, ly0, ly1] of legs) {
    pushBox(arr, lx0, lx1, ly0, ly1, -76, -46);
  }
  return uploadSolidData(new Float32Array(arr));
}
function buildStaticGridLines() {
  const segs = [];
  const addLine = (p0, p1, col) => {
    segs.push(p0[0], p0[1], p0[2], col[0], col[1], col[2], col[3]);
    segs.push(p1[0], p1[1], p1[2], col[0], col[1], col[2], col[3]);
  };
  // World origin XYZ indicator and writing-paper frame (grid is rendered on solid desk shader)
  addLine([0,0,0.48], [58,0,0.48], [0.86, 0.15, 0.15, 1]);
  addLine([0,0,0.48], [0,58,0.48], [0.09, 0.64, 0.29, 1]);
  addLine([0,0,0.48], [0,0,58.0], [0.15, 0.39, 0.92, 1]);
  const pCol = [0.76, 0.80, 0.86, 1];
  addLine([125,-88,0.38], [215,-88,0.38], pCol);
  addLine([215,-88,0.38], [215,88,0.38], pCol);
  addLine([215,88,0.38], [125,88,0.38], pCol);
  addLine([125,88,0.38], [125,-88,0.38], pCol);
  return new Float32Array(segs);
}

function initGL() {
  if (!gl) {
    document.getElementById('cadStatus').textContent = 'WebGL2 不可用';
    return false;
  }
  solidProg = createProgram(
    `#version 300 es
    layout(location=0) in vec3 aPos;
    layout(location=1) in vec3 aNorm;
    uniform mat4 uViewProj;
    uniform mat4 uModel;
    uniform mat3 uNormalMat;
    out vec3 vWorldPos;
    out vec3 vNormal;
    void main() {
      vec4 wp = uModel * vec4(aPos, 1.0);
      vWorldPos = wp.xyz;
      vNormal = normalize(uNormalMat * aNorm);
      gl_Position = uViewProj * wp;
    }`,
    `#version 300 es
    precision highp float;
    in vec3 vWorldPos;
    in vec3 vNormal;
    uniform vec3 uCamPos;
    uniform vec3 uColor;
    uniform float uRoughness;
    uniform float uMetallic;
    uniform float uEmissive;
    out vec4 outColor;
    void main() {
      vec3 N = normalize(vNormal);
      if (!gl_FrontFacing) N = -N;
      vec3 V = normalize(uCamPos - vWorldPos);
      vec3 L1 = normalize(vec3(0.42, -0.46, 0.78));
      vec3 L2 = normalize(vec3(-0.62, 0.48, 0.44));
      vec3 L3 = normalize(vec3(0.25, 0.65, 0.25));
      float d1 = max(dot(N, L1), 0.0);
      float d2 = max(dot(N, L2), 0.0) * 0.42;
      float d3 = max(dot(N, L3), 0.0) * 0.24;
      float hemi = 0.5 + 0.5 * N.z;
      vec3 ambient = mix(vec3(0.32, 0.34, 0.38), vec3(0.70, 0.73, 0.78), hemi) * 0.48;
      float ao = mix(0.84, 1.0, clamp(vWorldPos.z / 30.0, 0.0, 1.0));
      vec3 H1 = normalize(L1 + V);
      float shininess = mix(96.0, 14.0, uRoughness);
      float spec = pow(max(dot(N, H1), 0.0), shininess) * mix(0.45, 0.14, uRoughness);
      float rim = pow(1.0 - max(dot(N, V), 0.0), 3.0) * 0.14;
      vec3 col = uColor * (ambient * ao + vec3(0.95) * (d1 * 0.78 + d2 + d3));
      vec3 specCol = mix(vec3(1.0), uColor + vec3(0.25), uMetallic);
      col += specCol * spec + vec3(0.9, 0.93, 0.98) * rim + uColor * uEmissive;
      outColor = vec4(col, 1.0);
    }`
  );
  shadowProg = createProgram(
    `#version 300 es
    layout(location=0) in vec3 aPos;
    uniform mat4 uShadowProj;
    uniform mat4 uModel;
    void main() { gl_Position = uShadowProj * (uModel * vec4(aPos, 1.0)); }`,
    `#version 300 es
    precision mediump float;
    out vec4 outColor;
    void main() { outColor = vec4(0.06, 0.07, 0.09, 0.14); }`
  );
  lineProg = createProgram(
    `#version 300 es
    layout(location=0) in vec3 aPos;
    layout(location=1) in vec4 aCol;
    uniform mat4 uViewProj;
    out vec4 vCol;
    void main() { vCol = aCol; gl_Position = uViewProj * vec4(aPos, 1.0); }`,
    `#version 300 es
    precision mediump float;
    in vec4 vCol;
    out vec4 outColor;
    void main() { outColor = vCol; }`
  );
  deskProg = createProgram(
    `#version 300 es
    layout(location=0) in vec3 aPos;
    uniform mat4 uViewProj;
    out vec3 vWorldPos;
    void main() {
      vWorldPos = aPos;
      gl_Position = uViewProj * vec4(aPos, 1.0);
    }`,
    `#version 300 es
    precision highp float;
    in vec3 vWorldPos;
    uniform vec3 uCamPos;
    uniform vec2 uContactPos;
    uniform float uContactForce;
    uniform float uTime;
    out vec4 outColor;

    float gridLine(vec2 coord, float spacing, float widthPx) {
      vec2 p = coord / spacing;
      vec2 grid = abs(fract(p - 0.5) - 0.5) / max(fwidth(p), vec2(1e-4));
      return 1.0 - min(min(grid.x, grid.y), widthPx) / widthPx;
    }

    void main() {
      vec2 xy = vWorldPos.xy;
      // Procedural brushed stone composite base
      float grain = fract(sin(dot(floor(xy * 1.4), vec2(12.9898, 78.233))) * 43758.5453);
      vec3 baseCol = vec3(0.865, 0.880, 0.902) + (grain - 0.5) * 0.012;

      // Directional tabletop lighting + subtle sheen
      vec3 V = normalize(uCamPos - vWorldPos);
      vec3 L1 = normalize(vec3(0.42, -0.46, 0.78));
      vec3 H1 = normalize(L1 + V);
      float ndl = 0.82 + 0.18 * L1.z;
      float spec = pow(max(H1.z, 0.0), 28.0) * 0.11;
      vec3 col = baseCol * ndl + vec3(spec);

      // Etched precision 20mm minor & 100mm major workbench grid
      float gMinor = gridLine(xy, 20.0, 1.15);
      float gMajor = gridLine(xy, 100.0, 1.55);
      col = mix(col, vec3(0.75, 0.78, 0.82), gMinor * 0.34);
      col = mix(col, vec3(0.58, 0.63, 0.70), gMajor * 0.55);

      // Reach boundary ring (R = 310mm) & center origin datum axes
      float rOrigin = length(xy);
      float ringDist = abs(rOrigin - 310.0) / max(fwidth(rOrigin), 1e-3);
      float reachRing = 1.0 - clamp(ringDist / 1.8, 0.0, 1.0);
      col = mix(col, vec3(0.55, 0.62, 0.72), reachRing * 0.42);
      float axisX = 1.0 - clamp(abs(xy.y) / max(fwidth(xy.y) * 1.6, 1e-3), 0.0, 1.0);
      float axisY = 1.0 - clamp(abs(xy.x) / max(fwidth(xy.x) * 1.6, 1e-3), 0.0, 1.0);
      col = mix(col, vec3(0.50, 0.56, 0.64), max(axisX, axisY) * 0.45);

      // Soft ambient occlusion beneath robot pedestal base & outer slab vignette
      float baseAO = 1.0 - 0.36 * exp(-(rOrigin * rOrigin) / (86.0 * 86.0));
      col *= baseAO;

      // Live desk collision contact heatspot + concentric reaction ripples
      if (uContactForce > 0.05) {
        float dContact = length(xy - uContactPos);
        float forceNorm = clamp(uContactForce / 28.0, 0.0, 1.0);
        float maxR = mix(24.0, 56.0, forceNorm);
        float coreGlow = exp(-(dContact * dContact) / (15.0 * 15.0));
        float wave = sin(dContact * 0.38 - uTime * 8.5);
        float rings = smoothstep(0.45, 0.96, wave) * smoothstep(maxR, 6.0, dContact);
        float ringBorder = 1.0 - clamp(abs(dContact - (16.0 + 16.0 * forceNorm)) / max(fwidth(dContact) * 2.2, 1e-3), 0.0, 1.0);
        vec3 orangeHot = vec3(0.92, 0.31, 0.11);
        float alpha = clamp((coreGlow * 0.48 + rings * 0.52 + ringBorder * 0.65) * (0.35 + 0.65 * forceNorm), 0.0, 0.88);
        col = mix(col, orangeHot, alpha);
      }

      outColor = vec4(col, 1.0);
    }`
  );

  solidLocs = {
    uViewProj: gl.getUniformLocation(solidProg, 'uViewProj'),
    uCamPos: gl.getUniformLocation(solidProg, 'uCamPos'),
    uModel: gl.getUniformLocation(solidProg, 'uModel'),
    uNorm: gl.getUniformLocation(solidProg, 'uNormalMat'),
    uCol: gl.getUniformLocation(solidProg, 'uColor'),
    uRough: gl.getUniformLocation(solidProg, 'uRoughness'),
    uMetal: gl.getUniformLocation(solidProg, 'uMetallic'),
    uEmit: gl.getUniformLocation(solidProg, 'uEmissive'),
  };
  shadowLocs = {
    uShadowProj: gl.getUniformLocation(shadowProg, 'uShadowProj'),
    uModel: gl.getUniformLocation(shadowProg, 'uModel'),
  };
  lineLocs = {
    uViewProj: gl.getUniformLocation(lineProg, 'uViewProj'),
  };
  deskLocs = {
    uViewProj: gl.getUniformLocation(deskProg, 'uViewProj'),
    uCamPos: gl.getUniformLocation(deskProg, 'uCamPos'),
    uContactPos: gl.getUniformLocation(deskProg, 'uContactPos'),
    uContactForce: gl.getUniformLocation(deskProg, 'uContactForce'),
    uTime: gl.getUniformLocation(deskProg, 'uTime'),
  };

  boxMesh = buildUnitBoxMesh();
  cylMesh = buildUnitCylMesh(24);
  coneMesh = buildUnitConeMesh(18);
  paperMesh = buildPaperMesh();
  deskTopMesh = buildDeskTopMesh();
  deskSlabMesh = buildDeskSlabMesh();
  deskApronMesh = buildDeskApronMesh();

  const sData = buildStaticGridLines();
  staticLineVao = gl.createVertexArray();
  const sBuf = gl.createBuffer();
  gl.bindVertexArray(staticLineVao);
  gl.bindBuffer(gl.ARRAY_BUFFER, sBuf);
  gl.bufferData(gl.ARRAY_BUFFER, sData, gl.STATIC_DRAW);
  gl.enableVertexAttribArray(0);
  gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 28, 0);
  gl.enableVertexAttribArray(1);
  gl.vertexAttribPointer(1, 4, gl.FLOAT, false, 28, 12);
  staticLineCount = sData.length / 7;

  dynLineVao = gl.createVertexArray();
  dynLineBuf = gl.createBuffer();
  gl.bindVertexArray(dynLineVao);
  gl.bindBuffer(gl.ARRAY_BUFFER, dynLineBuf);
  gl.enableVertexAttribArray(0);
  gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 28, 0);
  gl.enableVertexAttribArray(1);
  gl.vertexAttribPointer(1, 4, gl.FLOAT, false, 28, 12);
  gl.bindVertexArray(null);

  loadAllSTLs();
  return true;
}

async function loadAllSTLs() {
  await Promise.all(STL_IDS.map(async id => {
    try {
      const resp = await fetch(`/api/meshes/${id}`);
      if (!resp.ok) return;
      const buf = await resp.arrayBuffer();
      if (buf.byteLength < 84) return;
      const dv = new DataView(buf);
      const triCount = dv.getUint32(80, true);
      if (84 + triCount * 50 > buf.byteLength) return;
      const floats = new Float32Array(triCount * 18);
      let off = 84, dst = 0;
      for (let i = 0; i < triCount; i++) {
        const snx = dv.getFloat32(off, true), sny = dv.getFloat32(off + 4, true), snz = dv.getFloat32(off + 8, true);
        const x0 = dv.getFloat32(off + 12, true), y0 = dv.getFloat32(off + 16, true), z0 = dv.getFloat32(off + 20, true);
        const x1 = dv.getFloat32(off + 24, true), y1 = dv.getFloat32(off + 28, true), z1 = dv.getFloat32(off + 32, true);
        const x2 = dv.getFloat32(off + 36, true), y2 = dv.getFloat32(off + 40, true), z2 = dv.getFloat32(off + 44, true);
        off += 50;
        const ux = x1 - x0, uy = y1 - y0, uz = z1 - z0;
        const vx = x2 - x0, vy = y2 - y0, vz = z2 - z0;
        let nx = uy*vz - uz*vy, ny = uz*vx - ux*vz, nz = ux*vy - uy*vx;
        const nl = Math.hypot(nx, ny, nz);
        if (nl > 1e-8) { nx /= nl; ny /= nl; nz /= nl; }
        else { nx = snx; ny = sny; nz = snz; }
        floats[dst++] = x0; floats[dst++] = y0; floats[dst++] = z0; floats[dst++] = nx; floats[dst++] = ny; floats[dst++] = nz;
        floats[dst++] = x1; floats[dst++] = y1; floats[dst++] = z1; floats[dst++] = nx; floats[dst++] = ny; floats[dst++] = nz;
        floats[dst++] = x2; floats[dst++] = y2; floats[dst++] = z2; floats[dst++] = nx; floats[dst++] = ny; floats[dst++] = nz;
      }
      stlMeshes[id] = uploadSolidData(floats);
      stlLoadedCount++;
    } catch (e) {
      console.warn('STL load error:', id, e);
    }
  }));
  const el = document.getElementById('cadStatus');
  if (el) el.textContent = stlLoadedCount === STL_IDS.length
    ? (uiLang === 'en' ? `${STL_IDS.length}/${STL_IDS.length} STL CAD Loaded` : `实体 CAD ${STL_IDS.length}/${STL_IDS.length} 已加载`)
    : (uiLang === 'en' ? `CAD Meshes ${stlLoadedCount}/${STL_IDS.length}` : `实体 CAD ${stlLoadedCount}/${STL_IDS.length}`);
}

function makePlanarShadowMatrix(zPlane) {
  const kx = 0.30, ky = -0.24;
  return new Float32Array([
    1, 0, 0, 0,  0, 1, 0, 0,  -kx, -ky, 0, 0,  kx * zPlane, ky * zPlane, zPlane, 1
  ]);
}

function rebuildDynamicLinesIfNeeded() {
  if (!dynLinesDirty || !gl) return;
  dynLinesDirty = false;
  const segs = [];
  const addLine = (p0, p1, col) => {
    segs.push(p0[0], p0[1], p0[2], col[0], col[1], col[2], col[3]);
    segs.push(p1[0], p1[1], p1[2], col[0], col[1], col[2], col[3]);
  };
  if (latestState && latestState.physics && latestState.physics.enabled) {
    const dz = latestState.physics.drop_zone || { x: 150, y: -95, radius: 28 };
    const N = 36, zCol = [0.91, 0.30, 0.12, 0.85];
    for (let i = 0; i < N; i++) {
      const a0 = (i / N) * Math.PI * 2, a1 = ((i + 1) / N) * Math.PI * 2;
      addLine([dz.x + Math.cos(a0)*dz.radius, dz.y + Math.sin(a0)*dz.radius, 0.44],
              [dz.x + Math.cos(a1)*dz.radius, dz.y + Math.sin(a1)*dz.radius, 0.44], zCol);
      const rIn = Math.max(4.0, dz.radius - 2.6);
      addLine([dz.x + Math.cos(a0)*rIn, dz.y + Math.sin(a0)*rIn, 0.44],
              [dz.x + Math.cos(a1)*rIn, dz.y + Math.sin(a1)*rIn, 0.44], zCol);
    }
    addLine([dz.x - 6, dz.y, 0.46], [dz.x + 6, dz.y, 0.46], zCol);
    addLine([dz.x, dz.y - 6, 0.46], [dz.x, dz.y + 6, 0.46], zCol);
  }
  if (latestState && latestState.plotter_preview) {
    const prevCol = [0.42, 0.46, 0.52, 0.42];
    for (const poly of latestState.plotter_preview) {
      for (let i = 0; i + 1 < poly.length; i++) {
        addLine([poly[i][0], poly[i][1], 0.52], [poly[i+1][0], poly[i+1][1], 0.52], prevCol);
      }
    }
  }
  if (latestState && latestState.ink_strokes) {
    const inkCol = [0.91, 0.30, 0.12, 1.0];
    for (const stroke of latestState.ink_strokes) {
      for (let i = 0; i + 1 < stroke.length; i++) {
        const p0 = stroke[i], p1 = stroke[i + 1];
        addLine([p0[0], p0[1], Math.max(0.62, p0[2])], [p1[0], p1[1], Math.max(0.62, p1[2])], inkCol);
      }
    }
  }
  const f32 = new Float32Array(segs);
  dynLineCount = f32.length / 7;
  gl.bindBuffer(gl.ARRAY_BUFFER, dynLineBuf);
  gl.bufferData(gl.ARRAY_BUFFER, f32, gl.DYNAMIC_DRAW);
}

function buildAssemblyDrawList(ang) {
  const tool = latestState ? latestState.tool : 'gripper';
  const penPro = (latestState && latestState.config) ? (+latestState.config.pen_protrusion_mm || 28) : 28;
  const deg = Math.PI / 180;
  const [th1, th2, th3, th4, th5, th6, th7] = ang.map(a => a * deg);
  const Y_HORN = 18.625;

  const draws = [];
  const pushMesh = (mesh, M, color, rough, metal, emissive = 0.0) => {
    if (mesh) draws.push({ mesh, M, color, rough, metal, emissive });
  };
  const pushServo = (M_srv) => {
    pushMesh(boxMesh, m4Mul(M_srv, m4Mul(m4Trans(0, -0.575, -12.50), m4Scale(24.72, 32.00, 45.22))), [0.09, 0.10, 0.12], 0.55, 0.10);
    pushMesh(cylMesh, m4Mul(M_srv, m4Mul(m4Trans(0, 15.425, 0), m4Mul(m4RotX(-Math.PI*0.5), m4Scale(9.6, 9.6, 3.20)))), [0.76, 0.79, 0.83], 0.28, 0.85);
    pushMesh(cylMesh, m4Mul(M_srv, m4Mul(m4Trans(0, -18.625, 0), m4Mul(m4RotX(-Math.PI*0.5), m4Scale(9.6, 9.6, 2.05)))), [0.68, 0.71, 0.76], 0.34, 0.80);
    pushMesh(cylMesh, m4Mul(M_srv, m4Mul(m4Trans(0, 18.625, 0), m4Mul(m4RotX(-Math.PI*0.5), m4Scale(3.0, 3.0, 0.8)))), [0.80, 0.65, 0.24], 0.25, 0.90);
  };

  const cASA = [0.22, 0.24, 0.27], cCF = [0.14, 0.15, 0.18], cLid = [0.10, 0.11, 0.13];
  const cSilver = [0.78, 0.81, 0.85], cOrange = [0.91, 0.30, 0.12];

  pushMesh(stlMeshes['01A'], m4Ident(), cASA, 0.62, 0.05);
  pushMesh(stlMeshes['01B'], m4Trans(0, 0, -0.05), cLid, 0.72, 0.02);
  if (stlMeshes['01C']) {
    pushMesh(stlMeshes['01C'], m4Trans(0, 0, 7.80), cASA, 0.56, 0.08);
  }
  pushServo(m4Mul(m4Trans(0, 0, 52.0 - Y_HORN), m4Mul(m4RotZ(-Math.PI*0.5), m4RotX(Math.PI*0.5))));

  const Tj1 = m4Mul(m4Trans(0, 0, 52.10), m4RotZ(th1));
  pushMesh(stlMeshes['02'], Tj1, cCF, 0.56, 0.08);
  pushServo(m4Mul(Tj1, m4Trans(0, 0, 56.0)));

  const Tj2 = m4Mul(Tj1, m4Mul(m4Trans(0, 0, 56.0), m4RotY(th2)));
  pushMesh(stlMeshes['03'], Tj2, cCF, 0.56, 0.08);
  pushServo(m4Mul(Tj2, m4Trans(0, 0, 112.0)));

  const Tj3 = m4Mul(Tj2, m4Mul(m4Trans(0, 0, 112.0), m4RotY(th3)));
  pushMesh(stlMeshes['04A'], Tj3, cCF, 0.56, 0.08);
  pushServo(m4Mul(Tj3, m4Mul(m4Trans(0, 0, 59.5 - Y_HORN), m4Mul(m4RotZ(Math.PI*0.5), m4RotX(Math.PI*0.5)))));

  const Tj4 = m4Mul(Tj3, m4Mul(m4Trans(0, 0, 59.60), m4RotZ(th4)));
  pushMesh(stlMeshes['04B'], Tj4, cCF, 0.56, 0.08);
  pushServo(m4Mul(Tj4, m4Trans(0, 0, 64.0)));

  const Tj5 = m4Mul(Tj4, m4Mul(m4Trans(0, 0, 64.0), m4RotY(th5)));
  pushMesh(stlMeshes['05A'], Tj5, cCF, 0.56, 0.08);
  if (stlMeshes['08']) {
    pushMesh(stlMeshes['08'], Tj5, cCF, 0.48, 0.14);
    const Tcam = m4Mul(Tj5, m4Mul(m4Trans(-49.0, 0.0, 76.5), m4RotY(14.0 * Math.PI / 180.0)));
    pushMesh(cylMesh, m4Mul(Tcam, m4Mul(m4Trans(0, 0, 5.5), m4Scale(9.0, 9.0, 14.5))), [0.09, 0.10, 0.12], 0.28, 0.72);
    pushMesh(cylMesh, m4Mul(Tcam, m4Mul(m4Trans(0, 0, 19.6), m4Scale(6.6, 6.6, 1.2))), [0.10, 0.24, 0.46], 0.08, 0.90);
  }
  pushServo(m4Mul(Tj5, m4Mul(m4Trans(0, 0, 59.5 - Y_HORN), m4Mul(m4RotZ(Math.PI*0.5), m4RotX(Math.PI*0.5)))));

  const Tj6 = m4Mul(Tj5, m4Mul(m4Trans(0, 0, 59.60), m4RotZ(th6)));
  pushMesh(stlMeshes['05B'], Tj6, cCF, 0.52, 0.10);

  const Ttool = m4Mul(Tj6, m4Trans(0, 0, 5.25));
  let tipLocal = [0.0, 15.6, 104.0];
  if (tool === 'gripper') {
    const sOpen = Math.max(0.0, Math.min(25.0, -th7 * 12.0));
    const thetaPin = sOpen / 12.0;
    const cGear = [0.74, 0.77, 0.82];
    pushMesh(stlMeshes['06P_A'], Ttool, cCF, 0.54, 0.10);
    pushMesh(stlMeshes['06P_D'], Ttool, cLid, 0.58, 0.08);
    pushServo(m4Mul(Ttool, m4Trans(0.0, -16.0, 63.5)));
    const Tpin = m4Mul(Ttool, m4Mul(m4Trans(0.0, 0.0, 63.5), m4RotY(thetaPin)));
    pushMesh(stlMeshes['06P_B'], Tpin, cGear, 0.28, 0.65);
    const TjawL = m4Mul(Ttool, m4Trans(-sOpen, 0.0, 0.0));
    const TjawR = m4Mul(Ttool, m4Trans(sOpen, 0.0, 0.0));
    pushMesh(stlMeshes['06P_CL'], TjawL, cOrange, 0.45, 0.15);
    pushMesh(stlMeshes['06P_EL'], TjawL, cCF, 0.50, 0.12);
    pushMesh(stlMeshes['06P_CR'], TjawR, cOrange, 0.45, 0.15);
    pushMesh(stlMeshes['06P_ER'], TjawR, cCF, 0.50, 0.12);
  } else {
    pushMesh(stlMeshes['07'], Ttool, cASA, 0.56, 0.05);
    const refLen = Math.max(4.0, penPro - 8.0);
    pushMesh(cylMesh, m4Mul(Ttool, m4Mul(m4Trans(0, 0, 52.5), m4Scale(3.6, 3.6, refLen))), cSilver, 0.25, 0.85);
    pushMesh(cylMesh, m4Mul(Ttool, m4Mul(m4Trans(0, 0, 52.5 + refLen), m4Scale(2.2, 2.2, 8.0))), cOrange, 0.35, 0.20);
    tipLocal = [0.0, 0.0, 52.5 + penPro];
  }
  const tipWorld = [
    Ttool[0]*tipLocal[0] + Ttool[4]*tipLocal[1] + Ttool[8]*tipLocal[2] + Ttool[12],
    Ttool[1]*tipLocal[0] + Ttool[5]*tipLocal[1] + Ttool[9]*tipLocal[2] + Ttool[13],
    Ttool[2]*tipLocal[0] + Ttool[6]*tipLocal[1] + Ttool[10]*tipLocal[2] + Ttool[14],
  ];

  // Interpolated Physics Rigid Bodies
  if (latestState && latestState.physics && latestState.physics.enabled) {
    for (const blk of (latestState.physics.blocks || [])) {
      const vb = visBlocks.get(blk.id) || blk;
      const rgb = hexToRgb01(blk.color || '#c89763');
      const [sx, sy, sz] = blk.size_mm;
      const M = m4Mul(m4FromQuatPos(vb.quat, vb.pos), m4Scale(sx, sy, sz));
      const rough = blk.material === 'wood' ? 0.82 : (blk.material === 'aluminum' ? 0.28 : 0.42);
      const metal = blk.material === 'wood' ? 0.02 : (blk.material === 'aluminum' ? 0.85 : 0.65);
      pushMesh(boxMesh, M, rgb, rough, metal, blk.grasped ? 0.12 : 0.0);
    }
  }
  return { draws, tipWorld };
}

function drawSolidItem(mesh, M, color, rough, metal, emissive) {
  gl.uniformMatrix4fv(solidLocs.uModel, false, M);
  gl.uniformMatrix3fv(solidLocs.uNorm, false, m3NormalFromM4(M));
  gl.uniform3fv(solidLocs.uCol, color);
  gl.uniform1f(solidLocs.uRough, rough);
  gl.uniform1f(solidLocs.uMetal, metal);
  gl.uniform1f(solidLocs.uEmit, emissive);
  gl.bindVertexArray(mesh.vao);
  gl.drawArrays(gl.TRIANGLES, 0, mesh.count);
}

const glReady = initGL();


function render3D(now) {
  if (!glReady) return;
  pollGamepad(now);
  const dt = Math.min(0.05, Math.max(0.001, (now - lastFrameMs) / 1000));
  lastFrameMs = now;
  const alpha = 1.0 - Math.exp(-26.0 * dt);

  if (latestState) {
    for (let i = 0; i < 7; i++) {
      visAngles[i] += (latestState.angles[i] - visAngles[i]) * alpha;
    }
    if (latestState.physics && latestState.physics.enabled) {
      const seen = new Set();
      for (const blk of (latestState.physics.blocks || [])) {
        seen.add(blk.id);
        const cur = visBlocks.get(blk.id);
        if (!cur) {
          visBlocks.set(blk.id, { pos: blk.pos.slice(), quat: blk.quat.slice() });
        } else {
          cur.pos[0] += (blk.pos[0] - cur.pos[0]) * alpha;
          cur.pos[1] += (blk.pos[1] - cur.pos[1]) * alpha;
          cur.pos[2] += (blk.pos[2] - cur.pos[2]) * alpha;
          cur.quat = slerpQuat(cur.quat, blk.quat, alpha);
        }
      }
      for (const id of visBlocks.keys()) { if (!seen.has(id)) visBlocks.delete(id); }
    }
  }

  const dpr = window.devicePixelRatio || 1;
  const rect = armCanvas.getBoundingClientRect();
  const pw = Math.max(1, Math.round(rect.width * dpr));
  const ph = Math.max(1, Math.round(rect.height * dpr));
  if (armCanvas.width !== pw || armCanvas.height !== ph) {
    armCanvas.width = pw; armCanvas.height = ph;
  }

  gl.viewport(0, 0, pw, ph);
  gl.clearColor(0.0, 0.0, 0.0, 0.0);
  gl.clearStencil(0);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT | gl.STENCIL_BUFFER_BIT);
  gl.enable(gl.DEPTH_TEST);
  gl.depthFunc(gl.LESS);

  const cam = computeCameraBasis();
  const proj = m4Perspective(38 * Math.PI / 180, pw / ph, 10.0, 3200.0);
  const view = m4LookAt(cam.eye, camTarget);
  const viewProj = m4Mul(proj, view);
  latestViewProj = viewProj;

  // 0. Solid 3D Workbench: Chamfered Slab, Steel Under-frame & Procedural Stone Top
  gl.useProgram(solidProg);
  gl.uniformMatrix4fv(solidLocs.uViewProj, false, viewProj);
  gl.uniform3fv(solidLocs.uCamPos, cam.eye);
  if (deskSlabMesh) drawSolidItem(deskSlabMesh, m4Ident(), [0.22, 0.25, 0.29], 0.56, 0.18, 0.0);
  if (deskApronMesh) drawSolidItem(deskApronMesh, m4Ident(), [0.13, 0.15, 0.18], 0.42, 0.48, 0.0);

  const dc = (latestState && latestState.physics && latestState.physics.desk_contact) || null;
  const targetForce = (dc && dc.active) ? Number(dc.normal_force_n || 0) : 0.0;
  smoothContactForce += (targetForce - smoothContactForce) * 0.25;
  if (deskTopMesh && deskProg) {
    gl.useProgram(deskProg);
    gl.uniformMatrix4fv(deskLocs.uViewProj, false, viewProj);
    gl.uniform3fv(deskLocs.uCamPos, cam.eye);
    gl.uniform2f(deskLocs.uContactPos, (dc && dc.pos) ? dc.pos[0] : 0.0, (dc && dc.pos) ? dc.pos[1] : 0.0);
    gl.uniform1f(deskLocs.uContactForce, smoothContactForce);
    gl.uniform1f(deskLocs.uTime, now * 0.001);
    gl.bindVertexArray(deskTopMesh.vao);
    gl.drawArrays(gl.TRIANGLES, 0, deskTopMesh.count);
  }

  // 1. White writing paper (cleanly above solid tabletop)
  if (camPitch >= -0.02 && paperMesh) {
    gl.useProgram(solidProg);
    gl.uniformMatrix4fv(solidLocs.uViewProj, false, viewProj);
    gl.uniform3fv(solidLocs.uCamPos, cam.eye);
    drawSolidItem(paperMesh, m4Ident(), [0.99, 0.99, 0.995], 0.90, 0.0, 0.16);
  }

  // 2. Origin Axes & Dirty-checked Plotter/Ink/Dropzone lines
  gl.useProgram(lineProg);
  gl.uniformMatrix4fv(lineLocs.uViewProj, false, viewProj);
  gl.enable(gl.BLEND);
  gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
  gl.bindVertexArray(staticLineVao);
  gl.drawArrays(gl.LINES, 0, staticLineCount);

  rebuildDynamicLinesIfNeeded();
  if (dynLineCount > 0) {
    gl.bindVertexArray(dynLineVao);
    gl.drawArrays(gl.LINES, 0, dynLineCount);
  }
  gl.disable(gl.BLEND);

  const { draws, tipWorld } = buildAssemblyDrawList(visAngles);
  latestTipWorld = tipWorld;

  // 3. Stencil Planar Shadows (Z=0.32 above paper & desk top)
  if (camPitch >= -0.02) {
    const shadowProj = m4Mul(viewProj, makePlanarShadowMatrix(0.32));
    gl.useProgram(shadowProg);
    gl.uniformMatrix4fv(shadowLocs.uShadowProj, false, shadowProj);
    gl.enable(gl.STENCIL_TEST);
    gl.stencilFunc(gl.EQUAL, 0, 0xff);
    gl.stencilOp(gl.KEEP, gl.KEEP, gl.INCR);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    gl.depthMask(false);
    gl.depthFunc(gl.LEQUAL);
    for (const d of draws) {
      gl.uniformMatrix4fv(shadowLocs.uModel, false, d.M);
      gl.bindVertexArray(d.mesh.vao);
      gl.drawArrays(gl.TRIANGLES, 0, d.mesh.count);
    }
    gl.depthMask(true);
    gl.depthFunc(gl.LESS);
    gl.disable(gl.BLEND);
    gl.disable(gl.STENCIL_TEST);
  }

  // 4. Solid CAD Parts, ST-3215 Servos & Physics Rigid Bodies
  gl.useProgram(solidProg);
  gl.uniformMatrix4fv(solidLocs.uViewProj, false, viewProj);
  gl.uniform3fv(solidLocs.uCamPos, cam.eye);
  for (const d of draws) {
    drawSolidItem(d.mesh, d.M, d.color, d.rough, d.metal, d.emissive);
  }

  // 5. 3D Tip Drag Gizmo Overlay (RGB Arrows)
  if (gizmoEnabled && ctrlMode !== 'joint') {
    gl.disable(gl.DEPTH_TEST);
    const activeAx = gizmoAxis || hoveredAxis;
    const Ttip = m4Trans(tipWorld[0], tipWorld[1], tipWorld[2]);
    const axes = [
      { id: 'x', rot: m4RotY(Math.PI * 0.5), col: [0.86, 0.15, 0.15] },
      { id: 'y', rot: m4RotX(-Math.PI * 0.5), col: [0.09, 0.64, 0.29] },
      { id: 'z', rot: m4Ident(), col: [0.15, 0.39, 0.92] },
    ];
    for (const ax of axes) {
      const hi = activeAx === ax.id;
      const rShaft = hi ? 2.1 : 1.35;
      const rCone = hi ? 4.8 : 3.4;
      const emit = hi ? 0.55 : 0.25;
      const Mbase = m4Mul(Ttip, ax.rot);
      drawSolidItem(cylMesh, m4Mul(Mbase, m4Scale(rShaft, rShaft, 45.0)), ax.col, 0.3, 0.1, emit);
      drawSolidItem(coneMesh, m4Mul(Mbase, m4Mul(m4Trans(0, 0, 44.0), m4Scale(rCone, rCone, 12.0))), ax.col, 0.3, 0.1, emit);
    }
    drawSolidItem(boxMesh, m4Mul(Ttip, m4Scale(7.0, 7.0, 7.0)), [0.98, 0.98, 0.99], 0.3, 0.1, 0.38);
    gl.enable(gl.DEPTH_TEST);
  }
  gl.bindVertexArray(null);
  if (activeTabIdx === 0 && ctrlMode === 'plan2d') {
    drawPlan2DPad();
    drawZRail();
  }

  requestAnimationFrame(render3D);
}

