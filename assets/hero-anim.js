/* Home page hero: a looping four-scene animation drawn on one canvas.
   1 Arm      the URDF arm (thinned meshes, assets/hero-arm.json) moving through its poses
   2 MoveIt   goal state, interactive marker, planned-path trail, then execution
   3 Console  the operator console as pixel art, stepping through the state machine
   4 Scope    the joint angles of the same motion as oscilloscope traces
   Static CAD picture when JavaScript is off or the reader prefers reduced motion. */
(() => {
  const fig = document.querySelector(".assembly[data-hero]");
  if (!fig || !window.HTMLCanvasElement) return;
  const canvas = fig.querySelector("canvas");
  const tabs = Array.from(fig.querySelectorAll("[data-scene]"));
  const still = fig.querySelector("img");
  const reduce = window.matchMedia && matchMedia("(prefers-reduced-motion: reduce)").matches;
  if (reduce || !canvas.getContext) return;

  const SCENE = 6.2;                    // s per scene
  const FADE = 0.45;                    // s dip between scenes
  const FPS = 30;
  const TAU = Math.PI * 2;
  const POSES = {
    home: [0, 0, 0, 0, 0],
    prep: [0, 0.471, 0.436, 0.035, 0],
    reach: [0.9, 1.05, 0.95, -0.55, 0.6],
    pot: [1.867, 1.553, 1.431, -1.414, 0],
  };
  const JOINT_COLOURS = ["#3b82f6", "#f97316", "#10b981", "#eab308", "#ec4899"];
  const LINK_COLOURS = {
    base_link: [44, 47, 52], link1: [58, 62, 68], link2: [34, 36, 40],
    link3: [226, 229, 233], link4: [212, 216, 221], link5: [46, 49, 54],
  };

  // ---------- small maths ----------
  const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
  const ease = (x) => { x = clamp(x, 0, 1); return x * x * (3 - 2 * x); };
  const lerp = (a, b, t) => a + (b - a) * t;
  const mix = (p, q, t) => p.map((v, i) => lerp(v, q[i], t));
  function matMul(a, b) {
    const o = new Array(9);
    for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++)
      o[r * 3 + c] = a[r * 3] * b[c] + a[r * 3 + 1] * b[3 + c] + a[r * 3 + 2] * b[6 + c];
    return o;
  }
  const matVec = (m, v) => [m[0] * v[0] + m[1] * v[1] + m[2] * v[2], m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
    m[6] * v[0] + m[7] * v[1] + m[8] * v[2]];
  function axisAngle(axis, ang) {
    const n = Math.hypot(...axis), x = axis[0] / n, y = axis[1] / n, z = axis[2] / n;
    const c = Math.cos(ang), s = Math.sin(ang), t = 1 - c;
    return [t * x * x + c, t * x * y - s * z, t * x * z + s * y, t * x * y + s * z, t * y * y + c, t * y * z - s * x,
      t * x * z - s * y, t * y * z + s * x, t * z * z + c];
  }

  // ---------- path of the arm: one motion shared by every scene ----------
  // prep -> reach -> over the pot -> two stirring circles (J5 and a little J1) -> prep
  const KEYS = [[0, POSES.prep], [1.2, POSES.prep], [2.6, POSES.reach], [3.8, POSES.pot]];
  const PATH_END = 9.0;
  function pathAt(t) {
    t = ((t % PATH_END) + PATH_END) % PATH_END;
    if (t <= 3.8) {
      for (let i = 1; i < KEYS.length; i++) {
        if (t <= KEYS[i][0]) {
          const [t0, a] = KEYS[i - 1], [t1, b] = KEYS[i];
          return mix(a, b, ease((t - t0) / (t1 - t0)));
        }
      }
    }
    if (t <= 7.4) {
      const u = (t - 3.8) / 3.6, w = Math.sin(Math.PI * u);
      const q = POSES.pot.slice();
      q[0] += 0.12 * Math.sin(TAU * 2 * u) * w;
      q[2] += 0.06 * Math.cos(TAU * 2 * u) * w - 0.06 * w;
      q[4] += 1.1 * Math.sin(TAU * 2 * u) * w;
      return q;
    }
    return mix(POSES.pot, POSES.prep, ease((t - 7.4) / 1.6));
  }

  // ---------- the arm model ----------
  let model = null;
  function loadModel(data) {
    const links = {};
    for (const [name, flat] of Object.entries(data.links)) {
      const v = new Float32Array(flat.length);
      for (let i = 0; i < flat.length; i++) v[i] = flat[i] / 10000;
      let cx = 0, cy = 0, cz = 0;
      for (let i = 0; i < v.length; i += 3) { cx += v[i]; cy += v[i + 1]; cz += v[i + 2]; }
      const n = v.length / 3;
      links[name] = { v, centre: [cx / n, cy / n, cz / n], colour: LINK_COLOURS[name] || [90, 95, 102] };
    }
    const total = Object.values(links).reduce((s, l) => s + l.v.length / 9, 0);
    model = { joints: data.joints, root: data.root, links, total,
      sx: new Float32Array(total * 3), sy: new Float32Array(total * 3),
      depth: new Float32Array(total), shade: new Float32Array(total), owner: new Array(total), order: new Uint32Array(total) };
  }
  function poses(q) {
    const out = { [model.root]: { R: [1, 0, 0, 0, 1, 0, 0, 0, 1], p: [0, 0, 0] } };
    let k = 0;
    for (const j of model.joints) {
      const parent = out[j.parent];
      let R = matMul(parent.R, j.rot);
      const off = matVec(parent.R, j.xyz);
      const p = [parent.p[0] + off[0], parent.p[1] + off[1], parent.p[2] + off[2]];
      if (j.axis) R = matMul(R, axisAngle(j.axis, q[k++] || 0));
      out[j.child] = { R, p };
    }
    return out;
  }
  function toWorld(pose, local) {
    const v = matVec(pose.R, local);
    return [v[0] + pose.p[0], v[1] + pose.p[1], v[2] + pose.p[2]];
  }
  const endEffector = (q) => { const P = poses(q); return toWorld(P.link5, model.links.link5.centre); };

  // ---------- camera (orthographic, z up) ----------
  function camera(yaw, pitch, scale, cx, cy, target) {
    const cyw = Math.cos(yaw), syw = Math.sin(yaw), cp = Math.cos(pitch), sp = Math.sin(pitch);
    const d = [cp * cyw, cp * syw, sp], r = [-syw, cyw, 0], u = [-sp * cyw, -sp * syw, cp];
    const L = [d[0] * 0.55 + r[0] * 0.35, d[1] * 0.55 + r[1] * 0.35, d[2] * 0.55 + 0.75];
    const ln = Math.hypot(...L);
    return { d, r, u, scale, cx, cy, target, light: L.map((x) => x / ln) };
  }
  function project(cam, p) {
    const x = p[0] - cam.target[0], y = p[1] - cam.target[1], z = p[2] - cam.target[2];
    return [cam.cx + cam.scale * (x * cam.r[0] + y * cam.r[1] + z * cam.r[2]),
      cam.cy - cam.scale * (x * cam.u[0] + y * cam.u[1] + z * cam.u[2]),
      x * cam.d[0] + y * cam.d[1] + z * cam.d[2]];
  }

  // Draws the arm. style: {flat: "rgb" for a one-colour silhouette, alpha}
  function drawArm(ctx, cam, q, style = {}) {
    const P = poses(q), m = model;
    let n = 0;
    for (const [name, link] of Object.entries(m.links)) {
      const pose = P[name];
      if (!pose) continue;
      const R = pose.R, t = pose.p, v = link.v;
      for (let i = 0; i < v.length; i += 9, n++) {
        let dsum = 0;
        const w = [];
        for (let k = 0; k < 3; k++) {
          const a = v[i + 3 * k], b = v[i + 3 * k + 1], c = v[i + 3 * k + 2];
          const wx = R[0] * a + R[1] * b + R[2] * c + t[0], wy = R[3] * a + R[4] * b + R[5] * c + t[1],
            wz = R[6] * a + R[7] * b + R[8] * c + t[2];
          w.push(wx, wy, wz);
          const s = project(cam, [wx, wy, wz]);
          m.sx[n * 3 + k] = s[0]; m.sy[n * 3 + k] = s[1]; dsum += s[2];
        }
        const e1 = [w[3] - w[0], w[4] - w[1], w[5] - w[2]], e2 = [w[6] - w[0], w[7] - w[1], w[8] - w[2]];
        const nx = e1[1] * e2[2] - e1[2] * e2[1], ny = e1[2] * e2[0] - e1[0] * e2[2], nz = e1[0] * e2[1] - e1[1] * e2[0];
        const nl = Math.hypot(nx, ny, nz) || 1;
        m.shade[n] = Math.abs(nx * cam.light[0] + ny * cam.light[1] + nz * cam.light[2]) / nl;
        m.depth[n] = dsum;
        m.owner[n] = link.colour;
        m.order[n] = n;
      }
    }
    const order = Array.from(m.order.subarray(0, n)).sort((a, b) => m.depth[a] - m.depth[b]);
    ctx.save();
    ctx.lineJoin = "round";
    ctx.lineWidth = 0.6;
    if (style.alpha !== undefined) ctx.globalAlpha = style.alpha;
    for (const i of order) {
      let fill;
      if (style.flat) fill = style.flat;
      else {
        const c = m.owner[i], k = 0.42 + 0.62 * m.shade[i];
        fill = `rgb(${clamp(c[0] * k, 0, 255) | 0},${clamp(c[1] * k, 0, 255) | 0},${clamp(c[2] * k, 0, 255) | 0})`;
      }
      ctx.beginPath();
      ctx.moveTo(m.sx[i * 3], m.sy[i * 3]);
      ctx.lineTo(m.sx[i * 3 + 1], m.sy[i * 3 + 1]);
      ctx.lineTo(m.sx[i * 3 + 2], m.sy[i * 3 + 2]);
      ctx.closePath();
      ctx.fillStyle = fill;
      ctx.strokeStyle = fill;
      ctx.fill();
      ctx.stroke();
    }
    ctx.restore();
  }

  function floor(ctx, cam, colour, extent = 0.42, step = 0.06) {
    ctx.save();
    ctx.strokeStyle = colour;
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let v = -extent; v <= extent + 1e-6; v += step) {
      let a = project(cam, [v, -extent, 0]), b = project(cam, [v, extent, 0]);
      ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]);
      a = project(cam, [-extent, v, 0]); b = project(cam, [extent, v, 0]);
      ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]);
    }
    ctx.stroke();
    ctx.restore();
  }
  function axes(ctx, cam) {
    const o = project(cam, [0, 0, 0.001]);
    [[1, 0, 0, "#e5484d"], [0, 1, 0, "#30a46c"], [0, 0, 1, "#3e63dd"]].forEach(([x, y, z, c]) => {
      const p = project(cam, [x * 0.05, y * 0.05, z * 0.05 + 0.001]);
      ctx.strokeStyle = c; ctx.lineWidth = 1.6;
      ctx.beginPath(); ctx.moveTo(o[0], o[1]); ctx.lineTo(p[0], p[1]); ctx.stroke();
    });
  }
  function label(ctx, W, H, lines, dark) {
    ctx.save();
    ctx.font = `500 ${Math.round(clamp(W / 46, 9.5, 12))}px "IBM Plex Mono", ui-monospace, monospace`;
    ctx.textBaseline = "top";
    let y = 12;
    for (const [text, colour] of lines) {
      ctx.fillStyle = colour || (dark ? "#b7f7c9" : "#55636f");
      ctx.fillText(text, 14, y);
      y += Math.round(clamp(W / 46, 9.5, 12) * 1.45);
    }
    ctx.restore();
  }

  // ---------- scene 1: the arm ----------
  function sceneArm(ctx, W, H, t) {
    const cam = camera(-1.2 + 0.55 * (t / SCENE), 0.42, Math.min(W, H * 1.35) * 1.22, W * 0.56, H * 0.62, [-0.02, 0, 0.15]);
    floor(ctx, cam, "rgba(120,140,160,.18)");
    const base = project(cam, [0, 0, 0]);
    ctx.fillStyle = "rgba(30,40,50,.10)";
    ctx.beginPath(); ctx.ellipse(base[0], base[1] + 2, W * 0.12, W * 0.035, 0, 0, TAU); ctx.fill();
    drawArm(ctx, cam, pathAt(t * 1.35));
    axes(ctx, cam);
    const q = pathAt(t * 1.35);
    label(ctx, W, H, [["URDF  /joint_states"], ...q.map((v, i) => [`J${i + 1} ${(v * 180 / Math.PI >= 0 ? "+" : "")}${(v * 180 / Math.PI).toFixed(1)}°`, JOINT_COLOURS[i]])]);
  }

  // ---------- scene 2: MoveIt ----------
  let trail = null;
  function sceneMoveIt(ctx, W, H, t) {
    const cam = camera(0.62, 0.5, Math.min(W, H * 1.35) * 1.15, W * 0.55, H * 0.6, [0.02, 0.05, 0.12]);
    const key = `${W}x${H}`;
    const A = POSES.prep, B = [1.25, 1.35, 1.25, -1.0, 0.0];
    const via = (u) => { const q = mix(A, B, ease(u)); q[1] -= 0.25 * Math.sin(Math.PI * u); q[2] -= 0.2 * Math.sin(Math.PI * u); return q; };
    if (!trail || trail.key !== key) {
      // ghosts: each arm drawn once as a flat silhouette, composited later
      const ghosts = [];
      for (let k = 1; k <= 6; k++) {
        const off = document.createElement("canvas");
        off.width = canvas.width; off.height = canvas.height;
        const g = off.getContext("2d");
        g.setTransform(canvas.width / W, 0, 0, canvas.height / H, 0, 0);
        drawArm(g, cam, via(k / 7), { flat: "rgb(126,92,214)" });
        ghosts.push(off);
      }
      const goal = document.createElement("canvas");
      goal.width = canvas.width; goal.height = canvas.height;
      const g = goal.getContext("2d");
      g.setTransform(canvas.width / W, 0, 0, canvas.height / H, 0, 0);
      drawArm(g, cam, B, { flat: "rgb(255,140,40)" });
      trail = { key, ghosts, goal };
    }
    ctx.fillStyle = "#30343a";
    ctx.fillRect(0, 0, W, H);
    floor(ctx, cam, "rgba(200,205,212,.22)");
    ctx.save();
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.globalAlpha = 0.45;
    ctx.drawImage(trail.goal, 0, 0);
    const shown = clamp(Math.floor((t - 1.2) / 0.22), 0, 6);
    for (let k = 0; k < shown; k++) { ctx.globalAlpha = 0.16 + 0.03 * k; ctx.drawImage(trail.ghosts[k], 0, 0); }
    ctx.restore();
    const run = ease((t - 2.8) / 2.4);
    drawArm(ctx, cam, via(run));
    // interactive marker at the goal
    const ee = project(cam, endEffector(B));
    const spin = t * 0.8;
    [["#e5484d", 0], ["#30a46c", 1], ["#3e63dd", 2]].forEach(([c, i]) => {
      ctx.strokeStyle = c; ctx.lineWidth = 2.2; ctx.globalAlpha = 0.85;
      ctx.beginPath();
      ctx.ellipse(ee[0], ee[1], W * 0.06, W * (0.016 + 0.018 * i), spin * (i - 1) * 0.3 + i * 1.05, 0, TAU);
      ctx.stroke();
    });
    ctx.globalAlpha = 1;
    const status = t < 1.2 ? "Planning…" : t < 2.8 ? "Plan ✓  RRTConnect" : run < 1 ? "Executing ▸ arm_controller" : "Done";
    label(ctx, W, H, [["MotionPlanning  /move_group", "#d9dde3"], ["group: arm", "#9aa3ad"], [status, t < 1.2 ? "#ffcf70" : "#8ee6a3"]], true);
  }

  // ---------- scene 3: the console as pixel art ----------
  const GLYPH = {
    A: "010101111101101", B: "110101110101110", C: "011100100100011", D: "110101101101110", E: "111100110100111",
    F: "111100110100100", G: "011100101101011", H: "101101111101101", I: "111010010010111", J: "001001001101010",
    K: "101101110101101", L: "100100100100111", M: "101111111101101", N: "110101101101101", O: "010101101101010",
    P: "110101110100100", Q: "010101101110011", R: "110101110101101", S: "011100010001110", T: "111010010010010",
    U: "101101101101111", V: "101101101101010", W: "101101111111101", X: "101101010101101", Y: "101101010010010",
    Z: "111001010100111", 0: "111101101101111", 1: "010110010010111", 2: "110001010100111", 3: "110001010001110",
    4: "101101111001001", 5: "111100110001110", 6: "011100111101111", 7: "111001010010010", 8: "111101111101111",
    9: "111101111001110", "-": "000000111000000", ".": "000000000000010", ":": "000010000010000",
    ">": "100010001010100", "/": "001001010100100", "+": "000010111010000", " ": "000000000000000",
  };
  function px(g, text, x, y, colour) {
    g.fillStyle = colour;
    for (const ch of text.toUpperCase()) {
      const bits = GLYPH[ch] || GLYPH[" "];
      for (let i = 0; i < 15; i++) if (bits[i] === "1") g.fillRect(x + (i % 3), y + ((i / 3) | 0), 1, 1);
      x += 4;
    }
  }
  const pxWidth = (text) => text.length * 4 - 1;
  const STRIP = ["BOOT", "INIT", "CALIB", "STOW", "READY", "TEACH"];
  const TABS = ["STATE", "TRAJ", "EDIT", "SCOPE", "LOG"];
  const PW = 200, PH = 120;
  const pixel = document.createElement("canvas");
  pixel.width = PW; pixel.height = PH;
  function line(g, x0, y0, x1, y1, colour, thick = 1) {
    g.fillStyle = colour;
    const n = Math.max(Math.abs(x1 - x0), Math.abs(y1 - y0), 1);
    for (let i = 0; i <= n; i++) {
      const x = Math.round(lerp(x0, x1, i / n)), y = Math.round(lerp(y0, y1, i / n));
      g.fillRect(x - (thick >> 1), y - (thick >> 1), thick, thick);
    }
  }
  function cursorAt(g, x, y, down) {
    const shape = ["1000000", "1100000", "1210000", "1221000", "1222100", "1222210", "1221111", "1101000", "1000100"];
    shape.forEach((row, r) => [...row].forEach((c, k) => {
      if (c === "0") return;
      g.fillStyle = c === "1" ? "#111" : down ? "#ffd84d" : "#fff";
      g.fillRect(x + k, y + r, 1, 1);
    }));
  }
  function sceneConsole(ctx, W, H, t) {
    const g = pixel.getContext("2d");
    // timeline: which state is current, where the cursor goes
    const steps = [[0.0, 0], [0.9, 1], [1.5, 2], [2.0, 3], [3.0, 4], [3.6, 5]];
    let s = 0;
    for (const [at, k] of steps) if (t >= at) s = k;
    const teaching = s === 5, recording = t > 4.0 && t < 5.2;
    g.fillStyle = "#dfe5ec"; g.fillRect(0, 0, PW, PH);
    // window
    g.fillStyle = "#ffffff"; g.fillRect(3, 3, PW - 6, PH - 6);
    g.fillStyle = "#c3ccd6"; g.fillRect(3, 3, PW - 6, 1); g.fillRect(3, PH - 4, PW - 6, 1); g.fillRect(3, 3, 1, PH - 6); g.fillRect(PW - 4, 3, 1, PH - 6);
    g.fillStyle = "#edf1f5"; g.fillRect(4, 4, PW - 8, 8);
    [["#ff5f57", 7], ["#febc2e", 11], ["#28c840", 15]].forEach(([c, x]) => { g.fillStyle = c; g.fillRect(x, 6, 3, 3); });
    px(g, "REMIBOT CONSOLE", 22, 6, "#4b5563");
    g.fillStyle = "#ede9fe"; g.fillRect(PW - 40, 5, 33, 7); px(g, "SIM", PW - 37, 6, "#6d28d9");
    if (recording && Math.floor(t * 4) % 2 === 0) { g.fillStyle = "#fde8e8"; g.fillRect(PW - 72, 5, 28, 7); g.fillStyle = "#dc2626"; g.fillRect(PW - 70, 7, 3, 3); px(g, "REC", PW - 65, 6, "#dc2626"); }
    // state strip
    STRIP.forEach((name, i) => {
      const x = 7 + i * 24, on = i === s;
      g.fillStyle = on ? "#dbeafe" : "#f3f5f8"; g.fillRect(x, 15, 22, 9);
      g.fillStyle = on ? "#2563eb" : "#d5dbe2"; g.fillRect(x, 15, 22, 1); g.fillRect(x, 23, 22, 1);
      px(g, name, x + 11 - (pxWidth(name) >> 1), 17, on ? "#1d4ed8" : "#9aa4b1");
    });
    const nextLabel = ["INIT", "ZERO", "", "WORK", "TEACH", "REC"][s];
    if (nextLabel) { g.fillStyle = "#2563eb"; g.fillRect(156, 15, 37, 9); px(g, nextLabel, 174 - (pxWidth(nextLabel) >> 1), 17, "#fff"); }
    // tabs
    const scopeClick = t > 5.3;
    TABS.forEach((name, i) => {
      const x = 7 + i * 30, on = scopeClick ? i === 3 : i === 0;
      px(g, name, x + 2, 28, on ? "#111827" : "#8a94a0");
      if (on) { g.fillStyle = "#2563eb"; g.fillRect(x, 34, pxWidth(name) + 4, 1); }
    });
    g.fillStyle = "#e5e9ee"; g.fillRect(4, 36, PW - 8, 1);
    // left: buttons
    const buttons = ["INIT", "WORK", "STOW", "TEACH", "REC", "REPLAY", "PREP", "POT", "STIR"];
    const enabled = [[0], [0], [1], [3, 4], [3, 4, 6], [4], [5, 6], [], []][s] || [];
    const act = { 0: [0], 1: [0], 2: [], 3: [1, 3], 4: [6, 3], 5: [3, 4] }[s] || [];
    buttons.forEach((name, i) => {
      const x = 8 + (i % 3) * 30, y = 40 + ((i / 3) | 0) * 11, on = act.includes(i);
      const rec = name === "REC" && recording;
      g.fillStyle = rec ? "#fff1f1" : on ? "#f8fafc" : "#f6f7f9"; g.fillRect(x, y, 28, 9);
      g.fillStyle = rec ? "#dc2626" : on ? "#94a3b8" : "#e3e7ec";
      g.fillRect(x, y, 28, 1); g.fillRect(x, y + 8, 28, 1); g.fillRect(x, y, 1, 9); g.fillRect(x + 27, y, 1, 9);
      px(g, name, x + 14 - (pxWidth(name) >> 1), y + 2, rec ? "#dc2626" : on ? "#1f2937" : "#b8c0ca");
    });
    // left: joint table
    const q = teaching ? pathAt(1.2 + (t - 3.6) * 1.1) : s >= 4 ? POSES.prep : POSES.home;
    q.forEach((v, i) => {
      const y = 74 + i * 6;
      px(g, `J${i + 1}`, 9, y, JOINT_COLOURS[i]);
      const deg = Math.round(v * 180 / Math.PI);
      px(g, `${deg >= 0 ? "+" : "-"}${Math.abs(deg)}`, 22, y, "#374151");
      g.fillStyle = "#eef1f4"; g.fillRect(42, y + 1, 50, 3);
      g.fillStyle = JOINT_COLOURS[i]; g.fillRect(67, y + 1, clamp(Math.round(deg / 4), -25, 25), 3);
    });
    // right: live arm, stick figure from the real kinematics
    g.fillStyle = "#fafbfc"; g.fillRect(100, 40, 92, 64);
    g.fillStyle = "#e5e9ee"; for (let x = 104; x < 190; x += 8) g.fillRect(x, 92, 4, 1);
    const P = poses(q);
    const camP = camera(-1.0, 0.3, 140, 146, 92, [0, 0, 0]);
    const chain = ["base_link", "link1", "link2", "link3", "link4", "link5"].map((n) => project(camP, P[n].p));
    chain.push(project(camP, endEffector(q)));
    for (let i = 0; i + 1 < chain.length; i++) {
      line(g, Math.round(chain[i][0]), Math.round(chain[i][1]), Math.round(chain[i + 1][0]), Math.round(chain[i + 1][1]), i >= 3 ? "#9aa3ad" : "#2a2e34", 3);
    }
    chain.forEach((c, i) => { g.fillStyle = i ? "#2563eb" : "#2a2e34"; g.fillRect(Math.round(c[0]) - 1, Math.round(c[1]) - 1, 3, 3); });
    g.fillStyle = "#2a2e34"; g.fillRect(138, 93, 16, 3);
    // ESTOP bar
    g.fillStyle = "#e6f4ea"; g.fillRect(7, PH - 12, 40, 7); px(g, "ESTOP OK", 9, PH - 11, "#1e6b3a");
    g.fillStyle = "#c62828"; g.fillRect(PW - 40, PH - 12, 33, 7); px(g, "ESTOP", PW - 34, PH - 11, "#fff");
    // cursor: from Next to Next, then to the SCOPE tab
    const targets = [[0, [174, 22]], [0.85, [174, 22]], [1.4, [174, 22]], [2.8, [174, 22]], [3.5, [22, 76]], [4.0, [64, 54]], [4.9, [64, 54]], [5.3, [102, 31]], [9, [102, 31]]];
    let cx = 174, cy = 22;
    for (let i = 1; i < targets.length; i++) {
      if (t <= targets[i][0]) {
        const [t0, a] = targets[i - 1], [t1, b] = targets[i], u = ease((t - t0) / (t1 - t0));
        cx = lerp(a[0], b[0], u); cy = lerp(a[1], b[1], u);
        break;
      }
    }
    const down = [0.9, 1.5, 3.0, 3.6, 4.0, 5.3].some((at) => t >= at && t < at + 0.18);
    cursorAt(g, Math.round(cx), Math.round(cy), down);
    // blit, pixelated; zoom into the SCOPE tab at the end
    const z = 1 + 2.2 * ease((t - 5.45) / 0.75);
    const scale = Math.min(W / PW, H / PH) * z;
    const fx = 102, fy = 31;
    const ox = W / 2 - (z > 1 ? lerp(PW / 2, fx, (z - 1) / 2.2) : PW / 2) * scale;
    const oy = H / 2 - (z > 1 ? lerp(PH / 2, fy, (z - 1) / 2.2) : PH / 2) * scale;
    ctx.fillStyle = "#dfe5ec"; ctx.fillRect(0, 0, W, H);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(pixel, ox, oy, PW * scale, PH * scale);
    ctx.imageSmoothingEnabled = true;
  }

  // ---------- scene 4: the scope ----------
  const SAMPLES = 360;
  const scopeData = [];
  function sceneScope(ctx, W, H, t) {
    if (!scopeData.length) for (let k = 0; k < SAMPLES; k++) scopeData.push(pathAt(PATH_END * k / SAMPLES));
    const g = ctx;
    g.fillStyle = "#06110c"; g.fillRect(0, 0, W, H);
    const L = 12, R = W - 12, T = 30, B = H - 14, w = R - L, h = B - T;
    g.strokeStyle = "rgba(70,190,120,.16)"; g.lineWidth = 1;
    g.beginPath();
    for (let i = 0; i <= 10; i++) { const x = L + w * i / 10; g.moveTo(x, T); g.lineTo(x, B); }
    for (let i = 0; i <= 8; i++) { const y = T + h * i / 8; g.moveTo(L, y); g.lineTo(R, y); }
    g.stroke();
    g.strokeStyle = "rgba(70,190,120,.38)";
    g.beginPath(); g.moveTo(L, T + h / 2); g.lineTo(R, T + h / 2); g.moveTo(L + w / 2, T); g.lineTo(L + w / 2, B); g.stroke();
    const beam = clamp(t / (SCENE - 0.6), 0, 1);            // fraction of the sweep drawn
    const yOf = (v) => T + h / 2 - v / (Math.PI * 0.72) * (h / 2);
    for (let j = 0; j < 5; j++) {            // last sweep, fading on the phosphor
      g.save();
      g.globalAlpha = 0.16;
      g.strokeStyle = JOINT_COLOURS[j];
      g.lineWidth = 1.4;
      g.beginPath();
      for (let k = Math.floor(SAMPLES * beam); k < SAMPLES; k++) {
        const x = L + w * k / (SAMPLES - 1), y = yOf(scopeData[k][j] - (j === 1 || j === 2 ? 0.9 : 0));
        k > Math.floor(SAMPLES * beam) ? g.lineTo(x, y) : g.moveTo(x, y);
      }
      g.stroke();
      g.restore();
    }
    for (let j = 0; j < 5; j++) {
      g.save();
      g.strokeStyle = JOINT_COLOURS[j];
      g.shadowColor = JOINT_COLOURS[j];
      g.shadowBlur = 7;
      g.lineWidth = 1.8;
      g.beginPath();
      const n = Math.max(2, Math.floor(SAMPLES * beam));
      for (let k = 0; k < n; k++) {
        const x = L + w * k / (SAMPLES - 1), y = yOf(scopeData[k][j] - (j === 1 || j === 2 ? 0.9 : 0));
        k ? g.lineTo(x, y) : g.moveTo(x, y);
      }
      g.stroke();
      g.restore();
    }
    // the beam
    const bx = L + w * beam;
    const grad = g.createLinearGradient(bx - 26, 0, bx + 2, 0);
    grad.addColorStop(0, "rgba(140,255,180,0)"); grad.addColorStop(1, "rgba(140,255,180,.28)");
    g.fillStyle = grad; g.fillRect(bx - 26, T, 28, h);
    // read-outs
    const k = clamp(Math.floor(SAMPLES * beam) - 1, 0, SAMPLES - 1);
    g.font = `500 ${Math.round(clamp(W / 50, 9, 11.5))}px "IBM Plex Mono", ui-monospace, monospace`;
    g.textBaseline = "top";
    g.fillStyle = "#8ee6a3"; g.fillText("SCOPE  JOINTS  100 Hz", L, 9);
    const colW = Math.min(64, (w - 150) / 5);
    for (let j = 0; j < 5; j++) {
      const deg = scopeData[k][j] * 180 / Math.PI;
      g.fillStyle = JOINT_COLOURS[j];
      g.fillText(`J${j + 1} ${deg >= 0 ? "+" : ""}${deg.toFixed(0)}°`, R - (5 - j) * colW, 9);
    }
    g.fillStyle = "#3f8f5f"; g.fillText("▸ T", L + 2, B - 12);
  }

  // ---------- loop ----------
  const SCENES = [sceneArm, sceneMoveIt, sceneConsole, sceneScope];
  let scene = 0, start = performance.now(), visible = true, raf = 0, last = 0, W = 0, H = 0;
  function resize() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    W = canvas.clientWidth; H = canvas.clientHeight;
    canvas.width = Math.round(W * dpr); canvas.height = Math.round(H * dpr);
    canvas.getContext("2d").setTransform(dpr, 0, 0, dpr, 0, 0);
    trail = null;
  }
  function draw(now) {
    const ctx = canvas.getContext("2d");
    let t = (now - start) / 1000;
    if (t >= SCENE) { scene = (scene + 1) % SCENES.length; start = now; t = 0; }
    ctx.clearRect(0, 0, W, H);
    SCENES[scene](ctx, W, H, t);
    // dip between scenes; the console zooms into its SCOPE tab instead of fading out
    const dipIn = scene === 3 ? 0 : 1 - t / FADE;
    const dipOut = scene === 2 ? 0 : (t - (SCENE - FADE)) / FADE;
    const dip = clamp(Math.max(dipIn, dipOut), 0, 1);
    if (dip > 0) {
      ctx.fillStyle = `rgba(244,247,251,${dip})`;
      ctx.fillRect(0, 0, W, H);
    }
    tabs.forEach((tab, i) => {
      tab.classList.toggle("on", i === scene);
      tab.style.setProperty("--p", i === scene ? (t / SCENE).toFixed(3) : "0");
    });
  }
  function frame(now) {
    raf = 0;
    if (!visible || document.hidden) return;
    if (now - last >= 1000 / FPS - 2) { last = now; draw(now); }
    raf = requestAnimationFrame(frame);
  }
  const run = () => { if (!raf) raf = requestAnimationFrame(frame); };
  tabs.forEach((tab, i) => tab.addEventListener("click", () => { scene = i; start = performance.now(); run(); }));
  // for screenshots and tests: hero.seek(scene, t) draws one frame and stops the loop
  window.remibotHero = {
    seek(i, t) { visible = false; scene = i; start = performance.now() - t * 1000; draw(performance.now()); },
  };
  fetch(fig.dataset.model).then((r) => r.json()).then((data) => {
    loadModel(data);
    fig.classList.add("animated");
    resize();
    window.addEventListener("resize", resize);
    new IntersectionObserver((entries) => {
      visible = entries.some((e) => e.isIntersecting);
      if (visible) { start = performance.now() - ((performance.now() - start) % (SCENE * 1000)); run(); }
    }).observe(fig);
    document.addEventListener("visibilitychange", run);
    run();
  }).catch(() => { /* keep the still */ });
})();
