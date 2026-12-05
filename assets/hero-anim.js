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
  const FPS = 30;
  const TAU = Math.PI * 2;
  const POSES = {
    home: [0, 0, 0, 0, 0],
    prep: [0, 0.471, 0.436, 0.035, 0],
    reach: [0.9, 1.05, 0.95, -0.55, 0.6],
    pot: [1.867, 1.553, 1.431, -1.414, 0],
  };
  const JOINT_COLOURS = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac"];   // as in the console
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
  function label(ctx, W, H, lines, dark, alpha = 1) {
    if (alpha <= 0) return;
    ctx.save();
    ctx.globalAlpha = alpha;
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

  // ---------- framing: fit the arm's whole motion into the canvas ----------
  // Projects every vertex of the given poses (at scale 1) and returns scale and
  // centre so that the union box fills fh of the height (or fw of the width),
  // centred at (ax W, ay H). Cached per scene and canvas size.
  const fits = {};
  function fit(key, yaws, pitch, qs, W, H, fw, fh, ax, ay) {
    const id = `${key}:${W}x${H}`;
    if (fits[id]) return fits[id];
    let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
    for (const yaw of yaws) {
      const cam = camera(yaw, pitch, 1, 0, 0, [0, 0, 0]);
      for (const q of qs) {
        const P = poses(q);
        for (const [name, link] of Object.entries(model.links)) {
          const pose = P[name], v = link.v;
          for (let i = 0; i < v.length; i += 3) {
            const s = project(cam, toWorld(pose, [v[i], v[i + 1], v[i + 2]]));
            if (s[0] < x0) x0 = s[0]; if (s[0] > x1) x1 = s[0];
            if (s[1] < y0) y0 = s[1]; if (s[1] > y1) y1 = s[1];
          }
        }
      }
    }
    const scale = Math.min(fh * H / (y1 - y0), fw * W / (x1 - x0));
    fits[id] = { scale, cx: ax * W - scale * (x0 + x1) / 2, cy: ay * H - scale * (y0 + y1) / 2 };
    return fits[id];
  }
  const ARM_YAW = [-0.55, 0.3], ARM_PITCH = 0.42;
  function armView(W, H, t) {
    const yaw = lerp(ARM_YAW[0], ARM_YAW[1], clamp(t / SCENE, 0, 1));
    const qs = Array.from({ length: 14 }, (_, k) => pathAt(PATH_END * k / 14));
    const f = fit("arm", [ARM_YAW[0], (ARM_YAW[0] + ARM_YAW[1]) / 2, ARM_YAW[1]], ARM_PITCH, qs, W, H, 0.8, 0.74, 0.56, 0.5);
    return { yaw, pitch: ARM_PITCH, ...f };
  }
  const MOVE_A = POSES.prep, MOVE_B = [1.25, 1.35, 1.25, -1.0, 0.0];
  function moveVia(u) {
    const q = mix(MOVE_A, MOVE_B, ease(u));
    q[1] -= 0.25 * Math.sin(Math.PI * u); q[2] -= 0.2 * Math.sin(Math.PI * u);
    return q;
  }
  function moveView(W, H) {
    const qs = Array.from({ length: 9 }, (_, k) => moveVia(k / 8));
    const f = fit("moveit", [0.62], 0.5, qs, W, H, 0.74, 0.66, 0.55, 0.56);
    return { yaw: 0.62, pitch: 0.5, ...f };
  }
  const camOf = (v) => camera(v.yaw, v.pitch, v.scale, v.cx, v.cy, [0, 0, 0]);

  // ---------- scene 1: the arm ----------
  function sceneArm(ctx, W, H, t) {
    const cam = camOf(armView(W, H, t));
    floor(ctx, cam, "rgba(120,140,160,.18)");
    const base = project(cam, [0, 0, 0]);
    ctx.fillStyle = "rgba(30,40,50,.10)";
    ctx.beginPath(); ctx.ellipse(base[0], base[1] + 2, cam.scale * 0.11, cam.scale * 0.032, 0, 0, TAU); ctx.fill();
    const q = pathAt(t * PATH_END / SCENE);
    drawArm(ctx, cam, q);
    axes(ctx, cam);
    armLabel(ctx, W, H, q, 1);
  }
  function armLabel(ctx, W, H, q, alpha) {
    label(ctx, W, H, [["URDF  /joint_states"], ...q.map((v, i) => [`J${i + 1} ${(v * 180 / Math.PI >= 0 ? "+" : "")}${(v * 180 / Math.PI).toFixed(1)}°`, JOINT_COLOURS[i]])], false, alpha);
  }

  // ---------- scene 2: MoveIt ----------
  let trail = null;
  function sceneMoveIt(ctx, W, H, t) {
    const cam = camOf(moveView(W, H));
    const key = `${W}x${H}`;
    const B = MOVE_B, via = moveVia;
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
    ctx.globalAlpha = 0.45 * ease(t / 0.7);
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
      ctx.ellipse(ee[0], ee[1], cam.scale * 0.055, cam.scale * (0.014 + 0.016 * i), spin * (i - 1) * 0.3 + i * 1.05, 0, TAU);
      ctx.stroke();
    });
    ctx.globalAlpha = 1;
    const status = t < 1.2 ? "Planning…" : t < 2.8 ? "Plan ✓  RRTConnect" : run < 1 ? "Executing ▸ arm_controller" : "Done";
    label(ctx, W, H, [["MotionPlanning  /move_group", "#d9dde3"], ["group: arm", "#9aa3ad"], [status, t < 1.2 ? "#ffcf70" : "#8ee6a3"]], true, ease(t / 0.4));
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

  // ---------- transitions: each one belongs to the pair of scenes it joins ----------
  const TR = 0.85;                      // s
  const dark = "#06110c";
  function frameOf(i, t) {              // one frame of scene i, as an image at full resolution
    const off = document.createElement("canvas");
    off.width = canvas.width; off.height = canvas.height;
    const g = off.getContext("2d");
    g.setTransform(canvas.width / W, 0, 0, canvas.height / H, 0, 0);
    SCENES[i](g, W, H, t);
    return off;
  }
  const blit = (ctx, img) => { ctx.save(); ctx.setTransform(1, 0, 0, 1, 0, 0); ctx.drawImage(img, 0, 0); ctx.restore(); };
  let cache = null;
  function frames(i) {
    if (!cache || cache.i !== i || cache.w !== canvas.width) {
      cache = { i, w: canvas.width, out: frameOf(i, SCENE), in: frameOf((i + 1) % 4, 0) };
    }
    return cache;
  }
  // Arm -> MoveIt: the same arm stays; the camera glides to the MoveIt view and the
  // background darkens into RViz.
  function morph(ctx, p) {
    const e = ease(p), a = armView(W, H, SCENE), b = moveView(W, H);
    const v = { yaw: lerp(a.yaw, b.yaw, e), pitch: lerp(a.pitch, b.pitch, e), scale: lerp(a.scale, b.scale, e),
      cx: lerp(a.cx, b.cx, e), cy: lerp(a.cy, b.cy, e) };
    const cam = camOf(v);
    ctx.fillStyle = `rgba(48,52,58,${e})`;
    ctx.fillRect(0, 0, W, H);
    floor(ctx, cam, `rgba(${lerp(120, 200, e) | 0},${lerp(140, 205, e) | 0},${lerp(160, 212, e) | 0},${lerp(0.18, 0.22, e)})`);
    const base = project(cam, [0, 0, 0]);
    ctx.fillStyle = `rgba(30,40,50,${0.1 * (1 - e)})`;
    ctx.beginPath(); ctx.ellipse(base[0], base[1] + 2, cam.scale * 0.11, cam.scale * 0.032, 0, 0, TAU); ctx.fill();
    drawArm(ctx, cam, POSES.prep);
    ctx.save(); ctx.globalAlpha = 1 - e; axes(ctx, cam); ctx.restore();
    armLabel(ctx, W, H, POSES.prep, 1 - ease(p * 2));
  }
  // MoveIt -> Console: the frame breaks into ever coarser pixels, which then resolve
  // into the pixel-art console.
  const small = document.createElement("canvas");
  function pixelate(ctx, img, block) {
    const w = Math.max(1, Math.ceil(canvas.width / block)), h = Math.max(1, Math.ceil(canvas.height / block));
    small.width = w; small.height = h;
    const g = small.getContext("2d");
    g.imageSmoothingEnabled = true;
    g.drawImage(img, 0, 0, w, h);
    ctx.save(); ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(small, 0, 0, w, h, 0, 0, w * block, h * block);
    ctx.restore();
  }
  function pixels(ctx, p, f) {
    const big = 26 * (canvas.width / W);
    if (p < 0.5) pixelate(ctx, f.out, Math.max(1, Math.round(lerp(1, big, ease(p / 0.5)))));
    else pixelate(ctx, f.in, Math.max(1, Math.round(lerp(big, 1, ease((p - 0.5) / 0.5)))));
  }
  // Console -> Scope: the console screen goes dark, then the scope switches on like
  // a CRT: a bright line that opens into the picture.
  function crtOn(ctx, p, f) {
    if (p < 0.28) {
      blit(ctx, f.out);
      ctx.fillStyle = `rgba(6,17,12,${ease(p / 0.28)})`;
      ctx.fillRect(0, 0, W, H);
      return;
    }
    const q = (p - 0.28) / 0.72;
    ctx.fillStyle = dark; ctx.fillRect(0, 0, W, H);
    if (q < 0.35) {
      const w = W * ease(q / 0.35);
      ctx.save(); ctx.shadowColor = "#9effc0"; ctx.shadowBlur = 14; ctx.fillStyle = "#e9fff0";
      ctx.fillRect(W / 2 - w / 2, H / 2 - 1, w, 2); ctx.restore();
      return;
    }
    const h = Math.max(2, H * ease((q - 0.35) / 0.65));
    ctx.save();
    ctx.beginPath(); ctx.rect(0, H / 2 - h / 2, W, h); ctx.clip();
    blit(ctx, f.in);
    ctx.fillStyle = `rgba(200,255,220,${0.55 * (1 - ease((q - 0.35) / 0.65))})`;
    ctx.fillRect(0, 0, W, H);
    ctx.restore();
  }
  // Scope -> Arm: the CRT switches off (picture collapses to a line, then a dot) and
  // the arm opens out of the dot.
  function crtOff(ctx, p, f) {
    if (p < 0.34) {
      const q = ease(p / 0.34), sy = Math.max(0.006, 1 - q);
      ctx.fillStyle = dark; ctx.fillRect(0, 0, W, H);
      ctx.save(); ctx.setTransform(1, 0, 0, sy, 0, (canvas.height * (1 - sy)) / 2);
      ctx.drawImage(f.out, 0, 0); ctx.restore();
      ctx.fillStyle = `rgba(220,255,232,${0.8 * q})`;
      ctx.fillRect(0, H / 2 - (H * sy) / 2, W, H * sy);
      return;
    }
    if (p < 0.5) {
      const q = ease((p - 0.34) / 0.16), w = Math.max(3, W * (1 - q));
      ctx.fillStyle = dark; ctx.fillRect(0, 0, W, H);
      ctx.save(); ctx.shadowColor = "#9effc0"; ctx.shadowBlur = 14; ctx.fillStyle = "#e9fff0";
      ctx.fillRect(W / 2 - w / 2, H / 2 - 1, w, 2); ctx.restore();
      return;
    }
    const q = ease((p - 0.5) / 0.5), r = q * Math.hypot(W, H) / 2 * 1.02;
    ctx.save();
    ctx.beginPath(); ctx.rect(0, 0, W, H); ctx.arc(W / 2, H / 2, r, 0, TAU, true);
    ctx.fillStyle = dark; ctx.fill("evenodd");
    ctx.restore();
    ctx.save();
    ctx.beginPath(); ctx.arc(W / 2, H / 2, r, 0, TAU); ctx.clip();
    blit(ctx, f.in);
    ctx.restore();
    ctx.strokeStyle = `rgba(158,255,192,${0.7 * (1 - q)})`; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(W / 2, H / 2, Math.max(1, r), 0, TAU); ctx.stroke();
  }
  function transition(ctx, i, p) {
    if (i === 0) return morph(ctx, p);
    const f = frames(i);
    if (i === 1) return pixels(ctx, p, f);
    if (i === 2) return crtOn(ctx, p, f);
    return crtOff(ctx, p, f);
  }

  // ---------- loop: scene 0, transition 0, scene 1, transition 1, ... ----------
  const SCENES = [sceneArm, sceneMoveIt, sceneConsole, sceneScope];
  const SEG = (k) => (k % 2 ? TR : SCENE);
  let seg = 0, start = performance.now(), visible = true, raf = 0, last = 0, W = 0, H = 0;
  function resize() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    W = canvas.clientWidth; H = canvas.clientHeight;
    canvas.width = Math.round(W * dpr); canvas.height = Math.round(H * dpr);
    canvas.getContext("2d").setTransform(dpr, 0, 0, dpr, 0, 0);
    trail = null; cache = null;
    for (const k of Object.keys(fits)) delete fits[k];
  }
  function draw(now) {
    const ctx = canvas.getContext("2d");
    let t = (now - start) / 1000;
    while (t >= SEG(seg)) { t -= SEG(seg); start += SEG(seg) * 1000; seg = (seg + 1) % 8; }
    const i = seg >> 1;
    ctx.clearRect(0, 0, W, H);
    let active = i, progress = t / SCENE;
    if (seg % 2) {
      const p = t / TR;
      transition(ctx, i, p);
      active = p < 0.5 ? i : (i + 1) % 4;
      progress = p < 0.5 ? 1 : 0;
    } else {
      SCENES[i](ctx, W, H, t);
    }
    tabs.forEach((tab, k) => {
      tab.classList.toggle("on", k === active);
      tab.style.setProperty("--p", k === active ? progress.toFixed(3) : "0");
    });
  }
  function frame(now) {
    raf = 0;
    if (!visible || document.hidden) return;
    if (now - last >= 1000 / FPS - 2) { last = now; draw(now); }
    raf = requestAnimationFrame(frame);
  }
  const run = () => { if (!raf) raf = requestAnimationFrame(frame); };
  tabs.forEach((tab, i) => tab.addEventListener("click", () => { seg = 2 * i; start = performance.now(); run(); }));
  // For screenshots and tests: seek(scene, t) or seek(scene, p, true) for the
  // transition after that scene; draws one frame and stops the loop.
  window.remibotHero = {
    seek(i, t, between) {
      visible = false; seg = 2 * i + (between ? 1 : 0);
      const now = performance.now();
      start = now - t * (between ? TR : 1) * 1000; draw(now);
    },
  };
  fetch(fig.dataset.model).then((r) => r.json()).then((data) => {
    loadModel(data);
    fig.classList.add("animated");
    resize();
    window.addEventListener("resize", resize);
    new IntersectionObserver((entries) => {
      visible = entries.some((e) => e.isIntersecting);
      if (visible) run();
    }).observe(fig);
    document.addEventListener("visibilitychange", run);
    run();
  }).catch(() => { /* keep the still */ });
})();
