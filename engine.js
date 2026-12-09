// FDM topology mutation engine (browser + Node).
// One source for the Three.js explorer (web/index.html) and the batch experiments
// (experiments/*.mjs). Ported from grasshopper/05_evolve_loop.py and extended with:
//   - fitness "buckets" (Scenario B): stock in length buckets, cut-down allowed,
//     slightly-short pieces allowed up to joint_max (a custom joint fills the gap)
//   - selection "anneal" / "greedy": one chain, simulated-annealing acceptance
//   - node uids so parent/child differences can be drawn
//   - collapse drops parallel members instead of summing q (keeps q fixed in B)
(function (root) {
  "use strict";

  // ---------------------------------------------------------------- config
  const DEFAULTS = {
    fitness: "buckets",          // "buckets" (Scenario B) | "range" ((max-min)/mean, old)
    buckets: [1.5, 2.0, 2.5],    // stock lengths
    joint_max: 0,                // a piece may be this much shorter than the member (joint fills it);
                                 //   0 since v5: rigid joints need steel, so they must not make up length
    joint_weight: 1.0,           // cost per metre of joint gap, relative to 1 per metre of cut waste
    over_base: null,             // fixed cost of an over-long member; null = the longest bucket
                                 //   (as bad as wasting a whole piece, so "too long" is never cheap)
    over_weight: 10.0,           // + cost per metre a member is longer than any piece + joint_max
    k: 1.0, eps_frac: 0.05,
    long_ops: ["split", "rewire", "add"],
    short_ops: ["collapse", "delete"],
    mid_ops: ["split", "rewire", "add", "collapse", "delete"],
    skip_mid: false,             // experiment: never pick in-range members (falls back when all are in range)
    rewire_k: 3,
    neighbour: "3d",             // how rewire / add choose the new end C:
                                 //   "3d":    one of the rewire_k nodes nearest in the solved net, nearer than
                                 //            the member (reads the FDM result)
                                 //   "graph": a graph neighbour of the other end B, not yet joined to A
                                 //            (topology only: rewire pivots the member one hop, add closes
                                 //            the triangle A-B-C)
    parallel: "drop",            // collapse: parallel members -> "drop" one (q stays) | "sum" q (old)
    min_members: null, max_members: "auto",   // "auto" = 2x the starting count, null = no cap
    require_connected: true, min_degree: 2, prune_supports: true,
    retune_q: false, retune_iters: 10, retune_step: 1.0, q_min_factor: 0.1, q_max_factor: 10,
    selection: "anneal",         // "plus" (mu+lambda) | "anneal" | "greedy"
    generations: 50, pop_size: 10, children_per_parent: 4,   // plus
    iterations: 2000,            // anneal / greedy: number of mutation attempts
    T0: null,                    // null = calibrate: a median worsening is accepted with p0
    p0: 0.2, T_end_ratio: 1e-3, calib_samples: 200,
    seed: 0,
    load_mode: "stock",          // gravity from member self-weight, recomputed every solve:
                                 // "stock": each member weighs rho*g*A_b*L, A_b = the square section of
                                 //          the bucket it is cut from; q (one value) set by rise_target
                                 // "sized": each member sized to its force, A = F/sigma = q*L/sigma,
                                 //          so W = rho*g*A*L = (rho*g/sigma)*q*L^2 = kappa*q*L^2
                                 // "self":  one cross-section for all, W = w*L
                                 // "nodal": fixed nodal loads from the starting net (old behaviour)
    rho: 420,                    // kg/m3, softwood C24 mean density (EN 338)
    sigma: 9.7,                  // MPa, C24 design compression strength: kmod 0.6 x 21 / gamma_M 1.3
    rise_target: 4.0,            // m; if set, sigma is replaced by the working stress that gives this
                                 //   rise on the starting net (kappa calibrated once, then fixed)
    kappa: null,                 // 1/m, = rho*g/sigma; filled in by prepare()
    // "stock" mode, softwood C24 (EN 338) and Eurocode 5 column buckling:
    sections: null,              // square side per bucket, mm; null = auto (below)
    section_min: 45,             // mm, shortest bucket: smallest practical section (joints, handling)
    section_exp: 0,              // auto: side ∝ B^exp. 0 = one section for every bucket (v5 default);
                                 //   0.75 = area ∝ B^1.5, equal buckling margin per bucket
    section_list: [45, 50, 63, 75, 95, 100, 125, 150],   // common square softwood sizes, mm; round up
    E005: 7400, fc0k: 21, kmod: 0.6, gammaM: 1.3, gammaG: 1.35,
    q_scale: 1,                  // filled in by prepare(): q of every member is multiplied by this
    w: 0.15,                     // "self" mode: weight per metre (same force units as q)
    self_iters: 60, self_tol: 1e-7,
    // v9 design rules (all off = v8 behaviour):
    joint_cost: 0,               // m of timber charged per free node (steel joint) in the fitness:
                                 //   fitness = (sum offcut + joint_cost * free nodes) / sum L
    no_crossings: false,         // reject a child whose members cross in plan (x, y)
    min_angle: 0,                // deg; reject a child with two members meeting at a node at less than this
    min_length: 0, max_length: 0, // m; length range (0 = off). A member outside it costs extra in the
    length_weight: 10,           //   fitness, length_weight x the distance outside, and is sent to the
                                 //   short (collapse / delete) or long (split / rewire / add) operators
    planar_topology: false,      // reject a child whose topology diagram (node layout xyz, before FDM, in x-y)
                                 //   has members crossing, overlapping, running through a node, or two
                                 //   nodes on one spot (no more such overlaps than its parent)
    max_chain: 0,                // reject a child with an unbraced chain (members joined end to end through
                                 //   free nodes with only 2 members) longer than this many segments; 0 = off
  };

  // Fixed rules (v25): the explorer sends these on every run and has no control for them.
  // experiments/check_defaults.cjs checks that they hold in every state a run produces.
  const FIXED = {
    neighbour: "graph",          // rewire / add choose C from the topology (no FDM result read)
    planar_topology: true,       // the 2D topology diagram (before FDM) stays free of crossings / overlaps
    no_crossings: true,          // and the solved net has no members crossing in plan (guard)
    max_chain: 1,                // every free node braced: 3+ members, no 2-member joints
    min_degree: 2,               // no dangling members (never binds once max_chain is 1)
    joint_cost: 0,               // fitness = (offcut + length-range cost) / total length
  };
  // Suggested score exponent k per selection mode (experiments/k_compare.cjs under the v25 rules).
  const SUGGESTED_K = { anneal: 1, greedy: 0, plus: 0 };   // 3 seeds x 4000: provisional

  // ---------------------------------------------------------------- rng
  function makeRng(seed) {
    let a = (seed >>> 0) ^ 0x9e3779b9, b = 0x243f6a88, c = 0xb7e15162, d = (seed * 2654435761) >>> 0;
    function next() {                                        // sfc32
      a >>>= 0; b >>>= 0; c >>>= 0; d >>>= 0;
      let t = (a + b) | 0; a = b ^ (b >>> 9); b = (c + (c << 3)) | 0;
      c = (c << 21) | (c >>> 11); d = (d + 1) | 0; t = (t + d) | 0; c = (c + t) | 0;
      return (t >>> 0) / 4294967296;
    }
    for (let i = 0; i < 12; i++) next();
    return {
      random: next,
      int: (n) => Math.floor(next() * n),
      choice: (arr) => arr[Math.floor(next() * arr.length)],
      weighted: (p) => { let r = next(), s = 0; for (let i = 0; i < p.length; i++) { s += p[i]; if (r < s) return i; } return p.length - 1; },
    };
  }

  // ---------------------------------------------------------------- topology
  // { xyz:[[x,y,z]], uid:[int], loads:[[px,py,pz]], edges:[[a,b]], q:[], fixed:[int] }
  function copyTopo(t) {
    return { xyz: t.xyz.map(p => p.slice()), uid: t.uid.slice(), loads: t.loads.map(p => p.slice()),
             edges: t.edges.map(e => e.slice()), q: t.q.slice(), fixed: t.fixed.slice() };
  }
  function freeNodes(t) { const f = new Set(t.fixed); const out = []; for (let i = 0; i < t.xyz.length; i++) if (!f.has(i)) out.push(i); return out; }
  function degrees(t) { const d = new Array(t.xyz.length).fill(0); for (const [a, b] of t.edges) { d[a]++; d[b]++; } return d; }

  // ---------------------------------------------------------------- 1. FDM
  // Dn x_free = P - Df x_fixed, Dn = Cn^T Q Cn: assembled member by member, solved by Cholesky.
  function fdmSolve(t) {
    const n = t.xyz.length, free = freeNodes(t), nf = free.length;
    if (nf === 0 || t.fixed.length === 0 || t.edges.length === 0) return null;
    const fi = new Int32Array(n).fill(-1); free.forEach((j, i) => { fi[j] = i; });
    const D = new Float64Array(nf * nf), R = new Float64Array(nf * 3);
    for (let i = 0; i < nf; i++) { const L = t.loads[free[i]]; R[i * 3] = L[0]; R[i * 3 + 1] = L[1]; R[i * 3 + 2] = L[2]; }
    for (let e = 0; e < t.edges.length; e++) {
      const [a, b] = t.edges[e], q = t.q[e], ia = fi[a], ib = fi[b];
      if (ia >= 0) D[ia * nf + ia] += q;
      if (ib >= 0) D[ib * nf + ib] += q;
      if (ia >= 0 && ib >= 0) { D[ia * nf + ib] -= q; D[ib * nf + ia] -= q; }
      else if (ia >= 0) for (let c = 0; c < 3; c++) R[ia * 3 + c] += q * t.xyz[b][c];
      else if (ib >= 0) for (let c = 0; c < 3; c++) R[ib * 3 + c] += q * t.xyz[a][c];
    }
    let dmax = 0; for (let i = 0; i < nf; i++) dmax = Math.max(dmax, D[i * nf + i]);
    for (let j = 0; j < nf; j++) {                          // in-place Cholesky, lower triangle
      let s = D[j * nf + j];
      for (let k = 0; k < j; k++) s -= D[j * nf + k] * D[j * nf + k];
      if (!(s > 1e-10 * dmax)) return null;                 // singular: a free node not tied to a support
      const d = Math.sqrt(s); D[j * nf + j] = d;
      for (let i = j + 1; i < nf; i++) {
        let v = D[i * nf + j];
        for (let k = 0; k < j; k++) v -= D[i * nf + k] * D[j * nf + k];
        D[i * nf + j] = v / d;
      }
    }
    for (let c = 0; c < 3; c++) {
      const y = new Float64Array(nf);
      for (let i = 0; i < nf; i++) { let v = R[i * 3 + c]; for (let k = 0; k < i; k++) v -= D[i * nf + k] * y[k]; y[i] = v / D[i * nf + i]; }
      for (let i = nf - 1; i >= 0; i--) { let v = y[i]; for (let k = i + 1; k < nf; k++) v -= D[k * nf + i] * R[k * 3 + c]; R[i * 3 + c] = v / D[i * nf + i]; }
    }
    const pos = t.xyz.map(p => p.slice());
    for (let i = 0; i < nf; i++) for (let c = 0; c < 3; c++) {
      const v = R[i * 3 + c]; if (!isFinite(v)) return null; pos[free[i]][c] = v;
    }
    return pos;
  }
  function memberLengths(pos, edges) {
    return edges.map(([a, b]) => Math.hypot(pos[b][0] - pos[a][0], pos[b][1] - pos[a][1], pos[b][2] - pos[a][2]));
  }

  // ---------------------------------------------------------------- fitness
  // One member against the stock. Cut a longer piece down (waste = B - L), or use a piece
  // up to joint_max shorter (gap = L - B, filled by a joint). The cheapest option wins.
  function stockFor(L, cfg) {
    const B = cfg.buckets; let best = null;
    for (let k = 0; k < B.length; k++) {
      let o = null;
      if (B[k] >= L) o = { b: k, kind: "cut", cut: B[k] - L, gap: 0, cost: B[k] - L };
      else if (L - B[k] <= cfg.joint_max + 1e-12) o = { b: k, kind: "joint", cut: 0, gap: L - B[k], cost: cfg.joint_weight * (L - B[k]) };
      if (o && (!best || o.cost < best.cost - 1e-12)) best = o;
    }
    if (best) return best;
    const top = B.length - 1, excess = L - B[top] - cfg.joint_max;
    if (L < B[top]) return null;                            // cannot happen: a longer piece always exists
    const base = cfg.over_base == null ? B[top] : cfg.over_base;
    return { b: top, kind: "over", cut: 0, gap: cfg.joint_max, over: excess,
             cost: base + cfg.over_weight * excess };
  }

  // Returns fitness plus per-member score (where to mutate) and direction (what to do).
  function scoreLengths(L, cfg) {
    const m = L.length, mean = L.reduce((s, x) => s + x, 0) / m;
    if (cfg.fitness === "range") {
      const mx = Math.max(...L), mn = Math.min(...L);
      return { fitness: (mx - mn) / mean, score: L.map(x => Math.abs(x - mean)),
               dir: L.map(x => (x >= mean ? "long" : "short")), mean };
    }
    const stock = L.map(x => stockFor(x, cfg)), B0 = cfg.buckets[0];
    const total = stock.reduce((s, o) => s + o.cost, 0), sumL = L.reduce((s, x) => s + x, 0);
    const lo = cfg.min_length > 0 ? cfg.min_length : 0, hi = cfg.max_length > 0 ? cfg.max_length : Infinity;
    let total2 = total;
    const score = stock.map((o, i) => {                    // length range: extra cost outside [lo, hi]
      const out = L[i] < lo ? lo - L[i] : L[i] > hi ? L[i] - hi : 0;
      o.range = out * (cfg.length_weight || 0); total2 += o.range; return o.cost + o.range;
    });
    const dir = L.map((x, i) => (stock[i].kind === "over" || x > hi ? "long" : x < B0 || x < lo ? "short" : "mid"));
    // v52: the same ratio with over-long members left out of both sums: only the members that can
    // be cut from a stock piece, sum offcut / sum L. Shown next to the fitness; not used for selection.
    let cutIn = 0, lenIn = 0, nOver = 0, lenOver = 0;
    stock.forEach((o, i) => { if (o.kind === "over") { nOver++; lenOver += L[i]; } else { cutIn += o.cost; lenIn += L[i]; } });
    return { fitness: total2 / sumL, offcut: total / sumL, rangeCost: (total2 - total) / sumL, score, dir, stock, mean, sumL,
             fitNoOver: lenIn > 0 ? cutIn / lenIn : 0, nOver, lenOver };
  }

  // Cut list for a design: pieces per bucket, waste, joints, over-long members.
  function cutList(ev, cfg) {
    if (!ev.stock) return null;
    const rows = cfg.buckets.map((B, k) => ({ B, n: 0, stock: 0, used: 0, cut: 0, joints: 0, gap: 0 }));
    let over = 0, maxGap = 0;
    ev.stock.forEach((o, i) => {
      const r = rows[o.b]; r.n++; r.stock += r.B; r.used += Math.min(r.B, ev.lengths[i]); r.cut += o.cut;
      if (o.kind !== "cut") { r.joints++; r.gap += Math.min(o.gap, cfg.joint_max); maxGap = Math.max(maxGap, o.gap); }
      if (o.kind === "over") over++;
    });
    const stock = rows.reduce((s, r) => s + r.stock, 0), cut = rows.reduce((s, r) => s + r.cut, 0);
    return { rows, stock, cut, wastePct: stock ? 100 * cut / stock : 0, joints: rows.reduce((s, r) => s + r.joints, 0), maxGap, over };
  }

  // Self-weight: each member's weight w*L is split half to each end node (supports take theirs
  // directly). Loads depend on lengths and lengths on loads, so solve, update loads, solve again
  // until the loads stop changing. The converged loads are stored on the topology, so a child
  // starts from its parent's loads and needs only a few rounds.
  function memberWeight(t, L, e, cfg) {
    if (cfg.load_mode === "stock") return cfg.rho * G * sectionArea(cfg, stockFor(L[e], cfg).b) * L[e];
    return cfg.load_mode === "sized" ? cfg.kappa * t.q[e] * L[e] * L[e] : cfg.w * L[e];
  }
  function sectionArea(cfg, b) { const a = cfg.sections[b] / 1000; return a * a; }   // m2
  // Eurocode 5 (6.3.2) axial buckling resistance of a pin-ended square timber strut, N.
  function bucklingCapacity(a_mm, L, cfg) {
    const A = a_mm * a_mm, i = a_mm / Math.sqrt(12), lam = (L * 1000) / i;
    const lrel = lam / Math.PI * Math.sqrt(cfg.fc0k / cfg.E005);
    const k = 0.5 * (1 + 0.2 * (lrel - 0.3) + lrel * lrel);
    const kc = lrel <= 0.3 ? 1 : 1 / (k + Math.sqrt(k * k - lrel * lrel));
    return kc * cfg.kmod * cfg.fc0k / cfg.gammaM * A;
  }
  // Utilisation of every member: design force gammaG*q*L over its buckling capacity.
  function utilisation(t, ev, cfg) {
    return ev.lengths.map((L, e) => cfg.gammaG * t.q[e] * L / bucklingCapacity(cfg.sections[ev.stock[e].b], L, cfg));
  }
  function selfWeightLoads(t, L, cfg) {
    const fx = new Set(t.fixed), P = t.xyz.map(() => [0, 0, 0]);
    t.edges.forEach(([a, b], e) => { const W = memberWeight(t, L, e, cfg); P[a][2] -= 0.5 * W; P[b][2] -= 0.5 * W; });
    for (const j of fx) P[j][2] = 0;
    return P;
  }
  function evaluate(t, cfg) {
    let pos = fdmSolve(t); if (!pos) return null;
    let lengths = memberLengths(pos, t.edges), rounds = 0;
    if (cfg.load_mode !== "nodal") {
      for (;;) {
        const P = selfWeightLoads(t, lengths, cfg);
        let diff = 0, mag = 1e-12;
        P.forEach((p, j) => { diff = Math.max(diff, Math.abs(p[2] - t.loads[j][2])); mag = Math.max(mag, Math.abs(p[2])); });
        t.loads = P;
        if (diff <= cfg.self_tol * Math.max(1, mag)) break;
        if (++rounds > cfg.self_iters) {                          // did not settle; in stock mode a
          if (cfg.load_mode === "stock" && diff <= 1e-3 * mag) break;   // member can flip bucket
          return null;                                            // between rounds: accept 0.1 %
        }
        pos = fdmSolve(t); if (!pos) return null;
        lengths = memberLengths(pos, t.edges);
      }
    }
    const ev = Object.assign({ positions: pos, lengths, rounds }, scoreLengths(lengths, cfg));
    ev.joints = freeNodes(t).length;
    if (ev.sumL != null) {
      // ev.offcut: sum offcut / sum L (the v8 fitness); fitness adds the length-range and joint costs
      if (cfg.joint_cost > 0) ev.fitness += cfg.joint_cost * ev.joints / ev.sumL;
    }
    if (cfg.no_crossings || cfg.min_angle > 0 || cfg.max_chain > 0) ev.geom = geometryIssues(t, pos, cfg);
    if (cfg.load_mode === "stock" && ev.stock) { ev.util = utilisation(t, ev, cfg); ev.utilMax = Math.max(...ev.util); }
    return ev;
  }
  // Same loop as evaluate(), but every round is kept, for the explorer's "loads settle" panel.
  // Entry r: the loads used in solve r, the positions it gave, the largest load change from the
  // previous round (N) and the largest node movement (m). The last entry is the settled state.
  function settleTrace(t0, cfg) {
    const t = copyTopo(t0), fx = new Set(t.fixed), out = [];
    let pos = fdmSolve(t); if (!pos) return out;
    const total = (P) => P.reduce((a, p, j) => a + (fx.has(j) ? 0 : p[2]), 0);
    out.push({ pos, Pz: t.loads.map(p => p[2]), total: total(t.loads), rise: rise(pos), dP: null, moved: null });
    if (cfg.load_mode === "nodal") return out;
    for (let r = 0; r < cfg.self_iters + 1; r++) {
      const L = memberLengths(pos, t.edges), P = selfWeightLoads(t, L, cfg);
      let dP = 0, mag = 1e-12;
      P.forEach((p, j) => { dP = Math.max(dP, Math.abs(p[2] - t.loads[j][2])); mag = Math.max(mag, Math.abs(p[2])); });
      if (dP <= cfg.self_tol * Math.max(1, mag)) { out[out.length - 1].settled = true; break; }
      t.loads = P; const np = fdmSolve(t); if (!np) break;
      const moved = Math.max(...np.map((p, j) => Math.hypot(p[0] - pos[j][0], p[1] - pos[j][1], p[2] - pos[j][2])));
      pos = np; out.push({ pos, Pz: P.map(p => p[2]), total: total(P), rise: rise(pos), dP, moved });
    }
    return out;
  }
  function rise(pos) { const z = pos.map(p => p[2]); return Math.max(...z) - Math.min(...z); }

  // "sized" mode: kappa = rho*g/sigma (1/m). The shape depends on kappa only, not on q (scaling
  // every q scales every load by the same factor). With rise_target set, kappa is found by
  // bisection on the starting net and then kept fixed for the whole run (it is a material
  // property), and sigma_work = rho*g/kappa is reported: the stress the members actually work at.
  const G = 9.81;
  // "stock" mode: sections per bucket (auto: side ∝ B^0.75 from section_min, rounded up to a
  // standard size). Self-weight no longer scales with q, so q now sets the shape: it is scaled
  // by bisection until the starting net has rise_target, then kept fixed. If a bucket's worst
  // member (bucket length + joint allowance) fails buckling, that bucket goes up one size, repeat.
  function scaleQ(t, s) { const c = copyTopo(t); c.q = c.q.map(x => x * s); return c; }
  function prepare(topo0, cfg) {
    if (cfg.load_mode === "stock") {
      const B = cfg.buckets, up = (a) => cfg.section_list.find(x => x >= a - 1e-9) || a;
      if (!cfg.sections) { cfg.sections = B.map(b => up(cfg.section_min * Math.pow(b / B[0], cfg.section_exp))); cfg.sections_auto = true; }
      for (let pass = 0; pass < 20; pass++) {
        let s = 1;
        if (cfg.rise_target != null) {
          const at = (x) => { const ev = evaluate(scaleQ(topo0, x), cfg); return ev ? rise(ev.positions) : Infinity; };
          let lo = 1e-3, hi = 1e-3;
          while (at(hi) > cfg.rise_target && hi < 1e9) { lo = hi; hi *= 2; }
          for (let i = 0; i < 50; i++) { const m = Math.sqrt(lo * hi); if (at(m) > cfg.rise_target) lo = m; else hi = m; }
          s = hi;
        }
        cfg.q_scale = s;
        const qmax = Math.max(...topo0.q) * s;
        cfg.bucket_util = B.map((b, k) => cfg.gammaG * qmax * (b + cfg.joint_max) / bucklingCapacity(cfg.sections[k], b + cfg.joint_max, cfg));
        const bad = cfg.bucket_util.findIndex(u => u > 1);
        if (bad < 0 || !cfg.sections_auto) break;
        cfg.sections[bad] = cfg.section_list.find(x => x > cfg.sections[bad]) || cfg.sections[bad] * 1.25;
      }
      return scaleQ(topo0, cfg.q_scale);
    }
    if (cfg.load_mode !== "sized" || cfg.kappa != null) return topo0;
    const kAllow = cfg.rho * G / (cfg.sigma * 1e6);
    cfg.kappa_allow = kAllow;
    if (cfg.rise_target == null) { cfg.kappa = kAllow; }
    else {
      const at = (k) => { const ev = evaluate(copyTopo(topo0), Object.assign({}, cfg, { kappa: k })); return ev ? rise(ev.positions) : Infinity; };
      let lo = 0, hi = 1e-3;
      while (at(hi) < cfg.rise_target && hi < 1e3) { lo = hi; hi *= 2; }
      for (let i = 0; i < 40; i++) { const m = 0.5 * (lo + hi); if (at(m) < cfg.rise_target) lo = m; else hi = m; }
      cfg.kappa = lo;
    }
    cfg.sigma_work = cfg.rho * G / cfg.kappa / 1e6;    // MPa
    return topo0;
  }

  // ---------------------------------------------------------------- 2. target selection
  function memberProbabilities(score, k, eps_frac) {
    const s = score.map(x => Math.pow(x, k)), tot = s.reduce((a, b) => a + b, 0);
    if (tot === 0) return s.map(() => 1 / s.length);
    const eps = eps_frac * tot / s.length, p = s.map(x => x + eps), z = p.reduce((a, b) => a + b, 0);
    return p.map(x => x / z);
  }
  function selectTarget(ev, rng, cfg) {
    let P = memberProbabilities(ev.score, cfg.k, cfg.eps_frac);
    if (cfg.skip_mid && ev.dir.some(d => d !== "mid")) {          // experiment: never pick in-range members
      P = P.map((p, i) => (ev.dir[i] === "mid" ? 0 : p)); const z = P.reduce((a, b) => a + b, 0); P = P.map(p => p / z);
    }
    const i = rng.weighted(P);
    return { i, dir: ev.dir[i], P };
  }

  // ---------------------------------------------------------------- 3. mutation
  function cleanEdges(t, mode) {
    const map = new Map(), E = [], Q = [];
    t.edges.forEach(([a, b], e) => {
      if (a === b) return;
      const key = a < b ? a + "," + b : b + "," + a;
      if (map.has(key)) { if (mode === "sum") Q[map.get(key)] += t.q[e]; return; }
      map.set(key, E.length); E.push([a, b]); Q.push(t.q[e]);
    });
    t.edges = E; t.q = Q; return t;
  }
  function removeNodes(t, drop) {
    if (!drop.length) return t;
    const ds = new Set(drop), remap = new Int32Array(t.xyz.length).fill(-1); let k = 0;
    for (let j = 0; j < t.xyz.length; j++) if (!ds.has(j)) remap[j] = k++;
    const keep = (_, j) => !ds.has(j);
    return { xyz: t.xyz.filter(keep), uid: t.uid.filter(keep), loads: t.loads.filter(keep),
             edges: t.edges.map(([a, b]) => [remap[a], remap[b]]), q: t.q.slice(),
             fixed: t.fixed.filter(j => !ds.has(j)).map(j => remap[j]) };
  }
  function pruneIsolatedFree(t) { const d = degrees(t); return removeNodes(t, freeNodes(t).filter(j => d[j] === 0)); }
  function pruneUnusedNodes(t) { const d = degrees(t); return removeNodes(t, d.map((x, j) => (x === 0 ? j : -1)).filter(j => j >= 0)); }

  function neighboursOf(t, n) { const s = new Set(); for (const [x, y] of t.edges) { if (x === n) s.add(y); if (y === n) s.add(x); } return s; }
  const OPS = {
    split(t, ev, i, ctx) {                                  // A--B -> A--N--B, N at the midpoint
      // t.xyz of a free node is never used by the FDM solve (only supports' xyz are); it is the
      // node's place in the topology diagram before FDM, so N goes midway between A and B there.
      const [a, b] = t.edges[i], c = copyTopo(t), N = t.xyz.length, P = t.xyz;
      c.xyz.push([0, 1, 2].map(k => 0.5 * (P[a][k] + P[b][k]))); c.uid.push(ctx.nextUid++); c.loads.push([0, 0, 0]);
      c.edges[i] = [a, N]; c.edges.push([N, b]); c.q.push(t.q[i]);
      return c;
    },
    rewire(t, ev, i, ctx) {                                 // A--B -> A--C, C nearer than B
      let [a, b] = t.edges[i]; const [keep, moved] = ctx.rng.random() < 0.5 ? [a, b] : [b, a];
      const adj = new Set(); t.edges.forEach(([x, y]) => { if (x === keep) adj.add(y); if (y === keep) adj.add(x); });
      if (ctx.cfg.neighbour === "graph") {
        const cand = [...neighboursOf(t, moved)].filter(j => j !== keep && !adj.has(j));
        if (!cand.length) return null;
        const c = copyTopo(t); c.edges[i] = [keep, ctx.rng.choice(cand)];
        return pruneIsolatedFree(c);
      }
      const P = ev.positions, pk = P[keep];
      const d = P.map(p => Math.hypot(p[0] - pk[0], p[1] - pk[1], p[2] - pk[2]));
      const cand = d.map((x, j) => j).sort((u, v) => d[u] - d[v])
        .filter(j => j !== keep && j !== moved && !adj.has(j) && d[j] < ev.lengths[i]);
      if (!cand.length) return null;
      const c = copyTopo(t); c.edges[i] = [keep, ctx.rng.choice(cand.slice(0, ctx.cfg.rewire_k))];
      return pruneIsolatedFree(c);
    },
    collapse(t, ev, i, ctx) {                               // merge B into A; a support is always kept
      const [a, b] = t.edges[i], fx = new Set(t.fixed);
      if (fx.has(a) && fx.has(b)) return null;
      const [keep, drop] = fx.has(a) ? [a, b] : fx.has(b) ? [b, a] : ctx.rng.random() < 0.5 ? [a, b] : [b, a];
      const c = copyTopo(t);
      for (let k = 0; k < 3; k++) c.loads[keep][k] += c.loads[drop][k];
      c.edges = c.edges.map(([x, y]) => [x === drop ? keep : x, y === drop ? keep : y]);
      cleanEdges(c, ctx.cfg.parallel);
      if (!c.edges.length) return null;
      return removeNodes(c, [drop]);
    },
    add(t, ev, i, ctx) {                                    // brace: end A of a long member gets a new
      const [a, b] = t.edges[i], fx = new Set(t.fixed);     // member to a nearby node C (shares its force)
      const e = ctx.rng.random() < 0.5 ? a : b;
      const adj = new Set([e]); t.edges.forEach(([x, y]) => { if (x === e) adj.add(y); if (y === e) adj.add(x); });
      if (ctx.cfg.neighbour === "graph") {
        const cand = [...neighboursOf(t, e === a ? b : a)].filter(j => !adj.has(j) && !(fx.has(e) && fx.has(j)));
        if (!cand.length) return null;
        const c = copyTopo(t); c.edges.push([e, ctx.rng.choice(cand)]); c.q.push(t.q[i]);
        return c;
      }
      const P = ev.positions, pe = P[e];
      const d = P.map(p => Math.hypot(p[0] - pe[0], p[1] - pe[1], p[2] - pe[2]));
      const cand = d.map((x, j) => j).sort((u, v) => d[u] - d[v])
        .filter(j => !adj.has(j) && !(fx.has(e) && fx.has(j)) && d[j] < ev.lengths[i]);
      if (!cand.length) return null;
      const c = copyTopo(t); c.edges.push([e, ctx.rng.choice(cand.slice(0, ctx.cfg.rewire_k))]); c.q.push(t.q[i]);
      return c;
    },
    move_support(t, ev, i, ctx) {                          // slide a support one site along the boundary
      const [a, b] = t.edges[i], fx = new Set(t.fixed), ends = [a, b].filter(j => fx.has(j));
      const S = ctx.sites; if (!ends.length || !S || S.length < 3) return null;
      const s = ends.length === 2 ? ctx.rng.choice(ends) : ends[0], k = siteOf(S, t.xyz[s]);
      if (k < 0) return null;
      const n = S.length, taken = new Set(t.fixed.map(j => siteOf(S, t.xyz[j])));
      for (const d of ctx.rng.random() < 0.5 ? [1, -1] : [-1, 1]) {
        const k2 = (k + d + n) % n;
        if (taken.has(k2)) continue;
        const c = copyTopo(t), at = !ctx.cfg.planar_topology ? -1 : t.xyz.findIndex((p, j) => j !== s && siteOf([S[k2]], p) === 0);
        if (at >= 0) { c.fixed = c.fixed.map(j => (j === s ? at : j)); c.loads[at] = [0, 0, 0]; }  // hand over:
        else c.xyz[s] = S[k2].slice();                     // the node there becomes the support, s goes free
        return c;
      }
      return null;                                          // both neighbouring sites hold a support
    },
    delete(t, ev, i) {
      if (t.edges.length <= 1) return null;
      const c = copyTopo(t); c.edges.splice(i, 1); c.q.splice(i, 1);
      return pruneIsolatedFree(c);
    },
  };
  // Support sites for move_support: the nodes of the starting net on the boundary of its plan
  // (convex hull in x-y, points along hull edges included), in order around the net. A support
  // can only stand on one of these; the support count never changes.
  function boundarySites(t) {
    const P = t.xyz, idx = P.map((_, j) => j).sort((u, v) => P[u][0] - P[v][0] || P[u][1] - P[v][1]);
    const cr = (o, a, b) => (P[a][0] - P[o][0]) * (P[b][1] - P[o][1]) - (P[a][1] - P[o][1]) * (P[b][0] - P[o][0]);
    const half = (list) => { const h = []; for (const j of list) { while (h.length >= 2 && cr(h[h.length - 2], h[h.length - 1], j) <= 0) h.pop(); h.push(j); } h.pop(); return h; };
    const hull = half(idx).concat(half(idx.slice().reverse()));
    if (hull.length < 3) return [];
    const span = Math.max(...P.map(p => Math.hypot(p[0] - P[hull[0]][0], p[1] - P[hull[0]][1]))), tol = 1e-6 * span;
    const onEdge = (j) => hull.some((h, m) => {
      const A = P[h], B = P[hull[(m + 1) % hull.length]], dx = B[0] - A[0], dy = B[1] - A[1], L2 = dx * dx + dy * dy;
      const u = Math.max(0, Math.min(1, ((P[j][0] - A[0]) * dx + (P[j][1] - A[1]) * dy) / L2));
      return Math.hypot(P[j][0] - A[0] - u * dx, P[j][1] - A[1] - u * dy) <= tol;
    });
    const on = P.map((_, j) => j).filter(onEdge);
    const cx = on.reduce((s, j) => s + P[j][0], 0) / on.length, cy = on.reduce((s, j) => s + P[j][1], 0) / on.length;
    on.sort((u, v) => Math.atan2(P[u][1] - cy, P[u][0] - cx) - Math.atan2(P[v][1] - cy, P[v][0] - cx));
    return on.map(j => P[j].slice());
  }
  function siteOf(S, p) {
    let best = -1, bd = Infinity;
    S.forEach((q, k) => { const d = Math.hypot(q[0] - p[0], q[1] - p[1], q[2] - p[2]); if (d < bd) { bd = d; best = k; } });
    return bd <= 1e-6 * (1 + Math.hypot(...p)) ? best : -1;
  }
  // move_support is only offered when the picked member ends at a support (else the list is unchanged,
  // so with it switched off every run is identical to before).
  function usableOps(ops, t, i) {
    if (!ops.includes("move_support")) return ops;
    const fx = new Set(t.fixed), [a, b] = t.edges[i];
    if (fx.has(a) || fx.has(b)) return ops;
    const o = ops.filter(x => x !== "move_support"); return o.length ? o : ops;
  }
  function opsFor(dir, cfg) { return dir === "long" ? cfg.long_ops : dir === "short" ? cfg.short_ops : cfg.mid_ops; }

  // ---------------------------------------------------------------- 4. check
  function components(t) {
    const p = t.xyz.map((_, j) => j);
    const find = x => { while (p[x] !== x) { p[x] = p[p[x]]; x = p[x]; } return x; };
    for (const [a, b] of t.edges) p[find(a)] = find(b);
    return find;
  }
  function validityReason(t, cfg) {
    if (!t || !t.edges.length) return "no members";
    const free = freeNodes(t);
    if (!t.fixed.length || !free.length) return "needs a support and a free node";
    if (cfg.min_members != null && t.edges.length < cfg.min_members) return "fewer than min_members";
    if (cfg.max_members != null && t.edges.length > cfg.max_members) return "more than max_members";
    const keys = new Set();
    for (const [a, b] of t.edges) { if (a === b) return "self-loop"; keys.add(a < b ? a + "," + b : b + "," + a); }
    if (keys.size !== t.edges.length) return "duplicate members";
    if (t.q.some(x => !(x > 0))) return "q must be > 0";
    const find = components(t), sup = new Set(t.fixed.map(find));
    if (free.some(j => !sup.has(find(j)))) return "free node not connected to a support";
    if (cfg.require_connected) { const s = new Set(); for (const [a] of t.edges) s.add(find(a)); if (s.size !== 1) return "more than one network"; }
    if (cfg.min_degree) { const d = degrees(t); if (free.some(j => d[j] < cfg.min_degree)) return "free node with < min_degree members"; }
    return null;
  }

  // Geometry rules (v9), checked on the solved positions:
  //   crossings: pairs of members with no shared node whose plan projections (x, y) intersect
  //   sharp: pairs of members at one node meeting at less than min_angle (3D angle)
  function segCross(p, q, r, s) {
    const o = (a, b, c) => (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    const e = 1e-9, d1 = o(r, s, p), d2 = o(r, s, q), d3 = o(p, q, r), d4 = o(p, q, s);
    return ((d1 > e && d2 < -e) || (d1 < -e && d2 > e)) && ((d3 > e && d4 < -e) || (d3 < -e && d4 > e));
  }
  function geometryIssues(t, pos, cfg) {
    const E = t.edges, out = { crossings: [], sharp: [], chains: [] };
    if (cfg.no_crossings) {
      for (let i = 0; i < E.length; i++) for (let j = i + 1; j < E.length; j++) {
        const [a, b] = E[i], [c, d] = E[j];
        if (a === c || a === d || b === c || b === d) continue;
        if (segCross(pos[a], pos[b], pos[c], pos[d])) out.crossings.push([i, j]);
      }
    }
    if (cfg.min_angle > 0) {
      const cosMax = Math.cos(cfg.min_angle * Math.PI / 180), at = t.xyz.map(() => []);
      E.forEach(([a, b], e) => { at[a].push([e, b]); at[b].push([e, a]); });
      at.forEach((list, n) => {
        const u = list.map(([e, o]) => { const v = [0, 1, 2].map(k => pos[o][k] - pos[n][k]), l = Math.hypot(...v) || 1; return v.map(x => x / l); });
        for (let i = 0; i < u.length; i++) for (let j = i + 1; j < u.length; j++)
          if (u[i][0] * u[j][0] + u[i][1] * u[j][1] + u[i][2] * u[j][2] > cosMax) out.sharp.push([list[i][0], list[j][0], n]);
      });
    }
    if (cfg.max_chain > 0) out.chains = chainsOf(t).filter(c => c.length > cfg.max_chain);
    out.nCross = out.crossings.length; out.nSharp = out.sharp.length;
    out.nChain = out.chains.reduce((s, c) => s + c.length - cfg.max_chain, 0);   // segments over the limit
    out.count = out.nCross + out.nSharp + out.nChain;
    return out;
  }
  // Unbraced chains: maximal runs of members joined through free nodes that have exactly 2 members.
  // Returns each chain as a list of member indices (a member between two braced nodes is a chain of 1).
  function chainsOf(t) {
    const fx = new Set(t.fixed), at = t.xyz.map(() => []);
    t.edges.forEach(([a, b], e) => { at[a].push(e); at[b].push(e); });
    const mid = (n) => !fx.has(n) && at[n].length === 2, seen = new Set(), out = [];
    const walk = (e, from) => {                                // follow from node `from` along member e
      const run = []; let n = from;
      while (!seen.has(e)) {
        seen.add(e); run.push(e);
        const [a, b] = t.edges[e], o = a === n ? b : a;
        if (!mid(o)) break;
        e = at[o][0] === e ? at[o][1] : at[o][0]; n = o;
      }
      return run;
    };
    t.edges.forEach(([a, b], e) => {
      if (seen.has(e) || mid(a) && mid(b)) return;            // start chains at a braced end
      out.push(walk(e, mid(a) ? b : a));
    });
    t.edges.forEach((_, e) => { if (!seen.has(e)) out.push(walk(e, t.edges[e][0])); });   // closed loops
    return out;
  }
  // Overlaps in the topology diagram (layout xyz in x-y, before FDM): crossing members, collinear
  // overlapping members, a member through a node that is not its end, two nodes on one spot.
  function layoutOverlaps(t) {
    const P = t.xyz, E = t.edges;
    let span = 0; for (const p of P) span = Math.max(span, Math.abs(p[0]), Math.abs(p[1]));
    const tol = 1e-6 * (1 + span);
    const cr = (a, b, c) => (P[b][0] - P[a][0]) * (P[c][1] - P[a][1]) - (P[b][1] - P[a][1]) * (P[c][0] - P[a][0]);
    const onSeg = (j, a, b) => {                            // node j strictly inside segment a-b
      const dx = P[b][0] - P[a][0], dy = P[b][1] - P[a][1], L2 = dx * dx + dy * dy; if (L2 < tol * tol) return false;
      const u = ((P[j][0] - P[a][0]) * dx + (P[j][1] - P[a][1]) * dy) / L2;
      return u > 1e-9 && u < 1 - 1e-9 && Math.abs(cr(a, b, j)) / Math.sqrt(L2) <= tol;
    };
    let n = 0;
    for (let i = 0; i < P.length; i++) for (let j = i + 1; j < P.length; j++)
      if (Math.hypot(P[i][0] - P[j][0], P[i][1] - P[j][1]) <= tol) n++;
    E.forEach(([a, b]) => { for (let j = 0; j < P.length; j++) if (j !== a && j !== b && onSeg(j, a, b)) n++; });
    for (let i = 0; i < E.length; i++) for (let k = i + 1; k < E.length; k++) {
      const [a, b] = E[i], [c, d] = E[k];
      if (a === c || a === d || b === c || b === d) {        // sharing a node: overlap if they run the same way
        const o = a === c || a === d ? a : b, x = o === a ? b : a, y = c === o ? d : c;
        if (onSeg(y, o, x) || onSeg(x, o, y)) n++;
        continue;
      }
      if (segCross(P[a], P[b], P[c], P[d])) n++;
    }
    return n;
  }
  function layoutReason(c, parent, cfg) {
    if (!cfg.planar_topology) return null;
    const n = layoutOverlaps(c); if (!n) return null;
    const np = parent._overlaps != null ? parent._overlaps : (parent._overlaps = layoutOverlaps(parent));
    return n > np ? "members overlap in the topology diagram" : null;
  }
  // A child may not have more geometry problems than its parent (with a clean start: none at all).
  function geometryReason(ev, parentEv) {
    const g = ev.geom, p = parentEv && parentEv.geom;           // each kind separately: no trading
    if (!g || !g.count) return null;
    if (g.nCross > (p ? p.nCross : 0)) return "members cross in plan";
    if (g.nSharp > (p ? p.nSharp : 0)) return "members meet at less than the minimum angle";
    if (g.nChain > (p ? p.nChain : 0)) return "unbraced chain too long";
    return null;
  }

  // q re-tuning (Scenario A tool; off for Scenario B): qi <- qi (Li/mean)^step, keep best round.
  function tuneQ(ind, cfg) {
    if (!cfg.retune_q || cfg.retune_iters <= 0) return ind;
    let best = ind, cur = ind; const [lo, hi] = cfg.q_bounds;
    for (let r = 0; r < cfg.retune_iters; r++) {
      const L = cur.ev.lengths, mean = cur.ev.mean, t = copyTopo(cur.topo);
      t.q = t.q.map((q, e) => Math.min(hi, Math.max(lo, q * Math.pow(L[e] / mean, cfg.retune_step))));
      const ev = evaluate(t, cfg); if (!ev) break;
      cur = { topo: t, ev }; if (ev.fitness < best.ev.fitness) best = cur;
    }
    return best;
  }

  // What one attempt changed, by node uid (so it can be drawn on any state, 2D or 3D):
  // pick = the picked member of the parent; fresh / removed = members in the child only / parent only;
  // newNodes = nodes in the child only; supportsOn / supportsOff = nodes that became / stopped being a
  // support; slid = supports that kept their uid but moved (move_support without a hand-over).
  function mutationDiff(p, c, i) {
    const key = (t, [a, b]) => { const u = t.uid[a], v = t.uid[b]; return u < v ? [u, v] : [v, u]; };
    const pick = key(p, p.edges[i]);
    const out = { pick, fresh: [], removed: [], newNodes: [], supportsOn: [], supportsOff: [], slid: [] };
    if (!c) return out;
    const m = (t) => new Map(t.edges.map((e) => { const k = key(t, e); return [k[0] + "-" + k[1], k]; }));
    const pm = m(p), cm = m(c);
    for (const [s, k] of cm) if (!pm.has(s)) out.fresh.push(k);
    for (const [s, k] of pm) if (!cm.has(s)) out.removed.push(k);
    const pu = new Set(p.uid); out.newNodes = c.uid.filter((u) => !pu.has(u));
    const pf = new Set(p.fixed.map((j) => p.uid[j])), cf = new Set(c.fixed.map((j) => c.uid[j]));
    out.supportsOn = [...cf].filter((u) => !pf.has(u)); out.supportsOff = [...pf].filter((u) => !cf.has(u));
    for (const j of c.fixed) { const k = p.uid.indexOf(c.uid[j]);
      if (k >= 0 && pf.has(c.uid[j]) && Math.hypot(p.xyz[k][0] - c.xyz[j][0], p.xyz[k][1] - c.xyz[j][1], p.xyz[k][2] - c.xyz[j][2]) > 1e-9) out.slid.push(c.uid[j]); }
    return out;
  }

  // ---------------------------------------------------------------- run
  // Every attempt is recorded so the explorer can replay it.
  function run(topo0, userCfg) {
    const cfg = Object.assign({}, DEFAULTS, userCfg || {});
    cfg.buckets = cfg.buckets.slice().sort((a, b) => a - b);
    if (cfg.max_members === "auto") cfg.max_members = 2 * topo0.edges.length;
    // a value between 0 and 1 is a fraction of the starting count (0.6 = 60 % of the start's members)
    const m0 = topo0.edges.length, frac = (v, r) => (v != null && v > 0 && v < 1 ? r(v * m0) : v);
    cfg.min_members = frac(cfg.min_members, Math.ceil); cfg.max_members = frac(cfg.max_members, Math.floor);
    if (cfg.sections) cfg.sections = cfg.sections.slice();
    topo0 = prepare(topo0, cfg);
    const rng = makeRng(cfg.seed);
    const ctx = { rng, cfg, nextUid: Math.max(...topo0.uid) + 1, sites: boundarySites(topo0) };
    const qm = topo0.q.reduce((a, b) => a + b, 0) / topo0.q.length;
    cfg.q_bounds = [cfg.q_min_factor * qm, cfg.q_max_factor * qm];

    const states = [], attempts = [], stats = {};
    const addState = (ind) => { ind.id = states.length; states.push(ind); return ind; };
    const bad = validityReason(topo0, cfg); const ev0 = bad ? null : evaluate(topo0, cfg);
    if (!ev0) throw new Error("Starting net not accepted: " + (bad || "FDM could not solve it"));
    const start = addState(tuneQ({ topo: topo0, ev: ev0 }, cfg));

    function attempt(parent) {
      const { i, dir, P } = selectTarget(parent.ev, rng, cfg);
      const ops = usableOps(opsFor(dir, cfg), parent.topo, i), op = ops[rng.int(ops.length)];
      const rec = { parent: parent.id, target: i, dir, op, P: Float32Array.from(P), status: "ok", child: null, fp: parent.ev.fitness };
      let c = OPS[op](parent.topo, parent.ev, i, ctx);
      if (!c) { rec.status = "failed"; rec.reason = op === "rewire" || op === "add" ? "no free node nearby to connect to" : "operator not applicable"; }
      else {
        if (cfg.prune_supports) c = pruneUnusedNodes(c);
        let why = validityReason(c, cfg) || layoutReason(c, parent.topo, cfg), ev = why ? null : evaluate(c, cfg);
        if (ev) { why = geometryReason(ev, parent.ev); if (why) ev = null; }
        // invalid: keep the proposed topology (not a state) so the explorer can draw what was tried
        if (!ev) { rec.status = "invalid"; rec.reason = why || (cfg.load_mode !== "nodal" ? "FDM singular, or self-weight did not settle" : "FDM singular"); rec.proposal = c; }
        else { const ind = addState(tuneQ({ topo: c, ev }, cfg)); rec.child = ind.id; rec.fc = ind.ev.fitness; rec.delta = rec.fc - rec.fp; }
      }
      const key = op + ":" + rec.status; stats[key] = (stats[key] || 0) + 1;
      return rec;
    }

    let best = start, T0 = null;
    const curve = [];                                       // per attempt: current / best fitness, members
    if (cfg.selection === "plus") {
      let pop = [start];
      for (let g = 1; g <= cfg.generations; g++) {
        const recs = [];
        for (const p of pop) for (let c = 0; c < cfg.children_per_parent; c++) { const r = attempt(p); r.gen = g; recs.push(r); }
        const pool = pop.concat(recs.filter(r => r.child != null).map(r => states[r.child]));
        pool.sort((a, b) => a.ev.fitness - b.ev.fitness);
        pop = pool.slice(0, cfg.pop_size); const alive = new Set(pop.map(s => s.id));
        if (pop[0].ev.fitness < best.ev.fitness) best = pop[0];
        for (const r of recs) {
          r.accepted = r.child != null && alive.has(r.child);
          r.cur = pop[0].ev.fitness; r.best = best.ev.fitness; r.members = pop[0].topo.edges.length; r.curId = pop[0].id;
          r.curNo = pop[0].ev.fitNoOver; r.bestNo = best.ev.fitNoOver;
          attempts.push(r); curve.push([r.cur, r.best, r.members, r.curNo, r.bestNo]);
        }
      }
    } else {
      const N = cfg.iterations;
      if (cfg.selection === "anneal") {
        T0 = cfg.T0;
        if (T0 == null) {                                   // calibrate on mutations of the start net
          const crng = makeRng(cfg.seed + 7919), cctx = { rng: crng, cfg, nextUid: 1e9 }, ups = [];
          for (let s = 0; s < cfg.calib_samples; s++) {
            const { i, dir } = selectTarget(start.ev, crng, cfg), ops = usableOps(opsFor(dir, cfg), start.topo, i);
            let c = OPS[ops[crng.int(ops.length)]](start.topo, start.ev, i, Object.assign(cctx, { sites: ctx.sites })); if (!c) continue;
            if (cfg.prune_supports) c = pruneUnusedNodes(c);
            if (validityReason(c, cfg) || layoutReason(c, start.topo, cfg)) continue; const ev = evaluate(c, cfg);
            if (ev && geometryReason(ev, start.ev)) continue;
            if (ev && ev.fitness > start.ev.fitness) ups.push(ev.fitness - start.ev.fitness);
          }
          ups.sort((a, b) => a - b);
          T0 = ups.length ? ups[ups.length >> 1] / Math.log(1 / cfg.p0) : 0.01 * start.ev.fitness;
        }
      }
      let cur = start;
      for (let it = 0; it < N; it++) {
        const T = cfg.selection === "anneal" ? T0 * Math.pow(cfg.T_end_ratio, it / Math.max(1, N - 1)) : 0;
        const r = attempt(cur); r.T = T; r.accepted = false;
        if (r.child != null) {
          r.pacc = r.delta <= 0 ? 1 : T > 0 ? Math.exp(-r.delta / T) : 0;
          if (r.delta <= 0 || (T > 0 && rng.random() < r.pacc)) { r.accepted = true; cur = states[r.child]; }
          if (cur.ev.fitness < best.ev.fitness) best = cur;
        }
        r.cur = cur.ev.fitness; r.best = best.ev.fitness; r.members = cur.topo.edges.length; r.curId = cur.id;
        r.curNo = cur.ev.fitNoOver; r.bestNo = best.ev.fitNoOver;
        attempts.push(r); curve.push([r.cur, r.best, r.members, r.curNo, r.bestNo]);
      }
    }
    return { cfg, states, attempts, stats, start, best, T0, curve };
  }

  // ---------------------------------------------------------------- nets
  function makeTopo(xyz, edges, fixed, loads, q0) {
    return { xyz, uid: xyz.map((_, j) => j), loads, edges, q: edges.map(() => q0 || 1), fixed };
  }
  function gridNet(n, size, supports, load, q0) {
    const idx = (i, j) => i * n + j, xyz = [], E = [];
    for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) xyz.push([i * size / (n - 1), j * size / (n - 1), 0]);
    for (let i = 0; i < n - 1; i++) for (let j = 0; j < n; j++) E.push([idx(i, j), idx(i + 1, j)]);
    for (let i = 0; i < n; i++) for (let j = 0; j < n - 1; j++) E.push([idx(i, j), idx(i, j + 1)]);
    const fixed = supports.map(([i, j]) => idx(i, j)), fs = new Set(fixed);
    const loads = xyz.map((_, j) => [0, 0, fs.has(j) ? 0 : load]);
    return makeTopo(xyz, E, fixed, loads, q0);
  }
  // Square grid: n nodes per side, span in m, supports: "4" corners | "6" corners + middle of two
  // opposite edges | "8" corners + middle of every edge | "edges" every edge node.
  // With an even n there is no middle node; the one just before the middle is used.
  function supportCells(n, sup) {
    const e = n - 1, m = e >> 1, c = [[0, 0], [0, e], [e, 0], [e, e]];
    if (sup === "6") return c.concat([[0, m], [e, m]]);
    if (sup === "8") return c.concat([[0, m], [e, m], [m, 0], [m, e]]);
    if (sup === "edges") { const s = []; for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) if (i === 0 || j === 0 || i === e || j === e) s.push([i, j]); return s; }
    return c;
  }
  const NETS = {
    custom: { label: "Square grid: span, nodes per side, supports (set below)", make: (q0, load, o) => {
      o = o || {}; const n = Math.max(3, Math.round(o.n || 7)), span = o.span > 0 ? o.span : 12;
      return gridNet(n, span, supportCells(n, String(o.supports || "4")), load, q0); } },
    grid12_corners: { label: "7×7 nodes (6×6 cells), 12 m, 4 corner supports", make: (q0, load) => gridNet(7, 12, [[0, 0], [0, 6], [6, 0], [6, 6]], load, q0) },
  };

  const api = { DEFAULTS, FIXED, SUGGESTED_K, NETS, makeRng, fdmSolve, memberLengths, memberWeight, bucklingCapacity, utilisation, rise, prepare, settleTrace, stockFor, scoreLengths, cutList, evaluate,
                memberProbabilities, OPS, boundarySites, mutationDiff, validityReason, geometryIssues, layoutOverlaps, chainsOf, run, copyTopo, freeNodes };
  if (typeof module === "object" && module.exports) module.exports = api; else root.FDM = api;
})(typeof globalThis !== "undefined" ? globalThis : this);
