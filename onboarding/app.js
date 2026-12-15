// Landing de onboarding AURA: navegación, progreso e interacciones.
// Sin dependencias. Todo funciona aunque el navegador no permita guardar datos.
(() => {
  "use strict";

  const $ = (s, el = document) => el.querySelector(s);
  const $$ = (s, el = document) => [...el.querySelectorAll(s)];
  const reduceMotion = window.matchMedia("(prefers-reduced-motion: reduce)").matches;
  const fmt = (n, d) => n.toFixed(d).replace(".", ",");
  const STOPS = 6;
  const COLORS = { sys: "var(--sys)", perc: "var(--perc)", dec: "var(--dec)", act: "var(--act)" };

  // ---------- Progreso guardado en el navegador ----------
  const KEY = "aura-onboarding-progreso";
  const progress = (() => {
    try { return new Set(JSON.parse(localStorage.getItem(KEY) || "[]")); } catch { return new Set(); }
  })();
  const saveProgress = () => {
    try { localStorage.setItem(KEY, JSON.stringify([...progress])); } catch { /* sin almacenamiento: el progreso dura la visita */ }
  };

  // ---------- Navegación por hash ----------
  const views = $$(".view");
  const stops = $$(".stop");
  let currentStop = 1;

  function route() {
    const hash = location.hash || "#/inicio";
    if (hash.startsWith("#ref-")) return showView("referencias", hash.slice(1));
    if (hash.startsWith("#g-")) return showView("glosario", hash.slice(1));
    const [, name = "inicio", arg] = hash.split("/");
    if (name === "aprender") {
      const n = Math.min(STOPS, Math.max(1, parseInt(arg, 10) || 1));
      showView("aprender");
      showStop(n);
      return;
    }
    showView(views.some(v => v.dataset.view === name) ? name : "inicio");
  }

  function showView(name, anchorId) {
    views.forEach(v => v.classList.toggle("is-active", v.dataset.view === name));
    $$(".nav a").forEach(a => {
      if (a.dataset.nav === name) a.setAttribute("aria-current", "page");
      else a.removeAttribute("aria-current");
    });
    if (anchorId) {
      const el = document.getElementById(anchorId);
      if (el) requestAnimationFrame(() => el.scrollIntoView({ block: "center" }));
    } else if (name !== "aprender") {
      window.scrollTo(0, 0);
    }
  }

  function showStop(n) {
    const changed = n !== currentStop;
    currentStop = n;
    stops.forEach(s => s.classList.toggle("is-active", +s.dataset.stop === n));
    const stop = stops[n - 1];
    document.title = `Parada ${n}: ${stop.dataset.title} · Onboarding AURA`;
    $("#prev-stop").style.visibility = n === 1 ? "hidden" : "visible";
    $("#next-stop").textContent = n === STOPS ? "Completar el recorrido ✓" : "Completar y seguir →";
    renderRoute();
    if (changed || window.scrollY > 200) window.scrollTo(0, 0);
    if (n === 3) drawVision();
    if (n === 5) runControl();
  }

  // ---------- Ruta con el autito ----------
  const track = $("#route-track");
  const pos = i => 4 + (i - 1) * (92 / (STOPS - 1)); // porcentaje horizontal de cada parada
  stops.forEach(s => {
    const i = +s.dataset.stop;
    const b = document.createElement("button");
    b.type = "button";
    b.className = "route-stop";
    b.textContent = i;
    b.style.left = pos(i) + "%";
    b.style.setProperty("--c", COLORS[s.dataset.color]);
    b.setAttribute("aria-label", `Parada ${i}: ${s.dataset.title}`);
    b.addEventListener("click", () => { location.hash = `#/aprender/${i}`; });
    track.appendChild(b);
  });

  function renderRoute() {
    $$(".route-stop").forEach((b, idx) => {
      const i = idx + 1;
      b.classList.toggle("is-done", progress.has(i));
      if (i === currentStop) b.setAttribute("aria-current", "step");
      else b.removeAttribute("aria-current");
    });
    $("#route-car").style.left = pos(currentStop) + "%";
    const doneMax = Math.max(0, ...[...progress].filter(i => i <= STOPS));
    $("#done-bar").style.width = doneMax ? pos(doneMax) + "%" : "0";
    $("#route-name").innerHTML = `<strong>Parada ${currentStop}:</strong> ${stops[currentStop - 1].dataset.title}`;
    $("#route-progress").textContent = `${[...progress].filter(i => i <= STOPS).length} de ${STOPS} completas`;
  }

  $("#next-stop").addEventListener("click", () => {
    progress.add(currentStop);
    saveProgress();
    location.hash = currentStop === STOPS ? "#/aura" : `#/aprender/${currentStop + 1}`;
  });
  $("#prev-stop").addEventListener("click", () => {
    if (currentStop > 1) location.hash = `#/aprender/${currentStop - 1}`;
  });

  // ---------- Términos del glosario con definición ----------
  $$(".term").forEach(t => {
    const dd = $(`#g-${t.dataset.g} dd`);
    if (!dd) return;
    const tip = document.createElement("span");
    tip.className = "tip";
    tip.setAttribute("role", "tooltip");
    tip.id = `tip-${t.dataset.g}-${Math.random().toString(36).slice(2, 7)}`;
    tip.textContent = dd.textContent;
    t.appendChild(tip);
    t.setAttribute("aria-describedby", tip.id);
    // Corre la definición para que no se salga de la pantalla
    const place = () => {
      tip.style.setProperty("--shift", "0px");
      requestAnimationFrame(() => {
        const r = tip.getBoundingClientRect(), m = 12, vw = document.documentElement.clientWidth;
        const shift = r.left < m ? m - r.left : r.right > vw - m ? vw - m - r.right : 0;
        tip.style.setProperty("--shift", shift + "px");
      });
    };
    t.addEventListener("mouseenter", place);
    t.addEventListener("focus", place);
  });

  // Los elementos SVG con role="button" también responden a Enter y Espacio
  function activateOnKey(el, fn) {
    el.addEventListener("click", fn);
    el.addEventListener("keydown", e => {
      if (e.key === "Enter" || e.key === " ") { e.preventDefault(); fn(); }
    });
  }

  function swapPanel(panel, html) {
    if (reduceMotion) { panel.innerHTML = html; return; }
    panel.style.opacity = 0;
    setTimeout(() => { panel.innerHTML = html; panel.style.opacity = 1; }, 180);
  }

  // ---------- Parada 1: ciclo y niveles SAE ----------
  const cycleSteps = $$("#cycle .step");
  if (reduceMotion) cycleSteps.forEach(s => s.classList.add("is-on"));
  else {
    let c = 0;
    setInterval(() => {
      cycleSteps.forEach((s, i) => s.classList.toggle("is-on", i === c));
      c = (c + 1) % cycleSteps.length;
    }, 1100);
  }

  const SAE = [
    ["Nivel 0: sin automatización", ["Maneja: la persona", "Vigila: la persona"], "El sistema puede avisar o intervenir un instante, pero no maneja.", "Una alarma que suena si te salís del carril."],
    ["Nivel 1: asistencia", ["Maneja: la persona, con ayuda", "Vigila: la persona"], "El sistema ayuda con el volante o con la velocidad, una de las dos cosas.", "Control crucero que mantiene la distancia con el auto de adelante."],
    ["Nivel 2: automatización parcial", ["Maneja: sistema y persona", "Vigila: la persona, siempre"], "El sistema mueve volante y velocidad a la vez, pero la persona tiene que mirar la ruta todo el tiempo.", "Crucero adaptativo junto con mantenerse en el carril en autopista."],
    ["Nivel 3: automatización condicional", ["Maneja: el sistema", "Vigila: el sistema, con la persona lista"], "El sistema maneja en ciertas condiciones. Si pide ayuda, la persona tiene que retomar.", "Manejo automático en un embotellamiento de autopista."],
    ["Nivel 4: alta automatización", ["Maneja: el sistema", "Vigila: el sistema"], "Maneja solo y no necesita a una persona, pero únicamente dentro de su zona y condiciones.", "Un taxi sin conductor que solo opera en un barrio delimitado."],
    ["Nivel 5: automatización completa", ["Maneja: el sistema", "Vigila: el sistema"], "Maneja solo en cualquier lugar y condición en que podría manejar una persona.", "Un auto sin volante que pueda llevarte a cualquier lugar, con cualquier clima."],
  ];
  const saePanel = $("#sae-panel");
  function showSae(l) {
    $$("#sae button").forEach(b => b.setAttribute("aria-pressed", String(+b.dataset.l === l)));
    const [title, who, what, ex] = SAE[l];
    swapPanel(saePanel, `<h4 style="margin:0 0 4px">${title}</h4><div class="who">${who.map(w => `<span>${w}</span>`).join("")}</div><p>${what}</p><p style="color:var(--muted);font-size:.92rem;margin:0">Ejemplo: ${ex}</p>`);
  }
  $$("#sae button").forEach(b => b.addEventListener("click", () => showSae(+b.dataset.l)));
  saePanel.innerHTML = "";
  showSae(2);

  // ---------- Parada 2: partes del auto y PWM ----------
  const PARTS = {
    cam: ["Cámara RealSense", "perc", "Percibir", "Son los ojos. Da la imagen en color y, además, la distancia a cada punto.", "Con la imagen se buscan las líneas del carril; con la distancia se sabe qué tan lejos está una señal."],
    us: ["Sensor ultrasónico", "perc", "Percibir", "Mide la distancia a lo que tiene adelante con un sonido y su eco.", "Si algo queda a menos de 30 cm, el ESP32 frena el auto por su cuenta."],
    jet: ["Jetson Orin Nano", "dec", "Decidir", "Es el cerebro: una computadora chica donde corren la percepción, la decisión y el control.", "Ve que el carril dobla a la izquierda y calcula cuánto girar."],
    esp: ["ESP32", "act", "Actuar", "Es la médula: recibe las órdenes de la Jetson por cable y las convierte en señales eléctricas.", "La orden de girar se convierte en un pulso para el servo."],
    servo: ["Servo de dirección", "act", "Actuar", "Es el músculo que gira las ruedas delanteras.", "Según el ancho del pulso que recibe, gira las ruedas hacia un lado o hacia el otro."],
    mot: ["Motor", "act", "Actuar", "Es el músculo que empuja el auto hacia adelante o hacia atrás, a través de un puente H.", "La orden de avanzar más rápido aumenta la energía que recibe el motor."],
  };
  const partPanel = $("#part-panel");
  $$("#car-svg .part").forEach(g => activateOnKey(g, () => {
    const [name, c, verb, what, ex] = PARTS[g.dataset.k];
    swapPanel(partPanel, `<span class="pill ${c}">${verb}</span><h4 style="margin:8px 0 4px">${name}</h4><p>${what}</p><p style="color:var(--muted);font-size:.92rem">Ejemplo: ${ex}</p>`);
  }));
  $$("#car-svg .part").forEach(g => { g.style.cursor = "pointer"; });

  const pwm = $("#pwm");
  function drawPwm() {
    const w = +pwm.value; // ms
    const x0 = 10, pxPerMs = 7, hi = 24, lo = 100;
    const pts = [];
    for (let k = 0; k < 2; k++) {
      const s = x0 + k * 20 * pxPerMs;
      pts.push(`${s},${lo}`, `${s},${hi}`, `${s + w * pxPerMs},${hi}`, `${s + w * pxPerMs},${lo}`);
    }
    pts.push(`${x0 + 40 * pxPerMs},${lo}`);
    $("#pwm-wave").setAttribute("points", pts.join(" "));
    $("#pwm-out").textContent = `${fmt(w, 2)} ms`;
    const ang = ((w - 1.5) / 0.5) * 28;
    $("#wheel-l").style.transform = `rotate(${-ang}deg)`;
    $("#wheel-r").style.transform = `rotate(${-ang}deg)`;
    const duty = (w / 20) * 100;
    $("#wheel-txt").textContent = Math.abs(ang) < 2 ? `centro · ${fmt(duty, 1)} %` : `${ang < 0 ? "derecha" : "izquierda"} · ${fmt(duty, 1)} %`;
  }
  pwm.addEventListener("input", drawPwm);
  drawPwm();

  // ---------- Parada 3: umbral y vista cenital ----------
  const vision = $("#vision");
  const vctx = vision.getContext("2d", { willReadFrequently: true });
  const off = document.createElement("canvas");
  off.width = vision.width; off.height = vision.height;
  const octx = off.getContext("2d", { willReadFrequently: true });
  let visionView = "cam";
  const baseCache = {};

  function rand(seed) { // ruido determinístico para que la imagen no cambie
    let s = seed;
    return () => ((s = (s * 1664525 + 1013904223) >>> 0) / 4294967296);
  }

  function baseImage(view) {
    if (baseCache[view]) return baseCache[view];
    const W = off.width, H = off.height;
    const g = octx.createLinearGradient(0, 0, 0, H);
    g.addColorStop(0, "rgb(58,58,62)"); g.addColorStop(1, "rgb(104,104,108)");
    octx.fillStyle = g; octx.fillRect(0, 0, W, H);
    // reflejo de una lámpara en el piso: claro, pero menos que las líneas
    const rg = octx.createRadialGradient(view === "cam" ? 330 : 340, view === "cam" ? 120 : 110, 4, view === "cam" ? 330 : 340, view === "cam" ? 120 : 110, 70);
    rg.addColorStop(0, "rgb(196,196,192)"); rg.addColorStop(1, "rgba(196,196,192,0)");
    octx.fillStyle = rg; octx.fillRect(0, 0, W, H);
    octx.fillStyle = "rgb(244,244,240)";
    if (view === "cam") {
      const vx = 240, hy = 40;
      const line = (bx, wBottom, dash) => {
        const segs = dash ? 7 : 1;
        for (let k = 0; k < segs; k++) {
          const t0 = dash ? k / segs : 0, t1 = dash ? (k + 0.5) / segs : 1;
          const p = t => [vx + (bx - vx) * t, hy + (H - hy) * t, wBottom * t];
          const a = p(Math.pow(t0, 1.6)), b = p(Math.pow(t1, 1.6));
          octx.beginPath();
          octx.moveTo(a[0] - a[2] / 2, a[1]); octx.lineTo(a[0] + a[2] / 2, a[1]);
          octx.lineTo(b[0] + b[2] / 2, b[1]); octx.lineTo(b[0] - b[2] / 2, b[1]);
          octx.closePath(); octx.fill();
        }
      };
      line(-40, 22, false); line(240, 14, true); line(520, 22, false);
    } else {
      octx.fillRect(74, 0, 12, H); octx.fillRect(394, 0, 12, H);
      for (let y = -10; y < H; y += 54) octx.fillRect(235, y, 10, 28);
    }
    const img = octx.getImageData(0, 0, W, H);
    const r = rand(view === "cam" ? 7 : 11);
    for (let i = 0; i < img.data.length; i += 4) {
      const n = (r() - 0.5) * 22;
      img.data[i] += n; img.data[i + 1] += n; img.data[i + 2] += n;
    }
    baseCache[view] = img;
    return img;
  }

  function drawVision() {
    const thr = +$("#thr").value;
    const src = baseImage(visionView);
    const out = vctx.createImageData(src.width, src.height);
    for (let i = 0; i < src.data.length; i += 4) {
      const lum = 0.299 * src.data[i] + 0.587 * src.data[i + 1] + 0.114 * src.data[i + 2];
      if (thr === 255) {
        out.data[i] = src.data[i]; out.data[i + 1] = src.data[i + 1]; out.data[i + 2] = src.data[i + 2];
      } else {
        const v = lum >= thr ? 255 : 0;
        out.data[i] = out.data[i + 1] = out.data[i + 2] = v;
      }
      out.data[i + 3] = 255;
    }
    vctx.putImageData(out, 0, 0);
    $("#thr-out").textContent = thr === 255 ? "sin umbral" : String(thr);
    let msg;
    if (thr === 255) msg = "Ves la imagen original. Bajá el umbral para quedarte solo con lo más claro.";
    else if (thr < 175) msg = "Umbral bajo: además de las líneas pasan el reflejo de la lámpara y parte del piso.";
    else if (thr <= 228) msg = "Bien: quedan casi solo las líneas blancas.";
    else msg = "Umbral alto: se empiezan a perder partes de las líneas.";
    if (thr !== 255 && visionView === "cam") msg += " Probá la vista cenital: las líneas pasan a ser paralelas.";
    $("#thr-hint").textContent = msg;
  }
  $("#thr").addEventListener("input", drawVision);
  $$("[data-view-btn]").forEach(b => b.addEventListener("click", () => {
    visionView = b.dataset.viewBtn;
    $$("[data-view-btn]").forEach(x => x.setAttribute("aria-pressed", String(x === b)));
    drawVision();
  }));

  // ---------- Parada 4: máquina de estados ----------
  const FSM_NAMES = { carril: "seguir carril", stop: "frenar en el stop", espera: "esperar", emergencia: "emergencia" };
  const FSM_PRIO = { carril: "carril", stop: "maniobra", espera: "maniobra", emergencia: "emergencia" };
  const TRANS = {
    carril: { senal: "stop", obstaculo: "emergencia" },
    stop: { detenido: "espera", obstaculo: "emergencia" },
    espera: { tiempo: "carril", obstaculo: "emergencia" },
    emergencia: { despejado: "carril" },
  };
  let fsmState = "carril";
  function setFsm(s, note) {
    fsmState = s;
    $$("#fsm .state").forEach(el => el.classList.toggle("is-on", el.dataset.s === s));
    $$("#prio li").forEach(li => li.classList.toggle("is-on", li.dataset.p === FSM_PRIO[s]));
    $("#fsm-log").textContent = note;
  }
  $$("[data-ev]").forEach(b => b.addEventListener("click", () => {
    const next = TRANS[fsmState][b.dataset.ev];
    if (!next) {
      setFsm(fsmState, `Estado: ${FSM_NAMES[fsmState]}. Ese evento no cambia nada en este estado.`);
      return;
    }
    const extra = next === "emergencia" && fsmState !== "carril" ? " Se cancela la maniobra." : "";
    setFsm(next, `"${b.textContent}" → estado: ${FSM_NAMES[next]}.${extra}`);
  }));
  setFsm("carril", "Estado: seguir carril.");

  // ---------- Parada 5: simulación de control ----------
  // Modelo de bicicleta con un pequeño retraso del servo, para que se vean oscilaciones reales.
  let ctrlMode = "pid";
  function simulate() {
    const v = 0.5, L = 0.26, dt = 0.01, T = 10, tau = 0.15, delay = 0.1, maxSteer = 0.4;
    const kp = +$("#kp").value, kd = +$("#kd").value, ld = +$("#ld").value;
    let x = 0, y = 0.25, psi = 0, steer = 0;
    const queue = [], nDelay = Math.round(delay / dt), pts = [];
    for (let t = 0; t < T; t += dt) {
      let cmd;
      if (ctrlMode === "pid") cmd = -(kp * y + kd * v * Math.sin(psi));
      else { const a = Math.atan2(-y, ld) - psi; cmd = Math.atan((2 * L * Math.sin(a)) / ld); }
      cmd = Math.max(-maxSteer, Math.min(maxSteer, cmd));
      queue.push(cmd);
      const applied = queue.length > nDelay ? queue.shift() : 0;
      steer += ((applied - steer) / tau) * dt;
      x += v * Math.cos(psi) * dt;
      y += v * Math.sin(psi) * dt;
      psi += (v / L) * Math.tan(steer) * dt;
      pts.push([x, y]);
    }
    return pts;
  }

  function verdict(pts) {
    const ys = pts.map(p => p[1]);
    const late = Math.max(...ys.slice(Math.floor(ys.length * 0.6)).map(Math.abs));
    let crosses = 0, side = Math.sign(ys[0]);
    ys.forEach(y => { if (Math.abs(y) > 0.01 && Math.sign(y) !== side) { crosses++; side = Math.sign(y); } });
    const over = Math.max(0, ...ys.map(y => -y));
    if (late > 0.2) return "Inestable: cada corrección se pasa más que la anterior.";
    if (crosses >= 2) return "Zigzaguea: se pasa del centro varias veces antes de quedarse.";
    if (late > 0.03) return "Lento: al final de la simulación todavía no llegó al centro.";
    if (over > 0.08) return "Llega, pero se pasa bastante del centro.";
    return "Bien: vuelve al centro de forma suave.";
  }

  const ctrl = $("#ctrl"), cctx = ctrl.getContext("2d");
  let anim = 0;
  function runControl() {
    $("#kp-out").textContent = fmt(+$("#kp").value, 1);
    $("#kd-out").textContent = fmt(+$("#kd").value, 2);
    $("#ld-out").textContent = `${fmt(+$("#ld").value, 2)} m`;
    const pts = simulate();
    $("#ctrl-verdict").textContent = verdict(pts);
    const W = ctrl.width, H = ctrl.height, cy = H / 2, sx = (W - 40) / pts[pts.length - 1][0], sy = 260;
    const css = getComputedStyle(document.documentElement);
    const col = n => css.getPropertyValue(n).trim();
    cancelAnimationFrame(anim);
    let i = reduceMotion ? pts.length : 0;
    const step = () => {
      cctx.clearRect(0, 0, W, H);
      cctx.fillStyle = col("--surface-2"); cctx.fillRect(0, cy - 0.35 * sy, W, 0.7 * sy);
      cctx.strokeStyle = col("--line-strong"); cctx.setLineDash([12, 10]); cctx.lineWidth = 2;
      cctx.beginPath(); cctx.moveTo(0, cy); cctx.lineTo(W, cy); cctx.stroke(); cctx.setLineDash([]);
      cctx.fillStyle = col("--muted"); cctx.font = "12px system-ui, sans-serif";
      cctx.fillText("centro del carril", 8, cy - 8);
      cctx.strokeStyle = col("--act"); cctx.lineWidth = 3; cctx.beginPath();
      const n = Math.min(i, pts.length);
      for (let k = 0; k < n; k++) {
        const X = 20 + pts[k][0] * sx, Y = cy - pts[k][1] * sy;
        if (k === 0) cctx.moveTo(X, Y); else cctx.lineTo(X, Y);
      }
      cctx.stroke();
      if (n > 0) {
        const [px, py] = pts[n - 1];
        cctx.fillStyle = col("--act");
        cctx.beginPath(); cctx.arc(20 + px * sx, cy - py * sy, 7, 0, Math.PI * 2); cctx.fill();
      }
      if (i < pts.length) { i += 12; anim = requestAnimationFrame(step); }
    };
    step();
  }
  ["kp", "kd", "ld"].forEach(id => $("#" + id).addEventListener("input", runControl));
  $$("[data-ctrl]").forEach(b => b.addEventListener("click", () => {
    ctrlMode = b.dataset.ctrl;
    $$("[data-ctrl]").forEach(x => x.setAttribute("aria-pressed", String(x === b)));
    $("#ctrl-pid").hidden = ctrlMode !== "pid";
    $("#ctrl-pp").hidden = ctrlMode !== "pp";
    runControl();
  }));

  // ---------- Parada 6: grafo de ROS2 ----------
  const NODES = {
    camera: ["bfmc_camera", "perc", "Entrega la imagen en color y la profundidad de la RealSense.", "—", "/camera/color/image_raw, /camera/aligned_depth_to_color/image_raw"],
    lane: ["bfmc_lane_detection", "perc", "Convierte la imagen en el estado del carril. No calcula comandos.", "/camera/color/image_raw", "/perception/lane"],
    signs: ["bfmc_sign_detection", "perc", "Detecta señales con YOLO y estima su distancia.", "imagen en color y profundidad", "/perception/signs"],
    control: ["bfmc_control", "act", "Convierte el estado del carril en ángulo de dirección y velocidad (PID o pure pursuit).", "/perception/lane", "/control/lane_cmd"],
    maneuvers: ["bfmc_maneuvers", "act", "Ejecuta una maniobra puntual, como un stop o una intersección, cuando decision se la pide.", "pedido de decision (action ManeuverExecute)", "/maneuver/cmd"],
    decision: ["bfmc_decision", "dec", "El único que decide. Elige por prioridad qué comando llega al auto.", "/perception/lane, /perception/signs, /control/lane_cmd, /maneuver/cmd, /hardware/status", "/cmd/drive (es el único que lo publica), /vehicle/state"],
    bridge: ["bfmc_hardware_bridge", "act", "El único que usa el puerto serial. Traduce unidades y habla con el ESP32.", "/cmd/drive", "/hardware/status"],
  };
  const nodePanel = $("#node-panel");
  $$("#graph .gnode").forEach(g => {
    g.style.cursor = "pointer";
    const [pkg] = NODES[g.dataset.n];
    g.setAttribute("aria-label", pkg);
    activateOnKey(g, () => {
      const [p, c, what, sub, pub] = NODES[g.dataset.n];
      swapPanel(nodePanel, `<span class="pill ${c}">${{ perc: "Percibir", dec: "Decidir", act: "Actuar" }[c]}</span><h4 style="margin:8px 0 4px;font-family:var(--mono)">${p}</h4><p>${what}</p><p style="font-size:.9rem;margin:0 0 4px"><strong>Recibe:</strong> <code>${sub}</code></p><p style="font-size:.9rem;margin:0"><strong>Publica:</strong> <code>${pub}</code></p>`);
    });
  });

  const msg = $("#msg");
  let sending = false;
  $("#send-msg").addEventListener("click", () => {
    if (sending) return;
    const route = ["e1", "e2", "e4", "e7"].map(id => document.getElementById(id));
    const labels = ["camera publica la imagen", "lane publica el estado del carril", "control propone volante y velocidad", "decision manda /cmd/drive al bridge"];
    if (reduceMotion) {
      swapPanel(nodePanel, `<p>${labels.join(" → ")}. El bridge se lo pasa al ESP32.</p>`);
      return;
    }
    sending = true;
    msg.setAttribute("opacity", "1");
    let seg = 0, t0 = null;
    const dur = 700;
    const frame = ts => {
      if (t0 === null) { t0 = ts; nodePanel.innerHTML = `<p>${labels[seg]}…</p>`; }
      const path = route[seg], len = path.getTotalLength();
      const k = Math.min(1, (ts - t0) / dur);
      const pt = path.getPointAtLength(len * k);
      msg.setAttribute("cx", pt.x); msg.setAttribute("cy", pt.y);
      if (k < 1) return requestAnimationFrame(frame);
      seg++; t0 = null;
      if (seg < route.length) return requestAnimationFrame(frame);
      nodePanel.innerHTML = "<p>Llegó al bridge, que lo convierte al formato del ESP32 y lo manda por el cable serial. El ciclo vuelve a empezar con la próxima imagen.</p>";
      setTimeout(() => { msg.setAttribute("opacity", "0"); sending = false; }, 400);
    };
    requestAnimationFrame(frame);
  });

  // ---------- Repasos ----------
  $$("[data-quiz]").forEach(form => {
    form.addEventListener("change", e => {
      const q = e.target.closest(".q");
      const err = q && $(".error", q);
      if (err) err.remove();
    });
    form.addEventListener("submit", e => {
      e.preventDefault();
      $$(".q", form).forEach(q => {
        $$(".feedback, .error", q).forEach(n => n.remove());
        $$(".opt", q).forEach(o => o.classList.remove("is-right", "is-wrong"));
        const picked = $("input:checked", q);
        const p = document.createElement("p");
        if (!picked) {
          p.className = "error";
          p.textContent = "Elegí una respuesta primero.";
          q.appendChild(p);
          return;
        }
        const ok = picked.value === q.dataset.answer;
        picked.closest(".opt").classList.add(ok ? "is-right" : "is-wrong");
        p.className = `feedback ${ok ? "ok" : "bad"}`;
        p.setAttribute("role", "status");
        p.textContent = (ok ? "✓ " : "✗ ") + (ok ? q.dataset.ok : q.dataset.bad);
        q.appendChild(p);
      });
    });
  });

  // ---------- Conocer AURA: paquetes ----------
  const REPO = "https://github.com/Bosch-Aura/autonomous-vehicle-BFMC-ros2/tree/dev/ros2_ws/src/";
  const PKGS = [
    ["bfmc_camera", "perc", "Entrega color y profundidad de la RealSense, con el driver oficial."],
    ["bfmc_lane_detection", "perc", "Imagen → estado del carril. Dos detectores intercambiables por parámetro."],
    ["bfmc_sign_detection", "perc", "Detecta señales con YOLO y estima su distancia."],
    ["bfmc_decision", "dec", "Único nodo que decide. Arbitra por prioridad y publica /cmd/drive."],
    ["bfmc_control", "act", "Estado del carril → dirección y velocidad, con PID o pure pursuit."],
    ["bfmc_maneuvers", "act", "Ejecuta maniobras puntuales (stop, intersección). Una clase por maniobra."],
    ["bfmc_hardware_bridge", "act", "Único dueño del puerto serial. Traduce unidades y habla con el ESP32."],
    ["bfmc_interfaces", "sys", "Los mensajes y acciones propios del proyecto."],
    ["bfmc_bringup", "sys", "Launch files y parámetros para levantar todo el sistema."],
    ["bfmc_example", "sys", "Plantilla para crear un paquete nuevo."],
  ];
  $("#pkgs").innerHTML = PKGS.map(([n, c, d]) => `<div class="pkg" style="--c:${COLORS[c]}"><h4>${n}</h4><p>${d}</p><a href="${REPO}${n}" target="_blank" rel="noopener">Código y README ↗</a></div>`).join("");

  // ---------- Arranque ----------
  window.addEventListener("hashchange", route);
  route();
})();
