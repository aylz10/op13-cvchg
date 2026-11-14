/* zwcv2_lcffix MIUIX WebUI 前端控制逻辑 */
(function () {
  "use strict";

  var DEFAULT_MODULE_DIR = "/data/adb/modules/zwcv2_lcffix";
  var POLL_MS = 2500;
  var OP_TIMEOUT_MS = 25000;

  var PRESETS = {
    comfort:    { tlo: 380, tmid: 400, thi: 480, istar: 4109, floor: 910 },
    balanced:   { tlo: 410, tmid: 450, thi: 500, istar: 4877, floor: 910 },
    aggressive: { tlo: 420, tmid: 460, thi: 500, istar: 5453, floor: 910 }
  };

  var PROTO_MAP = {
    "0": "未接入",
    "1": "USB SDP",
    "2": "USB CDP",
    "4": "DCP 5V",
    "6": "PD (不接管)",
    "8": "PPS",
    "14": "SVOOC",
    "15": "UFCS"
  };

  var PHASE_MAP = {
    engaged:      { text: "控充接管", cls: "ok" },
    cv_only:      { text: "CV 只降不升", cls: "ok" },
    terminated:   { text: "满充待拔线", cls: "ok" },
    waiting_plug: { text: "等待插电", cls: "" },
    boot_delay:   { text: "启动缓冲", cls: "warn" },
    hard_red:     { text: "红线降流", cls: "warn" },
    emerg:        { text: "急降保护", cls: "warn" },
    bus_drop:     { text: "掉 5V 释放", cls: "warn" },
    high_temp:    { text: "高温交还原厂", cls: "warn" },
    unsupported:  { text: "协议旁路", cls: "offline" },
    no_cap:       { text: "功率未知旁路", cls: "offline" },
    failsafe:     { text: "FAILSAFE 锁存", cls: "danger" },
    stopped:      { text: "服务已停用", cls: "offline" },
    idle:         { text: "待机", cls: "offline" }
  };

  var ERR_MAP = {
    lcffix_not_armed: "lcffix 内核模块未启用或未加载，禁止关闭 UFCS（fail-closed）",
    lcffix_not_loaded: "lcffix 内核模块未加载",
    invalid_curve: "温控曲线无效：需满足 20°C ≤ TLO < TMID < THI ≤ 50°C 且 地板 ≤ I* ≤ 13700",
    invalid_temp_bounds: "高温退回阈值无效：需满足 30°C ≤ 恢复 < 退回 ≤ 50°C",
    invalid_value: "参数超出安全校验范围，请检查输入",
    write_failed: "写入配置或节点失败",
    not_found: "目标文件不存在",
    mkdir_failed: "创建 Download 导出目录失败",
    copy_failed: "导出复制失败",
    no_ksu: "未检测到 KernelSU WebUI 环境"
  };

  var CSV_SERIES_META = [
    { key: "power",   label: "功率", unit: "W",  color: "var(--mx-primary)", dec: 1 },
    { key: "current", label: "电流", unit: "mA", color: "var(--mx-curr)",    dec: 0 },
    { key: "temp",    label: "温度", unit: "°C", color: "var(--mx-amber)",   dec: 1 },
    { key: "soc",     label: "SOC",  unit: "%",  color: "var(--mx-soc)",     dec: 0 },
    { key: "vbat",    label: "电压", unit: "V",  color: "var(--mx-green)",   dec: 3 }
  ];

  var state = {
    tab: "overview",
    status: null,
    dirty: false,
    hvUnlocked: false,
    logFilter: "all",
    rawLogs: "",
    csvLoaded: false,
    csvDetail: null,
    csvSeries: { power: true, current: true, temp: true, soc: false, vbat: false },
    csvScrubIdx: null,
    busy: false
  };

  var csvDetailPlot = null;
  var csvScrubbing = false;

  var moduleDir = resolveModuleDir();
  var cbSeq = 0;
  var toastTimer = null;
  var pollTimer = null;
  var polling = false;
  var modalCallback = null;
  var lastNoticeKey = null;
  var lastCurveKey = null;
  var lastCsvListKey = null;

  function $(id) { return document.getElementById(id); }

  function hasKsu() {
    return !!(window.ksu && typeof window.ksu.exec === "function");
  }

  function isSafeDir(dir) {
    return typeof dir === "string" && dir.length > 0 && dir.length <= 200 &&
      dir.charAt(0) === "/" && dir.indexOf("..") < 0 && /^\/[A-Za-z0-9_.\/-]+$/.test(dir);
  }

  function resolveModuleDir() {
    var dir = "";
    try {
      if (window.ksu && typeof window.ksu.moduleInfo === "function") {
        var info = window.ksu.moduleInfo();
        if (info && typeof info === "object") {
          dir = info.moduleDir || info.dir || info.path || "";
        } else if (typeof info === "string") {
          var m = info.match(/"moduleDir"\s*:\s*"([^"]+)"/);
          if (m) dir = m[1];
        }
      }
    } catch (e) { dir = ""; }
    return isSafeDir(dir) ? dir : DEFAULT_MODULE_DIR;
  }

  function execAsync(cmd, timeoutMs) {
    timeoutMs = timeoutMs || OP_TIMEOUT_MS;
    return new Promise(function (resolve) {
      if (!hasKsu()) {
        resolve({ code: -1, out: "", err: "no_ksu" });
        return;
      }
      var name = "__zwcv2_cb_" + (++cbSeq) + "_" + Date.now();
      var done = false;
      var timer = setTimeout(function () { finish(-2, "", "timeout"); }, timeoutMs);

      function finish(code, out, err) {
        if (done) return;
        done = true;
        clearTimeout(timer);
        try { delete window[name]; } catch (e) { window[name] = undefined; }
        resolve({
          code: Number(code) || 0,
          out: out == null ? "" : String(out),
          err: err == null ? "" : String(err)
        });
      }

      window[name] = function (a, b, c) {
        if (a && typeof a === "object") finish(a.errno, a.stdout, a.stderr);
        else finish(a, b, c);
      };

      try {
        var ret = window.ksu.exec(cmd, name);
        if (ret && typeof ret.then === "function") {
          ret.then(function (r) {
            if (r && typeof r === "object") finish(r.errno, r.stdout, r.stderr);
            else finish(0, r, "");
          })["catch"](function (e) { finish(-1, "", String(e)); });
        }
      } catch (e) {
        try {
          var out = window.ksu.exec(cmd);
          if (out && typeof out.then === "function") {
            out.then(function (r) {
              if (r && typeof r === "object") finish(r.errno, r.stdout, r.stderr);
              else finish(0, r, "");
            })["catch"](function (e2) { finish(-1, "", String(e2)); });
          } else {
            finish(0, String(out == null ? "" : out), "");
          }
        } catch (e2) {
          finish(-1, "", String((e2 && e2.message) || e2));
        }
      }
    });
  }

  function sh(args) {
    return "sh " + moduleDir + "/bin/webui.sh " + args;
  }

  function parseKV(text) {
    var out = {};
    var bodySplit = String(text || "").split(/\r?\n---BEGIN---\r?\n/);
    var head = bodySplit[0];
    var lines = head.split(/\r?\n/);
    for (var i = 0; i < lines.length; i++) {
      var line = lines[i];
      var eq = line.indexOf("=");
      if (eq <= 0) continue;
      var k = line.slice(0, eq).trim();
      if (!/^[A-Z][A-Z0-9_]*$/.test(k)) continue;
      out[k] = line.slice(eq + 1).trim();
    }
    if (bodySplit.length > 1) out._BODY = bodySplit.slice(1).join("\n---BEGIN---\n");
    return out;
  }

  function num(v, fallback) {
    if (v === "" || v === null || v === undefined) return fallback !== undefined ? fallback : 0;
    var n = Number(v);
    return isFinite(n) ? n : (fallback !== undefined ? fallback : 0);
  }

  function readNumInput(id, label, scale) {
    var el = $(id);
    if (!el) return null;
    var raw = String(el.value || "").trim();
    if (!raw) {
      toast("请填写有效数值: " + label);
      return null;
    }
    var n = Number(raw);
    if (!isFinite(n)) {
      toast("数值格式无效: " + label);
      return null;
    }
    return Math.round(n * (scale || 1));
  }

  function setBusy(on) {
    state.busy = !!on;
    var bar = $("busyBar");
    if (bar) bar.hidden = !on;
  }

  function toast(msg) {
    var el = $("toast");
    if (!el) return;
    el.textContent = msg;
    el.classList.add("show");
    if (toastTimer) clearTimeout(toastTimer);
    toastTimer = setTimeout(function () { el.classList.remove("show"); }, 2800);
  }

  function openModal(title, body, onConfirm) {
    $("modalTitle").textContent = title;
    $("modalBody").textContent = body;
    modalCallback = onConfirm;
    $("modalBackdrop").hidden = false;
  }

  function closeModal() {
    $("modalBackdrop").hidden = true;
    modalCallback = null;
  }

  function setSwitch(id, on) {
    var el = $(id);
    if (!el) return;
    el.classList.toggle("on", !!on);
    el.setAttribute("aria-checked", on ? "true" : "false");
  }

  function addNotice(kind, text) {
    var host = $("notices");
    if (!host) return;
    var box = document.createElement("div");
    box.className = "notice " + kind;
    var ico = document.createElement("div");
    ico.className = "notice-ico";
    var sp = document.createElement("span");
    sp.textContent = kind === "ok" ? "✓" : (kind === "danger" ? "!" : "i");
    ico.appendChild(sp);
    var msg = document.createElement("div");
    msg.textContent = text;
    box.appendChild(ico);
    box.appendChild(msg);
    host.appendChild(box);
  }

  function renderNotices(d) {
    var hasK = hasKsu();
    var key = [
      hasK ? 1 : 0,
      d.MOD_DISABLED || "",
      d.LCF_LOADED || "",
      d.LCF_ENABLE || "",
      d.CTL_PHASE || "",
      d.CFG_UFCS_ENABLE || "",
      d.WIRED_ONLINE || "",
      d.CHARGE_TYPE || "",
      d.CFG_PRESET_OVERRIDE || "",
      d.CFG_TEMP_PRESET || "",
      d.CFG_ENGAGE_MAX_TEMP || "",
      d.CFG_ENGAGE_RESUME_TEMP || "",
      d.CFG_FAILSAFE_RECOVER_MV || ""
    ].join("|");
    if (key === lastNoticeKey) return;
    lastNoticeKey = key;

    var host = $("notices");
    host.textContent = "";
    if (!hasK) {
      addNotice("warn", "当前处于浏览器预览或非 KernelSU 环境，无法执行 root 读取与控制操作。");
      return;
    }
    if (d.MOD_DISABLED === "1") {
      addNotice("warn", "模块在 KernelSU 中处于禁用状态。");
    }
    if (d.LCF_LOADED !== "1") {
      addNotice("danger", "lcffix 内核模块未加载，UFCS 禁用已 fail-closed 锁回 UFCS_ENABLE=1。");
    } else if (d.LCF_ENABLE !== "Y" && d.CTL_PHASE !== "high_temp") {
      addNotice("danger", "lcffix 内核开关未启用（lcf_enable=N），UFCS 禁用功能已 fail-closed 锁回 UFCS_ENABLE=1。");
    }
    if (d.CTL_PHASE === "high_temp") {
      var mxT = (num(d.CFG_ENGAGE_MAX_TEMP, 500) / 10).toFixed(1);
      var rsT = (num(d.CFG_ENGAGE_RESUME_TEMP, 480) / 10).toFixed(1);
      addNotice("warn", "当前已触发高温退回（≥" + mxT + "°C），12 节点已清零且关闭 lcffix，完全交还原厂；降温至 " + rsT + "°C 以下自动恢复。");
    }
    if (d.CTL_PHASE === "failsafe") {
      var recMv = num(d.CFG_FAILSAFE_RECOVER_MV, 4200);
      addNotice("danger", "已触发 FAILSAFE 过压锁存保护（CHG_DISABLE=1），需单芯电压回落至 " + recMv + "mV 以下或物理拔线恢复。");
    }
    if (d.CFG_UFCS_ENABLE === "0" && d.WIRED_ONLINE === "1" && d.CHARGE_TYPE === "15") {
      addNotice("warn", "UFCS 已配置禁用但当前仍处于 UFCS 握手，请物理拔插充电器以重新握手 SVOOC/PPS。");
    }
    if (d.CFG_PRESET_OVERRIDE === "1" && d.CFG_TEMP_PRESET !== "custom") {
      addNotice("info", "检测到 zwcv1.conf 存在未注释的曲线覆盖项，当前温度拐点已被手动覆盖。");
    }
  }

  function renderCurveSvg(tlo, tmid, thi, istar, floor, capMax, currTemp01, engageMax, engageResume) {
    var svg = $("curveSvg");
    if (!svg) return;
    engageMax = num(engageMax, 500);
    engageResume = num(engageResume, 480);
    var cKey = [tlo, tmid, thi, istar, floor, capMax, currTemp01, engageMax, engageResume].join("|");
    if (cKey === lastCurveKey) return;
    lastCurveKey = cKey;
    var W = 320, H = 116, padL = 28, padR = 12, padT = 12, padB = 20;
    var minT = 300, maxT = Math.max(520, engageMax + 20);
    var maxI = Math.max(capMax || 12500, istar || 5000, 3000);

    function tx(t) { return padL + ((t - minT) / (maxT - minT)) * (W - padL - padR); }
    function ty(i) { return H - padB - (Math.max(0, Math.min(i, maxI)) / maxI) * (H - padT - padB); }

    var x0 = tx(minT), x1 = tx(tlo), x2 = tx(tmid), x3 = tx(thi);
    var cutT = Math.max(minT, Math.min(maxT, engageMax));
    var xCut = tx(cutT), xMax = tx(maxT);
    var yTop = ty(maxI), yMid = ty(Math.min(istar, maxI)), yBot = ty(floor);

    var ptsArr = [
      x0.toFixed(1) + "," + yTop.toFixed(1),
      x1.toFixed(1) + "," + yTop.toFixed(1),
      x2.toFixed(1) + "," + yMid.toFixed(1)
    ];
    var areaEndX = x3;
    if (thi <= cutT) {
      ptsArr.push(x3.toFixed(1) + "," + yBot.toFixed(1));
      if (cutT > thi) ptsArr.push(xCut.toFixed(1) + "," + yBot.toFixed(1));
      areaEndX = xCut;
    } else {
      var cutI = tmid >= thi ? floor : (istar + (floor - istar) * (cutT - tmid) / (thi - tmid));
      ptsArr.push(xCut.toFixed(1) + "," + ty(cutI).toFixed(1));
      areaEndX = xCut;
    }
    var pts = ptsArr.join(" ");
    var areaPts = pts + " " + areaEndX.toFixed(1) + "," + (H - padB) + " " + x0.toFixed(1) + "," + (H - padB);

    var html =
      '<defs><linearGradient id="mxCurveGrad" x1="0" y1="0" x2="0" y2="1">' +
      '<stop offset="0%" stop-color="var(--mx-primary)" stop-opacity="0.28"/>' +
      '<stop offset="100%" stop-color="var(--mx-primary)" stop-opacity="0.02"/>' +
      '</linearGradient></defs>';

    if (xCut < xMax) {
      html += '<rect x="' + xCut.toFixed(1) + '" y="' + padT + '" width="' + (xMax - xCut).toFixed(1) + '" height="' + (H - padB - padT) + '" fill="var(--mx-red-tint)" rx="2"/>';
    }
    html += '<line x1="' + padL + '" y1="' + (H - padB) + '" x2="' + (W - padR) + '" y2="' + (H - padB) + '" stroke="var(--mx-divider)" stroke-width="1"/>';
    html += '<text x="2" y="' + (yTop + 4) + '" fill="var(--mx-text-muted)" font-size="9">' + (maxI / 1000).toFixed(1) + 'A</text>';
    html += '<text x="2" y="' + (yBot + 3) + '" fill="var(--mx-text-muted)" font-size="9">' + (floor / 1000).toFixed(1) + 'A</text>';
    html += '<text x="' + x0 + '" y="' + (H - 5) + '" fill="var(--mx-text-muted)" font-size="9">30°</text>';
    html += '<text x="' + (x1 - 7) + '" y="' + (H - 5) + '" fill="var(--mx-text-muted)" font-size="9">' + (tlo / 10).toFixed(0) + '°</text>';
    html += '<text x="' + (x2 - 7) + '" y="' + (H - 5) + '" fill="var(--mx-text-muted)" font-size="9">' + (tmid / 10).toFixed(0) + '°</text>';
    html += '<text x="' + (x3 - 7) + '" y="' + (H - 5) + '" fill="var(--mx-text-muted)" font-size="9">' + (thi / 10).toFixed(0) + '°</text>';
    html += '<text x="' + (xMax - 15) + '" y="' + (H - 5) + '" fill="var(--mx-text-muted)" font-size="9">' + (maxT / 10).toFixed(0) + '°</text>';

    html += '<polygon points="' + areaPts + '" fill="url(#mxCurveGrad)"/>';
    html += '<polyline points="' + pts + '" fill="none" stroke="var(--mx-primary)" stroke-width="2.4" stroke-linejoin="round" stroke-linecap="round"/>';
    html += '<circle cx="' + x1 + '" cy="' + yTop + '" r="3.2" fill="var(--mx-surface)" stroke="var(--mx-primary)" stroke-width="2"/>';
    html += '<circle cx="' + x2 + '" cy="' + yMid + '" r="3.2" fill="var(--mx-surface)" stroke="var(--mx-primary)" stroke-width="2"/>';
    if (thi <= cutT) {
      html += '<circle cx="' + x3 + '" cy="' + yBot + '" r="3.2" fill="var(--mx-surface)" stroke="var(--mx-primary)" stroke-width="2"/>';
    }

    if (engageResume >= minT && engageResume < cutT) {
      var xRes = tx(engageResume);
      html += '<line x1="' + xRes.toFixed(1) + '" y1="' + (padT + 14) + '" x2="' + xRes.toFixed(1) + '" y2="' + (H - padB) + '" stroke="var(--mx-text-muted)" stroke-width="1" stroke-dasharray="2 3" stroke-opacity="0.5"/>';
    }
    html += '<line x1="' + xCut.toFixed(1) + '" y1="' + padT + '" x2="' + xCut.toFixed(1) + '" y2="' + (H - padB) + '" stroke="var(--mx-red)" stroke-width="1.4" stroke-dasharray="3 2"/>';
    html += '<text x="' + (xCut - 3).toFixed(1) + '" y="' + (padT + 9) + '" text-anchor="end" fill="var(--mx-red)" font-size="8.5" font-weight="600">交还原厂 ' + (engageMax / 10).toFixed(0) + '°</text>';

    if (currTemp01 > 0) {
      var clampedT = Math.max(minT, Math.min(maxT, currTemp01));
      var cx = tx(clampedT);
      html += '<line x1="' + cx + '" y1="' + padT + '" x2="' + cx + '" y2="' + (H - padB) + '" stroke="var(--mx-amber)" stroke-width="1.6" stroke-dasharray="3 3"/>';
    }
    svg.innerHTML = html;

    var ptsBar = $("curvePoints");
    if (ptsBar) {
      ptsBar.textContent = "";
      var items = [
        "TLO " + (tlo / 10).toFixed(1) + "°C",
        "TMID " + (tmid / 10).toFixed(1) + "°C (" + istar + "mA)",
        "THI " + (thi / 10).toFixed(1) + "°C",
        "地板 " + floor + "mA · 退回 " + (engageMax / 10).toFixed(1) + "°C"
      ];
      for (var pIdx = 0; pIdx < items.length; pIdx++) {
        var sp = document.createElement("span");
        sp.textContent = items[pIdx];
        ptsBar.appendChild(sp);
      }
    }
  }

  function valOr(v, fallback) {
    return (v !== undefined && v !== null && v !== "") ? v : fallback;
  }

  function renderStatus(d) {
    state.status = d;
    $("verText").textContent = d.MOD_VERSION || "—";

    var ph = PHASE_MAP[d.CTL_PHASE] || { text: d.CTL_PHASE || "未知", cls: "offline" };
    var pill = $("phasePill");
    pill.className = "status-pill " + (ph.cls || "");
    $("phaseText").textContent = ph.text;

    renderNotices(d);

    var pwrW = (num(d.PACK_MW, 0) / 1000).toFixed(1);
    $("heroPower").textContent = pwrW;
    $("heroKicker").textContent = d.WIRED_ONLINE === "1" ? "2S 实时包功率" : "未接入电源 · 电池待机";

    var protoName = PROTO_MAP[d.CHARGE_TYPE] || ("type=" + d.CHARGE_TYPE);
    $("protoChip").textContent = "协议 " + protoName;
    $("socChip").textContent = "真实SOC " + (d.BATT_SOC || "—") + "%";
    $("lcfChip").textContent = d.LCF_ENABLE === "Y" ? ("LCF 拦截 " + (d.LCF_FORCED || 0)) : (d.CTL_PHASE === "high_temp" ? "LCF 高温退回" : "LCF 未生效");

    var uiSoc = Math.max(0, Math.min(100, num(d.UI_SOC, 0)));
    $("socRing").style.setProperty("--soc", String(uiSoc));
    $("socRingVal").textContent = d.UI_SOC || "—";

    $("vbatVal").textContent = d.VBAT_MV || "—";
    $("ibatVal").textContent = d.IBAT_MA || "—";
    var bt = (num(d.BATT_TEMP, 0) / 10).toFixed(1);
    var st = (num(d.SHELL_TEMP, 0) / 10).toFixed(1);
    $("tempVal").textContent = bt + " / " + st;
    var adpW = (num(d.ADAPTER_POWER, 0) / 1000).toFixed(1);
    $("vbusVal").textContent = d.VBUS_MV || "—";
    $("vbusUnit").textContent = "mV · " + adpW + "W";

    var effCeil = (num(d.DYN_CAP, 0) > 0 && d.DYN_CEILING) ? d.DYN_CEILING : (d.CURVE_CEILING || "—");
    $("capVal").textContent = (d.DYN_CAP || "0") + " / " + effCeil;
    var trText = (d.TIMER_COUNT || "0") + "/" + valOr(d.CFG_TIMER_RESET_MAX, 8);
    $("targetVal").textContent = d.LAST_TARGET_MA || "0";
    $("targetUnit").textContent = "mA · TR " + trText;

    // Preset Segmented Control & Curve
    var preset = d.CFG_TEMP_PRESET || "balanced";
    var btns = $("presetSeg").querySelectorAll(".seg-btn");
    for (var i = 0; i < btns.length; i++) {
      btns[i].classList.toggle("active", btns[i].getAttribute("data-preset") === preset);
    }
    $("curveCeilBadge").textContent = "当前温限 " + effCeil + " mA";
    renderCurveSvg(
      num(d.CFG_TEMP_DERATE_TLO, 410),
      num(d.CFG_TEMP_DERATE_TMID, 450),
      num(d.CFG_TEMP_DERATE_THI, 500),
      num(d.CFG_DERATE_I_STAR, 4877),
      num(d.CFG_DERATE_FLOOR_MA, 910),
      num(d.CFG_CAP_MAX, 12500),
      num(d.BATT_TEMP, 0),
      num(d.CFG_ENGAGE_MAX_TEMP, 500),
      num(d.CFG_ENGAGE_RESUME_TEMP, 480)
    );

    // Overview Switches
    setSwitch("ufcsSwitch", d.CFG_UFCS_ENABLE === "1");
    setSwitch("svoocCvSwitch", d.CFG_SVOOC_CV_ENABLE !== "0");
    setSwitch("svoocUnlockSwitch", d.CFG_SVOOC_CURVE_UNLOCK !== "0");
    setSwitch("timerResetSwitch", d.CFG_TIMER_RESET_ENABLE === "1");
    $("ufcsSwitch").disabled = (d.LCF_LOADED !== "1" || (d.LCF_ENABLE !== "Y" && d.CTL_PHASE !== "high_temp")) && d.CFG_UFCS_ENABLE === "1";

    // Service Summary
    var svcUp = num(d.SVC_PID, 0) > 0;
    var zwUp = num(d.ZW_PID, 0) > 0;
    var cwUp = num(d.CW_PID, 0) > 0;
    $("svcSummary").textContent =
      (svcUp ? "守护运行中" : "守护未运行") + " · " +
      (zwUp ? "控制器接管线程活跃" : (cwUp ? "Netlink 等待插电" : "控制器空闲"));

    // Diag Tab KPIs
    $("pidSvc").textContent = num(d.SVC_PID, 0) > 0 ? d.SVC_PID : "未运行";
    $("pidZw").textContent = num(d.ZW_PID, 0) > 0 ? d.ZW_PID : "未运行";
    $("pidWd").textContent = num(d.WD_PID, 0) > 0 ? d.WD_PID : "未运行";
    $("pidCw").textContent = num(d.CW_PID, 0) > 0 ? d.CW_PID : "空闲";
    $("lcfSeen").textContent = d.LCF_SEEN || "0";
    $("lcfForced").textContent = d.LCF_FORCED || "0";
    $("lcfNmissed").textContent = d.LCF_NMISSED || "0";
    $("battInfo").textContent = (d.BATT_SOH || "—") + "% · " + (d.BATT_RM || "—") + "/" + (d.BATT_FCC || "—") + " mAh";
    if ($("svoocCurrMax")) {
      $("svoocCurrMax").textContent = valOr(d.SVOOC_CURR_MA, "0") + " / " + valOr(d.SVOOC_MAX_MA, "0") + " mA";
    }
    if ($("svoocStatInfo")) {
      var ss = String(d.SVOOC_STAT || "").trim().split(/\s+/);
      var cdForced = ss.length > 1 ? ss[1] : "0";
      var crvForced = ss.length > 4 ? ss[4] : "0";
      $("svoocStatInfo").textContent = "soc0=" + valOr(d.SVOOC_CURVE_SOC0, "0") + "% · cd=" + cdForced + " crv=" + crvForced;
    }
    setSwitch("lcfEnableSwitch", d.LCF_ENABLE === "Y");
    setSwitch("lcfDebugSwitch", d.LCF_DEBUG === "Y");
    $("lcfEnableSwitch").disabled = d.LCF_LOADED !== "1";
    $("lcfDebugSwitch").disabled = d.LCF_LOADED !== "1";

    if (!state.dirty) {
      fillTuningForm(d);
    }
  }

  function fillHvFields(d) {
    if (!d) return;
    $("inSetpoint").value = valOr(d.CFG_SETPOINT, 4560);
    $("inPpsSetpoint").value = valOr(d.CFG_PPS_SETPOINT, 4480);
    $("inFvTarget").value = valOr(d.CFG_FV_TARGET, 4500);
    $("inWarnZone").value = valOr(d.CFG_WARN_ZONE, 4500);
    $("inStopZone").value = valOr(d.CFG_STOP_ZONE, 4530);
    $("inVoltMax").value = valOr(d.CFG_VOLT_MAX, 4565);
    $("inHardRed").value = valOr(d.CFG_HARD_RED, 4570);
    $("inFailsafe").value = valOr(d.CFG_FAILSAFE, 4575);
    $("inFsHold").value = valOr(d.CFG_FAILSAFE_HOLD_TICKS, 3);
    $("inFsRecover").value = valOr(d.CFG_FAILSAFE_RECOVER_MV, 4200);
  }

  function fillTuningForm(d) {
    var isCustom = d.CFG_TEMP_PRESET === "custom";
    $("customCurveDesc").textContent = isCustom
      ? "当前为自定义温控曲线，保存后立即生效（最高 50°C）"
      : "当前使用预设「" + d.CFG_TEMP_PRESET + "」；切到自定义即可修改";
    $("switchCustomBtn").hidden = isCustom;

    $("inTlo").value = (num(d.CFG_TEMP_DERATE_TLO, 410) / 10).toFixed(1);
    $("inTmid").value = (num(d.CFG_TEMP_DERATE_TMID, 450) / 10).toFixed(1);
    $("inThi").value = (num(d.CFG_TEMP_DERATE_THI, 500) / 10).toFixed(1);
    $("inIstar").value = valOr(d.CFG_DERATE_I_STAR, 4877);
    $("inFloor").value = valOr(d.CFG_DERATE_FLOOR_MA, 910);

    var curveInputs = $("customCurveFields").querySelectorAll("input");
    for (var i = 0; i < curveInputs.length; i++) curveInputs[i].disabled = !isCustom;

    $("inEngageMaxTemp").value = (num(d.CFG_ENGAGE_MAX_TEMP, 500) / 10).toFixed(1);
    $("inEngageResumeTemp").value = (num(d.CFG_ENGAGE_RESUME_TEMP, 480) / 10).toFixed(1);

    $("inCapMax").value = valOr(d.CFG_CAP_MAX, 12500);
    $("inPpsCapMax").value = valOr(d.CFG_PPS_CAP_MAX, 5000);
    $("inSocCv").value = valOr(d.CFG_SOC_CV_ONLY, 85);
    $("inVbatCv").value = valOr(d.CFG_VBAT_CV_ONLY, 4560);
    $("inMaxReengage").value = valOr(d.CFG_MAX_REENGAGE, 3);

    $("inSvoocInterval").value = valOr(d.CFG_SVOOC_PID_INTERVAL_MS, 6000);
    $("inSvoocStep").value = valOr(d.CFG_SVOOC_STEP_MA, 100);
    $("inSvoocMaxMa").value = valOr(d.CFG_SVOOC_MAX_MA, 9500);

    $("inTrInterval").value = valOr(d.CFG_TIMER_RESET_INTERVAL, 180);
    $("inTrSoc").value = valOr(d.CFG_TIMER_RESET_SOC, 80);
    $("inTrMax").value = valOr(d.CFG_TIMER_RESET_MAX, 8);
    $("inTrPulse").value = valOr(d.CFG_TIMER_RESET_PULSE_MS, 2000);
    $("inTrMargin").value = valOr(d.CFG_TIMER_RESET_VBAT_MARGIN, 50);

    $("inKp").value = valOr(d.CFG_KP, 2);
    $("inKi").value = valOr(d.CFG_KI, 1);
    $("inKd").value = valOr(d.CFG_KD, 6);
    $("inTermCurr").value = valOr(d.CFG_TERM_CURR, 1100);
    $("inTermSoc").value = valOr(d.CFG_TERM_SOC, 100);
    $("inTermCount").value = valOr(d.CFG_TERM_COUNT, 3);
    $("inGaugeRate").value = valOr(d.CFG_GAUGE_RATE, 1000);
    $("inVotableDiv").value = valOr(d.CFG_VOTABLE_DIV, 1);

    fillHvFields(d);
    setDirty(false);
  }

  function setDirty(on) {
    state.dirty = !!on;
    $("saveBar").classList.toggle("dirty", !!on);
    $("dirtyText").textContent = on ? "有未保存的参数更改" : "参数已同步";
    $("discardBtn").disabled = !on;
    $("saveConfBtn").disabled = !on;
  }

  async function loadStatus() {
    if (polling) return;
    polling = true;
    try {
      var res = await execAsync(sh("status"));
      var kv = parseKV(res.out);
      if (kv.RESULT === "ok") {
        renderStatus(kv);
      } else {
        $("phasePill").className = "status-pill offline";
        $("phaseText").textContent = hasKsu() ? "读取失败" : "预览模式";
        renderNotices({});
      }
    } finally {
      polling = false;
    }
  }

  async function applyConfPairs(pairs, opts) {
    opts = opts || {};
    if (!opts.quiet) setBusy(true);
    try {
      var res = await execAsync(sh("set_conf " + pairs.join(" ")));
      var kv = parseKV(res.out);
      if (kv.RESULT === "ok") {
        if (kv.REPLUG_REQUIRED === "1") {
          toast("已保存；请物理拔插充电器切换协议");
        } else {
          toast("配置已应用并生效");
        }
        if (!opts.keepDirty) setDirty(false);
        await loadStatus();
        return true;
      } else {
        var code = kv.CODE || res.err;
        var baseErr = ERR_MAP[code] || ("保存失败: " + code);
        toast(kv.DETAIL ? (baseErr + " (" + kv.DETAIL + ")") : baseErr);
        if (opts.revertOnFail) await loadStatus();
        return false;
      }
    } finally {
      if (!opts.quiet) setBusy(false);
    }
  }

  function renderNodesFromLines(lines) {
    var host = $("nodesList");
    var mmiVal = null;
    var favs = [];
    var effMap = {};
    for (var i = 0; i < lines.length; i++) {
      var line = lines[i];
      if (line.indexOf("MMI=") === 0) {
        mmiVal = line.slice(4);
      } else if (line.indexOf("FAV=") === 0) {
        var p = line.slice(4).split("|");
        favs.push({ name: p[0], fa: p[1], fv: p[2] });
      } else if (line.indexOf("EFF=") === 0) {
        var ep = line.slice(4).split("|");
        effMap[ep[0]] = ep[1] || "NA";
      }
    }
    host.textContent = "";
    function appendNodeRow(name, isForced, metaPrefix, metaBold, metaSuffix) {
      var row = document.createElement("div");
      row.className = "node-item" + (isForced ? " forced" : "");
      var nEl = document.createElement("span");
      nEl.className = "node-name";
      nEl.textContent = name;
      var mEl = document.createElement("span");
      mEl.className = "node-meta";
      mEl.appendChild(document.createTextNode(metaPrefix));
      var bEl = document.createElement("b");
      bEl.textContent = metaBold;
      mEl.appendChild(bEl);
      if (metaSuffix) mEl.appendChild(document.createTextNode(metaSuffix));
      row.appendChild(nEl);
      row.appendChild(mEl);
      host.appendChild(row);
    }
    if (mmiVal !== null) {
      appendNodeRow("mmi_charging_enable", mmiVal === "0", "当前 ", mmiVal, "");
    }
    for (var j = 0; j < favs.length; j++) {
      var n = favs[j];
      var eff = effMap[n.name] || "NA";
      appendNodeRow(n.name, n.fa === "1", "force=", n.fa + ":" + n.fv, " · eff=" + eff);
    }
    if (!host.childNodes.length) {
      var empty = document.createElement("div");
      empty.className = "empty-tip";
      empty.textContent = "未能读取节点信息";
      host.appendChild(empty);
    }
  }

  function renderCsvSelectFromLines(lines) {
    var csvLines = [];
    for (var i = 0; i < lines.length; i++) {
      if (lines[i].indexOf("CSV=") === 0) csvLines.push(lines[i]);
    }
    var key = csvLines.join("\n");
    var sel = $("csvSelect");
    var prevVal = sel.value;
    if (key === lastCsvListKey && sel.options.length > 0) return prevVal;
    lastCsvListKey = key;

    sel.textContent = "";
    for (var j = 0; j < csvLines.length; j++) {
      var parts = csvLines[j].slice(4).split("|");
      var opt = document.createElement("option");
      opt.value = parts[0];
      opt.textContent = parts[0] + " (" + (parts[1] || 0) + " 行)";
      sel.appendChild(opt);
    }
    if (csvLines.length > 0) {
      if (prevVal) {
        for (var k = 0; k < sel.options.length; k++) {
          if (sel.options[k].value === prevVal) { sel.value = prevVal; break; }
        }
      }
      return sel.value;
    }
    var emptyOpt = document.createElement("option");
    emptyOpt.value = "";
    emptyOpt.textContent = "暂无充电 CSV 记录";
    sel.appendChild(emptyOpt);
    state.csvDetail = null;
    $("csvSvg").innerHTML = "";
    return "";
  }

  async function loadDiag(includeCsvChart) {
    var res = await execAsync(sh("diag"));
    var raw = String(res.out || "");
    var split = raw.split(/\r?\n---BEGIN---\r?\n/);
    var headLines = split[0].split(/\r?\n/);
    renderNodesFromLines(headLines);
    var firstCsv = renderCsvSelectFromLines(headLines);
    state.rawLogs = split.length > 1 ? split.slice(1).join("\n---BEGIN---\n") : "(暂无日志)";
    renderLogs();
    if (includeCsvChart && firstCsv) {
      await loadCsvData(firstCsv);
    }
  }

  async function loadNodes() {
    var res = await execAsync(sh("nodes"));
    renderNodesFromLines(String(res.out || "").split(/\r?\n/));
  }

  async function loadLogs() {
    var res = await execAsync(sh("logs 120"));
    var kv = parseKV(res.out);
    state.rawLogs = kv._BODY || "(暂无日志)";
    renderLogs();
  }

  function renderLogs() {
    var lines = String(state.rawLogs || "").split(/\r?\n/);
    var f = state.logFilter;
    var filtered = [];
    for (var i = 0; i < lines.length; i++) {
      var l = lines[i];
      if (!l) continue;
      if (f === "events") {
        if (/ENGAGE|CAP |CV_ONLY|HIGH_TEMP_RELEASE|HIGH_TEMP_HOLD|HIGH_TEMP_RESUME|SVOOC_|TIMER_RESET|TERMINATE|PROTO_SWITCH|UFCS_ENABLE|start /.test(l)) filtered.push(l);
      } else if (f === "warn") {
        if (/FAILSAFE|HARD_RED|EMERG|BUS_DROP|HIGH_TEMP_RELEASE|HIGH_TEMP_HOLD|FAIL|ERROR|MISSING|REPLUG|RELEASE_ALL|CLEANUP/.test(l)) filtered.push(l);
      } else {
        filtered.push(l);
      }
    }
    $("logPre").textContent = filtered.length ? filtered.join("\n") : "(当前过滤条件下无日志)";
  }

  function pad2(n) {
    return n < 10 ? "0" + n : String(n);
  }

  function fmtClock(tsSec, withDate) {
    var t = Number(tsSec);
    if (!isFinite(t) || t <= 0) return "—";
    if (t < 1000000000) return fmtDuration(Math.round(t));
    var d = new Date(t * 1000);
    if (isNaN(d.getTime())) return "—";
    var hm = pad2(d.getHours()) + ":" + pad2(d.getMinutes()) + ":" + pad2(d.getSeconds());
    return withDate ? (pad2(d.getMonth() + 1) + "-" + pad2(d.getDate()) + " " + hm) : hm;
  }

  function fmtDuration(sec) {
    var s = Math.max(0, Math.round(Number(sec) || 0));
    var h = Math.floor(s / 3600);
    var m = Math.floor((s % 3600) / 60);
    var r = s % 60;
    if (h > 0) return h + "h " + pad2(m) + "m";
    if (m > 0) return m + "m " + pad2(r) + "s";
    return r + "s";
  }

  function parseCsvPoints(rows) {
    var out = [];
    for (var i = 0; i < rows.length; i++) {
      var c = rows[i].split(",");
      var vb = num(c[2], 0);
      var ib = Math.abs(num(c[3], 0));
      out.push({
        ts: num(c[0], 0),
        soc: num(c[1], 0),
        vbat: vb,
        ibat: ib,
        temp: num(c[4], 0) / 10,
        vbus: num(c[5], 0),
        chgtype: String(c[6] || "").trim(),
        target: num(c[7], 0),
        note: c.length > 8 ? c.slice(8).join(",").trim() : "",
        power: (2 * vb * ib) / 1000000
      });
    }
    return out;
  }

  function getSeriesVal(pt, key) {
    if (key === "power") return pt.power;
    if (key === "current") return pt.ibat;
    if (key === "temp") return pt.temp;
    if (key === "soc") return pt.soc;
    return pt.vbat / 1000;
  }

  function calcSeriesDomain(points, key, kv) {
    var minV = Infinity, maxV = -Infinity, minIdx = 0, maxIdx = 0;
    for (var i = 0; i < points.length; i++) {
      var val = getSeriesVal(points[i], key);
      if (val < minV) { minV = val; minIdx = i; }
      if (val > maxV) { maxV = val; maxIdx = i; }
    }
    if (!isFinite(minV)) return { lo: 0, hi: 1, min: 0, max: 0, minIdx: 0, maxIdx: 0 };
    var domMin = minV, domMax = maxV;
    if (key === "power") {
      domMin = Math.min(domMin, num(kv.MIN_W, domMin));
      domMax = Math.max(domMax, num(kv.PEAK_W, domMax));
      return { lo: 0, hi: Math.max(10, domMax * 1.08), min: minV, max: maxV, minIdx: minIdx, maxIdx: maxIdx };
    }
    if (key === "current") {
      domMin = Math.min(domMin, num(kv.MIN_MA, domMin));
      domMax = Math.max(domMax, num(kv.PEAK_MA, domMax));
      return { lo: 0, hi: Math.max(500, domMax * 1.08), min: minV, max: maxV, minIdx: minIdx, maxIdx: maxIdx };
    }
    if (key === "temp") {
      domMin = Math.min(domMin, num(kv.MIN_T, domMin));
      domMax = Math.max(domMax, num(kv.PEAK_T, domMax));
      var tPad = Math.max(1.5, (domMax - domMin) * 0.16);
      return {
        lo: Math.floor((domMin - tPad) * 10) / 10,
        hi: Math.ceil((domMax + tPad) * 10) / 10,
        min: minV, max: maxV, minIdx: minIdx, maxIdx: maxIdx
      };
    }
    if (key === "soc") {
      var sLo = Math.max(0, Math.floor((domMin - 3) / 5) * 5);
      var sHi = Math.min(100, Math.ceil((domMax + 3) / 5) * 5);
      if (sHi - sLo < 10) { sLo = Math.max(0, sLo - 5); sHi = Math.min(100, sHi + 5); }
      return { lo: sLo, hi: sHi > sLo ? sHi : sLo + 10, min: minV, max: maxV, minIdx: minIdx, maxIdx: maxIdx };
    }
    domMin = Math.min(domMin, num(kv.MIN_VBAT_MV, domMin * 1000) / 1000);
    domMax = Math.max(domMax, num(kv.MAX_VBAT_MV, domMax * 1000) / 1000);
    var vPad = Math.max(0.03, (domMax - domMin) * 0.16);
    var vLo = Math.max(2.5, Math.floor((domMin - vPad) * 100) / 100);
    var vHi = Math.min(4.7, Math.ceil((domMax + vPad) * 100) / 100);
    return { lo: vLo, hi: vHi > vLo ? vHi : vLo + 0.1, min: minV, max: maxV, minIdx: minIdx, maxIdx: maxIdx };
  }

  function createKvCell(label, valueText, subText) {
    var cell = document.createElement("div");
    cell.className = "kv-cell";
    var sp = document.createElement("span");
    sp.textContent = label;
    var b = document.createElement("b");
    b.textContent = valueText;
    cell.appendChild(sp);
    cell.appendChild(b);
    if (subText) {
      var sm = document.createElement("small");
      sm.textContent = subText;
      cell.appendChild(sm);
    }
    return cell;
  }

  function renderCsvDetailKpis(kv, points) {
    var grid = $("csvDetailGrid");
    if (!grid) return;
    grid.textContent = "";
    var proto = PROTO_MAP[kv.PROTO] || (kv.PROTO || "—");
    var durS = num(kv.DURATION_S, 0);
    var startSoc = num(kv.START_SOC, points.length ? points[0].soc : 0);
    var endSoc = num(kv.END_SOC, points.length ? points[points.length - 1].soc : 0);
    var dSoc = endSoc - startSoc;
    var ah = num(kv.CHARGE_AH, 0).toFixed(3);
    var wh = num(kv.CHARGE_WH, 0).toFixed(2);
    var minV = (num(kv.MIN_VBAT_MV, 0) / 1000).toFixed(3);
    var maxV = (num(kv.MAX_VBAT_MV, 0) / 1000).toFixed(3);
    var peakVbus = (num(kv.PEAK_VBUS_MV, 0) / 1000).toFixed(1);
    var fccRaw = kv.EST_FCC_AH || "NA";
    var fccVal = fccRaw !== "NA" ? ("~" + fccRaw + " Ah") : "不足以估算";
    var cvSocRaw = kv.CV_ONLY_SOC || "NA";
    var cvText = cvSocRaw !== "NA" ? (cvSocRaw + "% 触发") : "未触发";

    grid.appendChild(createKvCell("充电耗时 · 协议", fmtDuration(durS) + " · " + proto, "有效样本 " + valOr(kv.ROWS, points.length) + " 点"));
    grid.appendChild(createKvCell("SOC 变化", startSoc + "% → " + endSoc + "%", "净充入 " + (dSoc >= 0 ? "+" : "") + dSoc + "%"));
    grid.appendChild(createKvCell("估算充入电量", ah + " Ah", wh + " Wh (梯形积分)"));
    grid.appendChild(createKvCell("峰值功率 / 电流", valOr(kv.PEAK_W, "0.0") + " W · " + valOr(kv.PEAK_MA, "0") + " mA", "最低 " + valOr(kv.MIN_W, "0.0") + " W · " + valOr(kv.MIN_MA, "0") + " mA"));
    grid.appendChild(createKvCell("温区与电压区间", valOr(kv.MIN_T, "0.0") + "~" + valOr(kv.PEAK_T, "0.0") + " °C", minV + "~" + maxV + "V · VBUS≤" + peakVbus + "V"));
    grid.appendChild(createKvCell("等效容量与事件", fccVal, "保护 " + valOr(kv.PROTECT_HITS, 0) + " · TR " + valOr(kv.TIMER_DONE, 0) + " · CV " + cvText));
  }

  function renderCsvDetailReadout() {
    var box = $("csvDetailReadout");
    if (!box) return;
    var detail = state.csvDetail;
    box.textContent = "";
    if (!detail || !detail.points.length || state.csvScrubIdx === null || state.csvScrubIdx < 0 || state.csvScrubIdx >= detail.points.length) {
      box.classList.remove("active");
      box.textContent = "触摸图表查看详细数据";
      return;
    }
    var pt = detail.points[state.csvScrubIdx];
    box.classList.add("active");
    var top = document.createElement("div");
    top.className = "readout-top";
    var timeEl = document.createElement("span");
    timeEl.textContent = fmtClock(pt.ts, false) + " · SOC " + pt.soc + "% · " + (PROTO_MAP[pt.chgtype] || (pt.chgtype || "—"));
    top.appendChild(timeEl);
    if (pt.note) {
      var noteEl = document.createElement("span");
      noteEl.className = "readout-note";
      noteEl.textContent = pt.note;
      top.appendChild(noteEl);
    }
    var metrics = document.createElement("div");
    metrics.className = "readout-metrics";
    var pairs = [
      ["功率", pt.power.toFixed(1) + "W"],
      ["电流", pt.ibat + "mA"],
      ["单芯", (pt.vbat / 1000).toFixed(3) + "V"],
      ["温度", pt.temp.toFixed(1) + "°C"],
      ["VBUS", (pt.vbus / 1000).toFixed(2) + "V"],
      ["目标", pt.target + "mA"]
    ];
    for (var i = 0; i < pairs.length; i++) {
      var wrap = document.createElement("span");
      wrap.appendChild(document.createTextNode(pairs[i][0] + " "));
      var b = document.createElement("b");
      b.textContent = pairs[i][1];
      wrap.appendChild(b);
      metrics.appendChild(wrap);
    }
    box.appendChild(top);
    box.appendChild(metrics);
  }

  function updateCsvScrubVisual() {
    renderCsvDetailReadout();
    var grp = $("csvScrubGroup");
    if (!grp) return;
    if (!csvDetailPlot || state.csvScrubIdx === null || state.csvScrubIdx < 0 || state.csvScrubIdx >= csvDetailPlot.pts.length) {
      grp.innerHTML = "";
      return;
    }
    var entry = csvDetailPlot.pts[state.csvScrubIdx];
    var parts = [
      '<line x1="' + entry.x.toFixed(1) + '" y1="' + csvDetailPlot.padT + '" x2="' + entry.x.toFixed(1) + '" y2="' + (csvDetailPlot.H - csvDetailPlot.padB) + '" stroke="var(--mx-text-muted)" stroke-width="1.2" stroke-dasharray="3 2"/>'
    ];
    for (var i = 0; i < csvDetailPlot.active.length; i++) {
      var s = csvDetailPlot.active[i];
      var cy = entry.ys[s.key];
      parts.push('<circle cx="' + entry.x.toFixed(1) + '" cy="' + cy.toFixed(1) + '" r="3.8" fill="' + s.color + '" stroke="var(--mx-surface)" stroke-width="1.6"/>');
    }
    grp.innerHTML = parts.join("");
  }

  function renderCsvDetailChart() {
    var svg = $("csvDetailSvg");
    if (!svg) return;
    var detail = state.csvDetail;
    var points = detail ? detail.points : [];
    var kv = detail ? detail.kv : {};
    if (!points.length) {
      csvDetailPlot = null;
      svg.innerHTML = '<text x="180" y="102" text-anchor="middle" fill="var(--mx-text-muted)" font-size="12">该会话暂无有效采样点</text>';
      updateCsvScrubVisual();
      return;
    }
    var active = [];
    for (var si = 0; si < CSV_SERIES_META.length; si++) {
      if (state.csvSeries[CSV_SERIES_META[si].key]) active.push(CSV_SERIES_META[si]);
    }
    if (!active.length) active.push(CSV_SERIES_META[0]);

    var W = 360, H = 198, padL = 36, padR = 36, padT = 18, padB = 22;
    var plotW = W - padL - padR;
    var plotH = H - padT - padB;

    var domains = {};
    for (var di = 0; di < active.length; di++) {
      domains[active[di].key] = calcSeriesDomain(points, active[di].key, kv);
    }

    var t0 = points[0].ts;
    var t1 = points[points.length - 1].ts;
    var useTs = points.length > 1 && t1 > t0 && t0 > 0;
    var plotPts = [];
    var polyCoords = {};
    for (var ak = 0; ak < active.length; ak++) polyCoords[active[ak].key] = [];

    for (var pi = 0; pi < points.length; pi++) {
      var pt = points[pi];
      var ratioX = points.length === 1 ? 0.5 : (useTs ? ((pt.ts - t0) / (t1 - t0)) : (pi / (points.length - 1)));
      ratioX = Math.max(0, Math.min(1, ratioX));
      var x = padL + ratioX * plotW;
      var ys = {};
      for (var aj = 0; aj < active.length; aj++) {
        var meta = active[aj];
        var dom = domains[meta.key];
        var val = getSeriesVal(pt, meta.key);
        var ry = (val - dom.lo) / (dom.hi - dom.lo || 1);
        ry = Math.max(0, Math.min(1, ry));
        var y = H - padB - ry * plotH;
        ys[meta.key] = y;
        polyCoords[meta.key].push(x.toFixed(1) + "," + y.toFixed(1));
      }
      plotPts.push({ x: x, ys: ys });
    }
    csvDetailPlot = { W: W, H: H, padL: padL, padR: padR, padT: padT, padB: padB, active: active, pts: plotPts };

    var html = [];
    // Horizontal dashed grid
    for (var g = 0; g <= 3; g++) {
      var gy = padT + (g / 3) * plotH;
      var dash = g < 3 ? ' stroke-dasharray="3 3"' : "";
      html.push('<line x1="' + padL + '" y1="' + gy.toFixed(1) + '" x2="' + (W - padR) + '" y2="' + gy.toFixed(1) + '" stroke="var(--mx-divider)" stroke-width="1"' + dash + '/>');
    }

    // Left axis labels (primary series)
    var leftMeta = active[0];
    var leftDom = domains[leftMeta.key];
    html.push('<text x="' + (padL - 4) + '" y="' + (padT + 4) + '" text-anchor="end" fill="' + leftMeta.color + '" font-size="9.5" font-weight="600">' + leftDom.hi.toFixed(leftMeta.dec === 3 ? 2 : 0) + leftMeta.unit + '</text>');
    html.push('<text x="' + (padL - 4) + '" y="' + (H - padB) + '" text-anchor="end" fill="' + leftMeta.color + '" font-size="9.5">' + leftDom.lo.toFixed(leftMeta.dec === 3 ? 2 : 0) + '</text>');

    // Right axis labels (secondary series if >=2 active)
    if (active.length > 1) {
      var rightMeta = active[1];
      var rightDom = domains[rightMeta.key];
      html.push('<text x="' + (W - padR + 4) + '" y="' + (padT + 4) + '" text-anchor="start" fill="' + rightMeta.color + '" font-size="9.5" font-weight="600">' + rightDom.hi.toFixed(rightMeta.dec === 3 ? 2 : 0) + rightMeta.unit + '</text>');
      html.push('<text x="' + (W - padR + 4) + '" y="' + (H - padB) + '" text-anchor="start" fill="' + rightMeta.color + '" font-size="9.5">' + rightDom.lo.toFixed(rightMeta.dec === 3 ? 2 : 0) + '</text>');
    }

    // X-axis clock ticks
    html.push('<text x="' + padL + '" y="' + (H - 5) + '" text-anchor="start" fill="var(--mx-text-muted)" font-size="9.5">' + fmtClock(t0, false).slice(0, 5) + '</text>');
    if (points.length > 2) {
      var midTs = useTs ? (t0 + (t1 - t0) * 0.5) : points[Math.floor(points.length / 2)].ts;
      html.push('<text x="' + (padL + plotW / 2).toFixed(1) + '" y="' + (H - 5) + '" text-anchor="middle" fill="var(--mx-text-muted)" font-size="9.5">' + fmtClock(midTs, false).slice(0, 5) + '</text>');
    }
    html.push('<text x="' + (W - padR) + '" y="' + (H - 5) + '" text-anchor="end" fill="var(--mx-text-muted)" font-size="9.5">' + fmtClock(t1, false).slice(0, 5) + '</text>');

    // Series polylines (reverse order so primary draws on top)
    for (var pl = active.length - 1; pl >= 0; pl--) {
      var sm = active[pl];
      html.push('<polyline points="' + polyCoords[sm.key].join(" ") + '" fill="none" stroke="' + sm.color + '" stroke-width="2" stroke-linejoin="round" stroke-linecap="round"/>');
    }

    // Peak & trough annotations on primary series (+ peak temp if active and non-primary)
    function pushExtremumTag(idx, metaObj, labelPrefix) {
      var px = plotPts[idx].x;
      var py = plotPts[idx].ys[metaObj.key];
      var valText = labelPrefix + getSeriesVal(points[idx], metaObj.key).toFixed(metaObj.dec) + metaObj.unit;
      var lx = Math.max(padL + 26, Math.min(W - padR - 26, px));
      var ly = py > padT + 14 ? (py - 6) : (py + 12);
      html.push('<circle cx="' + px.toFixed(1) + '" cy="' + py.toFixed(1) + '" r="3" fill="' + metaObj.color + '" stroke="var(--mx-surface)" stroke-width="1.2"/>');
      html.push('<text x="' + lx.toFixed(1) + '" y="' + ly.toFixed(1) + '" text-anchor="middle" fill="' + metaObj.color + '" font-size="9.5" font-weight="700">' + valText + '</text>');
    }
    pushExtremumTag(leftDom.maxIdx, leftMeta, "峰 ");
    if (leftDom.min < leftDom.max && Math.abs(plotPts[leftDom.maxIdx].x - plotPts[leftDom.minIdx].x) > 48) {
      pushExtremumTag(leftDom.minIdx, leftMeta, "谷 ");
    }
    if (leftMeta.key !== "temp" && state.csvSeries.temp && domains.temp) {
      var tIdx = domains.temp.maxIdx;
      if (Math.abs(plotPts[tIdx].x - plotPts[leftDom.maxIdx].x) > 36) {
        pushExtremumTag(tIdx, CSV_SERIES_META[2], "");
      }
    }

    html.push('<g id="csvScrubGroup"></g>');
    svg.innerHTML = html.join("");
    updateCsvScrubVisual();
  }

  function syncSeriesChipsUi() {
    var bar = $("csvSeriesBar");
    if (!bar) return;
    var btns = bar.querySelectorAll(".series-chip");
    for (var i = 0; i < btns.length; i++) {
      var k = btns[i].getAttribute("data-series");
      btns[i].classList.toggle("active", !!state.csvSeries[k]);
    }
  }

  function openCsvModal() {
    var detail = state.csvDetail;
    if (!detail) {
      toast("暂无可分析的 CSV 会话");
      return;
    }
    var kv = detail.kv || {};
    var proto = PROTO_MAP[kv.PROTO] || (kv.PROTO || "—");
    var sClock = fmtClock(kv.START_TS, true);
    var eClock = fmtClock(kv.END_TS, false);
    $("csvModalKicker").textContent = "会话分析 · " + proto;
    $("csvModalTitle").textContent = (sClock !== "—" ? (sClock + " ~ " + eClock) : detail.file);
    $("csvModalSub").textContent = valOr(kv.ROWS, detail.points.length) + " 采样点 · 时长 " + fmtDuration(num(kv.DURATION_S, 0)) + " · " + detail.file;
    state.csvScrubIdx = null;
    syncSeriesChipsUi();
    renderCsvDetailKpis(kv, detail.points);
    renderCsvDetailChart();
    $("csvModalBackdrop").hidden = false;
  }

  function closeCsvModal() {
    var bd = $("csvModalBackdrop");
    if (bd) bd.hidden = true;
    csvScrubbing = false;
  }

  function scrubCsvAtClientX(clientX) {
    if (!csvDetailPlot || !csvDetailPlot.pts.length) return;
    var svg = $("csvDetailSvg");
    if (!svg) return;
    var rect = svg.getBoundingClientRect();
    if (!rect.width) return;
    var svgX = ((clientX - rect.left) / rect.width) * csvDetailPlot.W;
    var bestIdx = 0;
    var bestDist = Infinity;
    for (var i = 0; i < csvDetailPlot.pts.length; i++) {
      var d = Math.abs(csvDetailPlot.pts[i].x - svgX);
      if (d < bestDist) {
        bestDist = d;
        bestIdx = i;
      }
    }
    if (state.csvScrubIdx !== bestIdx) {
      state.csvScrubIdx = bestIdx;
      updateCsvScrubVisual();
    }
  }

  async function loadCsvData(filename) {
    if (!filename) return;
    var res = await execAsync(sh("csv_read " + filename));
    var kv = parseKV(res.out);
    if (kv.RESULT !== "ok") return;

    var protoLabel = PROTO_MAP[kv.PROTO] || (kv.PROTO || "—");
    var statsHost = $("csvStats");
    statsHost.textContent = "";
    var statItems = [
      "点数 " + (kv.ROWS || 0),
      "峰值 " + (kv.PEAK_W || 0) + "W",
      "峰温 " + (kv.PEAK_T || 0) + "°C",
      protoLabel + " · TR " + (kv.TIMER_DONE || 0)
    ];
    for (var sIdx = 0; sIdx < statItems.length; sIdx++) {
      var sp = document.createElement("span");
      sp.textContent = statItems[sIdx];
      statsHost.appendChild(sp);
    }

    var rows = String(kv._BODY || "").trim().split(/\r?\n/).filter(Boolean);
    var points = parseCsvPoints(rows);
    state.csvDetail = { file: filename, kv: kv, points: points };
    renderCsvChart(points);
    var modal = $("csvModalBackdrop");
    if (modal && !modal.hidden) {
      openCsvModal();
    }
  }

  function renderCsvChart(points) {
    var svg = $("csvSvg");
    if (!points.length) {
      svg.innerHTML = '<text x="170" y="78" text-anchor="middle" fill="var(--mx-text-muted)" font-size="12">该会话暂无有效采样点</text>';
      return;
    }
    var W = 340, H = 150, padL = 8, padR = 8, padT = 10, padB = 14;
    var pwrs = [], vbats = [], temps = [];
    for (var i = 0; i < points.length; i++) {
      pwrs.push(points[i].power);
      vbats.push(points[i].vbat / 1000);
      temps.push(points[i].temp);
    }
    var maxP = Math.max(10, Math.max.apply(null, pwrs) * 1.1);
    var minV = 3.2, maxV = 4.65;
    var minT = 20, maxT = 60;

    function mkLine(arr, lo, hi, color) {
      var pts = [];
      for (var j = 0; j < arr.length; j++) {
        var x = padL + (arr.length === 1 ? 0.5 : j / (arr.length - 1)) * (W - padL - padR);
        var ratio = (arr[j] - lo) / (hi - lo || 1);
        ratio = Math.max(0, Math.min(1, ratio));
        var y = H - padB - ratio * (H - padT - padB);
        pts.push(x.toFixed(1) + "," + y.toFixed(1));
      }
      return '<polyline points="' + pts.join(" ") + '" fill="none" stroke="' + color + '" stroke-width="2" stroke-linejoin="round" stroke-linecap="round"/>';
    }

    svg.innerHTML =
      '<line x1="' + padL + '" y1="' + (H - padB) + '" x2="' + (W - padR) + '" y2="' + (H - padB) + '" stroke="var(--mx-divider)" stroke-width="1"/>' +
      mkLine(vbats, minV, maxV, "var(--mx-green)") +
      mkLine(temps, minT, maxT, "var(--mx-amber)") +
      mkLine(pwrs, 0, maxP, "var(--mx-primary)");
  }

  function switchTab(tab) {
    if (state.tab === tab) return;
    state.tab = tab;
    var panels = document.querySelectorAll(".tab-panel");
    for (var i = 0; i < panels.length; i++) {
      panels[i].classList.toggle("active", panels[i].id === "tab-" + tab);
    }
    var navs = document.querySelectorAll(".nav-item");
    for (var j = 0; j < navs.length; j++) {
      navs[j].classList.toggle("active", navs[j].getAttribute("data-tab") === tab);
    }
    if (tab === "diag") {
      var needChart = !state.csvLoaded;
      state.csvLoaded = true;
      requestAnimationFrame(function () {
        setTimeout(function () { loadDiag(needChart); }, 0);
      });
    }
  }

  function initTheme() {
    var saved = "";
    try { saved = localStorage.getItem("zwcv2_theme") || ""; } catch (e) {}
    if (saved === "light" || saved === "dark") {
      document.documentElement.setAttribute("data-theme", saved);
    }
    $("themeBtn").addEventListener("click", function () {
      var cur = document.documentElement.getAttribute("data-theme");
      if (!cur) {
        cur = window.matchMedia && window.matchMedia("(prefers-color-scheme: dark)").matches ? "dark" : "light";
      }
      var next = cur === "dark" ? "light" : "dark";
      document.documentElement.setAttribute("data-theme", next);
      try { localStorage.setItem("zwcv2_theme", next); } catch (e) {}
      toast(next === "dark" ? "已切换暗色主题" : "已切换亮色主题");
    });
  }

  function bindEvents() {
    // Bottom nav
    var navs = document.querySelectorAll(".nav-item");
    for (var i = 0; i < navs.length; i++) {
      navs[i].addEventListener("click", function () {
        switchTab(this.getAttribute("data-tab"));
      });
    }

    $("refreshBtn").addEventListener("click", function () {
      loadStatus();
      if (state.tab === "diag") { loadDiag(true); }
      toast("已刷新");
    });

    // Preset Segmented Control (optimistic UI for zero scroll/tap lag)
    var segs = $("presetSeg").querySelectorAll(".seg-btn");
    for (var s = 0; s < segs.length; s++) {
      segs[s].addEventListener("click", function () {
        var preset = this.getAttribute("data-preset");
        if (preset === "custom") {
          applyConfPairs(["TEMP_PRESET=custom"]).then(function (ok) {
            if (ok) switchTab("tuning");
          });
          return;
        }
        // Optimistic update immediately
        for (var b = 0; b < segs.length; b++) {
          segs[b].classList.toggle("active", segs[b].getAttribute("data-preset") === preset);
        }
        var pDef = PRESETS[preset];
        if (pDef && state.status) {
          state.status.CFG_TEMP_PRESET = preset;
          state.status.CFG_TEMP_DERATE_TLO = String(pDef.tlo);
          state.status.CFG_TEMP_DERATE_TMID = String(pDef.tmid);
          state.status.CFG_TEMP_DERATE_THI = String(pDef.thi);
          state.status.CFG_DERATE_I_STAR = String(pDef.istar);
          state.status.CFG_DERATE_FLOOR_MA = String(pDef.floor);
          renderCurveSvg(
            pDef.tlo, pDef.tmid, pDef.thi, pDef.istar, pDef.floor,
            num(state.status.CFG_CAP_MAX, 12500),
            num(state.status.BATT_TEMP, 0),
            num(state.status.CFG_ENGAGE_MAX_TEMP, 500),
            num(state.status.CFG_ENGAGE_RESUME_TEMP, 480)
          );
        }
        applyConfPairs(["TEMP_PRESET=" + preset], { quiet: true, revertOnFail: true, keepDirty: true });
      });
    }

    $("switchCustomBtn").addEventListener("click", function () {
      applyConfPairs(["TEMP_PRESET=custom"], { keepDirty: state.dirty }).then(function (ok) {
        if (ok && state.status) {
          state.status.CFG_TEMP_PRESET = "custom";
          var curveInputs = $("customCurveFields").querySelectorAll("input");
          for (var i = 0; i < curveInputs.length; i++) curveInputs[i].disabled = false;
          $("switchCustomBtn").hidden = true;
          $("customCurveDesc").textContent = "当前为自定义温控曲线，保存后立即生效（最高 50°C）";
        }
      });
    });

    // Overview Switches (optimistic UI, isolated from Tab 2 dirty state)
    $("ufcsSwitch").addEventListener("click", function () {
      if (!state.status) return;
      var next = state.status.CFG_UFCS_ENABLE === "1" ? "0" : "1";
      setSwitch("ufcsSwitch", next === "1");
      state.status.CFG_UFCS_ENABLE = next;
      applyConfPairs(["UFCS_ENABLE=" + next], { quiet: true, revertOnFail: true, keepDirty: true });
    });

    $("svoocCvSwitch").addEventListener("click", function () {
      if (!state.status) return;
      var next = state.status.CFG_SVOOC_CV_ENABLE === "0" ? "1" : "0";
      setSwitch("svoocCvSwitch", next === "1");
      state.status.CFG_SVOOC_CV_ENABLE = next;
      applyConfPairs(["SVOOC_CV_ENABLE=" + next], { quiet: true, revertOnFail: true, keepDirty: true });
    });

    $("svoocUnlockSwitch").addEventListener("click", function () {
      if (!state.status) return;
      var next = state.status.CFG_SVOOC_CURVE_UNLOCK === "0" ? "1" : "0";
      setSwitch("svoocUnlockSwitch", next === "1");
      state.status.CFG_SVOOC_CURVE_UNLOCK = next;
      applyConfPairs(["SVOOC_CURVE_UNLOCK=" + next], { quiet: true, revertOnFail: true, keepDirty: true });
    });

    $("timerResetSwitch").addEventListener("click", function () {
      if (!state.status) return;
      var next = state.status.CFG_TIMER_RESET_ENABLE === "1" ? "0" : "1";
      setSwitch("timerResetSwitch", next === "1");
      state.status.CFG_TIMER_RESET_ENABLE = next;
      applyConfPairs(["TIMER_RESET_ENABLE=" + next], { quiet: true, revertOnFail: true, keepDirty: true });
    });

    // Service actions
    $("restartSvcBtn").addEventListener("click", function () {
      openModal("重启控制服务", "将停止当前控制器并清理 12 个强控节点后拉起 service.sh（开机缓冲约 25 秒）。是否继续？", async function () {
        setBusy(true);
        try {
          await execAsync(sh("restart_service"));
          toast("服务已重启，约 25 秒后重新接入监听");
          setTimeout(loadStatus, 1500);
        } finally { setBusy(false); }
      });
    });

    $("stopClearBtn").addEventListener("click", function () {
      openModal("停用控充并释放节点", "将停止所有后台服务、清零全部 12 个 votable 节点并恢复 mmi=1，立即退回原厂充电策略（不卸载模块）。", async function () {
        setBusy(true);
        try {
          await execAsync(sh("stop_and_clear"));
          toast("已停用控充并释放全部强控节点");
          await loadStatus();
        } finally { setBusy(false); }
      });
    });

    $("clearNodesBtn").addEventListener("click", async function () {
      setBusy(true);
      try {
        await execAsync(sh("clear_forces"));
        toast("已清理 12 个 votable 节点并恢复 mmi=1");
        if (state.tab === "diag") loadNodes();
      } finally { setBusy(false); }
    });

    $("resetConfBtn").addEventListener("click", function () {
      openModal("恢复默认配置", "将把 zwcv1.conf 重置为 v1.4.2-timer 默认参数（balanced + UFCS_ENABLE=1）。确认重置？", async function () {
        setBusy(true);
        try {
          await execAsync(sh("reset_conf"));
          state.dirty = false;
          toast("已恢复默认配置");
          await loadStatus();
        } finally { setBusy(false); }
      });
    });

    // Tuning inputs dirty detection
    var inputs = document.querySelectorAll("#tab-tuning input");
    for (var k = 0; k < inputs.length; k++) {
      inputs[k].addEventListener("input", function () { setDirty(true); });
    }

    $("discardBtn").addEventListener("click", function () {
      if (state.status) fillTuningForm(state.status);
      toast("已撤销未保存修改");
    });

    $("saveConfBtn").addEventListener("click", function () {
      if (!state.status) return;
      var d = state.status;
      var spec = [
        ["ENGAGE_MAX_TEMP", "inEngageMaxTemp", "退回阈值 MAX_TEMP", 10],
        ["ENGAGE_RESUME_TEMP", "inEngageResumeTemp", "恢复阈值 RESUME_TEMP", 10],
        ["CAP_MAX", "inCapMax", "CAP_MAX", 1],
        ["PPS_CAP_MAX", "inPpsCapMax", "PPS_CAP_MAX", 1],
        ["SOC_CV_ONLY", "inSocCv", "SOC_CV_ONLY", 1],
        ["VBAT_CV_ONLY", "inVbatCv", "VBAT_CV_ONLY", 1],
        ["MAX_REENGAGE", "inMaxReengage", "MAX_REENGAGE", 1],
        ["SVOOC_PID_INTERVAL_MS", "inSvoocInterval", "SVOOC_PID_INTERVAL_MS", 1],
        ["SVOOC_STEP_MA", "inSvoocStep", "SVOOC_STEP_MA", 1],
        ["SVOOC_MAX_MA", "inSvoocMaxMa", "SVOOC_MAX_MA", 1],
        ["TIMER_RESET_INTERVAL", "inTrInterval", "TIMER_RESET_INTERVAL", 1],
        ["TIMER_RESET_SOC", "inTrSoc", "TIMER_RESET_SOC", 1],
        ["TIMER_RESET_MAX", "inTrMax", "TIMER_RESET_MAX", 1],
        ["TIMER_RESET_PULSE_MS", "inTrPulse", "TIMER_RESET_PULSE_MS", 1],
        ["TIMER_RESET_VBAT_MARGIN", "inTrMargin", "TIMER_RESET_VBAT_MARGIN", 1],
        ["KP", "inKp", "KP", 1],
        ["KI", "inKi", "KI", 1],
        ["KD", "inKd", "KD", 1],
        ["TERM_CURR", "inTermCurr", "TERM_CURR", 1],
        ["TERM_SOC", "inTermSoc", "TERM_SOC", 1],
        ["TERM_COUNT", "inTermCount", "TERM_COUNT", 1],
        ["GAUGE_RATE", "inGaugeRate", "GAUGE_RATE", 1],
        ["VOTABLE_DIV", "inVotableDiv", "VOTABLE_DIV", 1]
      ];
      if (d.CFG_TEMP_PRESET === "custom") {
        spec.push(
          ["TEMP_DERATE_TLO", "inTlo", "TLO", 10],
          ["TEMP_DERATE_TMID", "inTmid", "TMID", 10],
          ["TEMP_DERATE_THI", "inThi", "THI", 10],
          ["DERATE_I_STAR", "inIstar", "I*", 1],
          ["DERATE_FLOOR_MA", "inFloor", "地板电流", 1]
        );
      }
      if (state.hvUnlocked) {
        spec.push(
          ["SETPOINT", "inSetpoint", "SETPOINT", 1],
          ["PPS_SETPOINT", "inPpsSetpoint", "PPS_SETPOINT", 1],
          ["FV_TARGET", "inFvTarget", "FV_TARGET", 1],
          ["WARN_ZONE", "inWarnZone", "WARN_ZONE", 1],
          ["STOP_ZONE", "inStopZone", "STOP_ZONE", 1],
          ["VOLT_MAX", "inVoltMax", "VOLT_MAX", 1],
          ["HARD_RED", "inHardRed", "HARD_RED", 1],
          ["FAILSAFE", "inFailsafe", "FAILSAFE", 1],
          ["FAILSAFE_HOLD_TICKS", "inFsHold", "FAILSAFE_HOLD_TICKS", 1],
          ["FAILSAFE_RECOVER_MV", "inFsRecover", "FAILSAFE_RECOVER_MV", 1]
        );
      }
      var pairs = [];
      if (d.CFG_TEMP_PRESET === "custom") pairs.push("TEMP_PRESET=custom");
      for (var sIdx = 0; sIdx < spec.length; sIdx++) {
        var row = spec[sIdx];
        var val = readNumInput(row[1], row[2], row[3]);
        if (val === null) return;
        pairs.push(row[0] + "=" + val);
      }
      applyConfPairs(pairs);
    });

    // High-voltage unlock switch
    $("unlockHvSwitch").addEventListener("click", function () {
      if (state.hvUnlocked) {
        state.hvUnlocked = false;
        setSwitch("unlockHvSwitch", false);
        var hvInputs = $("hvFields").querySelectorAll("input");
        for (var i = 0; i < hvInputs.length; i++) hvInputs[i].disabled = true;
        fillHvFields(state.status);
        return;
      }
      openModal("解锁高压保护参数", "修改 SETPOINT / PPS_SETPOINT / HARD_RED / FAILSAFE 直接影响电芯过压保护边界，建议保持默认基线。确认解锁编辑？", function () {
        state.hvUnlocked = true;
        setSwitch("unlockHvSwitch", true);
        var hvInputs = $("hvFields").querySelectorAll("input");
        for (var i = 0; i < hvInputs.length; i++) hvInputs[i].disabled = false;
      });
    });

    // Diag Tab events
    $("lcfEnableSwitch").addEventListener("click", function () {
      if (!state.status) return;
      var currentlyOn = state.status.LCF_ENABLE === "Y";
      if (currentlyOn) {
        openModal("关闭 LCF 屏蔽", "关闭 lcf_enable 后，若当前 UFCS_ENABLE=0 会自动恢复 UFCS_ENABLE=1，防止无 LCF 保护下断充。确认关闭？", async function () {
          setBusy(true);
          try {
            await execAsync(sh("set_lcf enable 0"));
            toast("已关闭 lcf_enable");
            await loadStatus();
          } finally { setBusy(false); }
        });
      } else {
        (async function () {
          setBusy(true);
          try {
            await execAsync(sh("set_lcf enable 1"));
            toast("已启用 lcf_enable");
            await loadStatus();
          } finally { setBusy(false); }
        })();
      }
    });

    $("lcfDebugSwitch").addEventListener("click", async function () {
      if (!state.status) return;
      var next = state.status.LCF_DEBUG === "Y" ? "0" : "1";
      setBusy(true);
      try {
        await execAsync(sh("set_lcf debug " + next));
        toast(next === "1" ? "已开启 LCF 内核调试日志" : "已关闭 LCF 内核调试日志");
        await loadStatus();
      } finally { setBusy(false); }
    });

    $("reloadNodesBtn").addEventListener("click", function () {
      loadNodes();
      toast("节点已刷新");
    });

    $("csvSelect").addEventListener("change", function () {
      loadCsvData(this.value);
    });

    $("openCsvDetailBtn").addEventListener("click", openCsvModal);
    $("csvChartTrigger").addEventListener("click", openCsvModal);
    $("csvChartTrigger").addEventListener("keydown", function (e) {
      if (e.key === "Enter" || e.key === " ") {
        e.preventDefault();
        openCsvModal();
      }
    });
    $("csvModalClose").addEventListener("click", closeCsvModal);
    $("csvModalBackdrop").addEventListener("click", function (e) {
      if (e.target === $("csvModalBackdrop")) closeCsvModal();
    });

    var seriesBtns = $("csvSeriesBar").querySelectorAll(".series-chip");
    for (var sbi = 0; sbi < seriesBtns.length; sbi++) {
      seriesBtns[sbi].addEventListener("click", function () {
        var sk = this.getAttribute("data-series");
        if (!sk) return;
        if (state.csvSeries[sk]) {
          var cnt = 0;
          for (var x = 0; x < CSV_SERIES_META.length; x++) {
            if (state.csvSeries[CSV_SERIES_META[x].key]) cnt++;
          }
          if (cnt <= 1) {
            toast("至少保留 1 条曲线");
            return;
          }
        }
        state.csvSeries[sk] = !state.csvSeries[sk];
        syncSeriesChipsUi();
        renderCsvDetailChart();
      });
    }

    var dSvg = $("csvDetailSvg");
    dSvg.addEventListener("pointerdown", function (e) {
      csvScrubbing = true;
      try { dSvg.setPointerCapture(e.pointerId); } catch (_err) {}
      scrubCsvAtClientX(e.clientX);
    });
    dSvg.addEventListener("pointermove", function (e) {
      if (!csvScrubbing) return;
      scrubCsvAtClientX(e.clientX);
    });
    dSvg.addEventListener("pointerup", function () { csvScrubbing = false; });
    dSvg.addEventListener("pointercancel", function () { csvScrubbing = false; });
    $("csvDetailReadout").addEventListener("click", function () {
      if (state.csvScrubIdx !== null) {
        state.csvScrubIdx = null;
        updateCsvScrubVisual();
      }
    });

    document.addEventListener("keydown", function (e) {
      if (e.key === "Escape") {
        if (!$("csvModalBackdrop").hidden) closeCsvModal();
        else if (!$("modalBackdrop").hidden) closeModal();
      }
    });

    $("exportCsvBtn").addEventListener("click", async function () {
      var bn = $("csvSelect").value;
      if (!bn) { toast("暂无可导出的 CSV"); return; }
      var res = await execAsync(sh("export csv " + bn));
      var kv = parseKV(res.out);
      toast(kv.RESULT === "ok" ? ("已导出: " + kv.PATH) : (ERR_MAP[kv.CODE] || "导出失败"));
    });

    $("reloadLogBtn").addEventListener("click", function () {
      loadLogs();
      toast("日志已刷新");
    });

    $("exportLogBtn").addEventListener("click", async function () {
      var res = await execAsync(sh("export log"));
      var kv = parseKV(res.out);
      toast(kv.RESULT === "ok" ? ("已导出: " + kv.PATH) : (ERR_MAP[kv.CODE] || "导出失败"));
    });

    var fBtns = $("logFilters").querySelectorAll(".chip-btn");
    for (var fi = 0; fi < fBtns.length; fi++) {
      fBtns[fi].addEventListener("click", function () {
        for (var x = 0; x < fBtns.length; x++) fBtns[x].classList.remove("active");
        this.classList.add("active");
        state.logFilter = this.getAttribute("data-filter");
        renderLogs();
      });
    }

    // Modal
    $("modalCancel").addEventListener("click", closeModal);
    $("modalBackdrop").addEventListener("click", function (e) {
      if (e.target === $("modalBackdrop")) closeModal();
    });
    $("modalConfirm").addEventListener("click", function () {
      var cb = modalCallback;
      closeModal();
      if (cb) cb();
    });
  }

  initTheme();
  bindEvents();
  loadStatus();
  pollTimer = setInterval(function () {
    if (!document.hidden && state.tab === "overview") loadStatus();
  }, POLL_MS);
})();
