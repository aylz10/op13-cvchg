/* zwcv2_lcffix MIUIX WebUI 前端控制逻辑 */
(function () {
  "use strict";

  var DEFAULT_MODULE_DIR = "/data/adb/modules/zwcv2_lcffix";
  var POLL_MS = 2500;
  var OP_TIMEOUT_MS = 25000;

  var PRESETS = {
    comfort:    { tlo: 380, tmid: 400, thi: 480, istar: 4109, floor: 910 },
    balanced:   { tlo: 410, tmid: 450, thi: 520, istar: 4877, floor: 910 },
    aggressive: { tlo: 420, tmid: 480, thi: 550, istar: 5453, floor: 910 }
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
    pps_5v:       { text: "PPS 5V 接管", cls: "ok" },
    terminated:   { text: "满充待拔线", cls: "ok" },
    waiting_plug: { text: "等待插电", cls: "" },
    boot_delay:   { text: "启动缓冲", cls: "warn" },
    hard_red:     { text: "红线降流", cls: "warn" },
    emerg:        { text: "急降保护", cls: "warn" },
    bus_drop:     { text: "掉 5V 释放", cls: "warn" },
    unsupported:  { text: "协议旁路", cls: "offline" },
    no_cap:       { text: "功率未知旁路", cls: "offline" },
    failsafe:     { text: "FAILSAFE 锁存", cls: "danger" },
    stopped:      { text: "服务已停用", cls: "offline" },
    idle:         { text: "待机", cls: "offline" }
  };

  var ERR_MAP = {
    lcffix_not_armed: "lcffix 内核模块未启用或未加载，禁止关闭 UFCS（fail-closed）",
    lcffix_not_loaded: "lcffix 内核模块未加载",
    invalid_curve: "温控曲线无效：需满足 20°C ≤ TLO < TMID < THI ≤ 70°C 且 地板 ≤ I*",
    invalid_value: "参数超出安全校验范围，请检查输入",
    write_failed: "写入配置或节点失败",
    not_found: "目标文件不存在",
    mkdir_failed: "创建 Download 导出目录失败",
    copy_failed: "导出复制失败",
    no_ksu: "未检测到 KernelSU WebUI 环境"
  };

  var state = {
    tab: "overview",
    status: null,
    dirty: false,
    hvUnlocked: false,
    logFilter: "all",
    rawLogs: "",
    csvLoaded: false,
    busy: false
  };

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
    var n = Number(v);
    return isFinite(n) ? n : (fallback !== undefined ? fallback : 0);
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
      d.CFG_TEMP_PRESET || ""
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
    if (d.LCF_LOADED !== "1" || d.LCF_ENABLE !== "Y") {
      addNotice("danger", "lcffix 内核模块未加载或未启用，UFCS 禁用功能已 fail-closed 锁回 UFCS_ENABLE=1。");
    }
    if (d.CTL_PHASE === "failsafe") {
      addNotice("danger", "已触发 FAILSAFE 过压锁存保护（CHG_DISABLE=1），需单芯电压回落至 4200mV 以下或物理拔线恢复。");
    }
    if (d.CFG_UFCS_ENABLE === "0" && d.WIRED_ONLINE === "1" && d.CHARGE_TYPE === "15") {
      addNotice("warn", "UFCS 已配置禁用但当前仍处于 UFCS 握手，请物理拔插充电器以重新握手 SVOOC/PPS。");
    }
    if (d.CFG_PRESET_OVERRIDE === "1" && d.CFG_TEMP_PRESET !== "custom") {
      addNotice("info", "检测到 zwcv1.conf 存在未注释的曲线覆盖项，当前温度拐点已被手动覆盖。");
    }
  }

  function renderCurveSvg(tlo, tmid, thi, istar, floor, capMax, currTemp01) {
    var svg = $("curveSvg");
    if (!svg) return;
    var cKey = [tlo, tmid, thi, istar, floor, capMax, currTemp01].join("|");
    if (cKey === lastCurveKey) return;
    lastCurveKey = cKey;
    var W = 320, H = 116, padL = 28, padR = 12, padT = 12, padB = 20;
    var minT = 300, maxT = 600;
    var maxI = Math.max(capMax || 9100, istar || 5000, 3000);

    function tx(t) { return padL + ((t - minT) / (maxT - minT)) * (W - padL - padR); }
    function ty(i) { return H - padB - (Math.max(0, Math.min(i, maxI)) / maxI) * (H - padT - padB); }

    var x0 = tx(minT), x1 = tx(tlo), x2 = tx(tmid), x3 = tx(thi), x4 = tx(maxT);
    var yTop = ty(maxI), yMid = ty(Math.min(istar, maxI)), yBot = ty(floor);

    var pts = [
      x0.toFixed(1) + "," + yTop.toFixed(1),
      x1.toFixed(1) + "," + yTop.toFixed(1),
      x2.toFixed(1) + "," + yMid.toFixed(1),
      x3.toFixed(1) + "," + yBot.toFixed(1),
      x4.toFixed(1) + "," + yBot.toFixed(1)
    ].join(" ");

    var areaPts = pts + " " + x4.toFixed(1) + "," + (H - padB) + " " + x0.toFixed(1) + "," + (H - padB);

    var html =
      '<defs><linearGradient id="mxCurveGrad" x1="0" y1="0" x2="0" y2="1">' +
      '<stop offset="0%" stop-color="var(--mx-primary)" stop-opacity="0.28"/>' +
      '<stop offset="100%" stop-color="var(--mx-primary)" stop-opacity="0.02"/>' +
      '</linearGradient></defs>';

    // Baseline grid
    html += '<line x1="' + padL + '" y1="' + (H - padB) + '" x2="' + (W - padR) + '" y2="' + (H - padB) + '" stroke="var(--mx-divider)" stroke-width="1"/>';
    html += '<text x="2" y="' + (yTop + 4) + '" fill="var(--mx-text-muted)" font-size="9">' + (maxI / 1000).toFixed(1) + 'A</text>';
    html += '<text x="2" y="' + (yBot + 3) + '" fill="var(--mx-text-muted)" font-size="9">' + (floor / 1000).toFixed(1) + 'A</text>';
    html += '<text x="' + x0 + '" y="' + (H - 5) + '" fill="var(--mx-text-muted)" font-size="9">30°</text>';
    html += '<text x="' + (x1 - 7) + '" y="' + (H - 5) + '" fill="var(--mx-text-muted)" font-size="9">' + (tlo / 10).toFixed(0) + '°</text>';
    html += '<text x="' + (x2 - 7) + '" y="' + (H - 5) + '" fill="var(--mx-text-muted)" font-size="9">' + (tmid / 10).toFixed(0) + '°</text>';
    html += '<text x="' + (x3 - 7) + '" y="' + (H - 5) + '" fill="var(--mx-text-muted)" font-size="9">' + (thi / 10).toFixed(0) + '°</text>';
    html += '<text x="' + (x4 - 16) + '" y="' + (H - 5) + '" fill="var(--mx-text-muted)" font-size="9">60°</text>';

    html += '<polygon points="' + areaPts + '" fill="url(#mxCurveGrad)"/>';
    html += '<polyline points="' + pts + '" fill="none" stroke="var(--mx-primary)" stroke-width="2.4" stroke-linejoin="round" stroke-linecap="round"/>';
    html += '<circle cx="' + x1 + '" cy="' + yTop + '" r="3.2" fill="var(--mx-surface)" stroke="var(--mx-primary)" stroke-width="2"/>';
    html += '<circle cx="' + x2 + '" cy="' + yMid + '" r="3.2" fill="var(--mx-surface)" stroke="var(--mx-primary)" stroke-width="2"/>';
    html += '<circle cx="' + x3 + '" cy="' + yBot + '" r="3.2" fill="var(--mx-surface)" stroke="var(--mx-primary)" stroke-width="2"/>';

    if (currTemp01 > 0) {
      var clampedT = Math.max(minT, Math.min(maxT, currTemp01));
      var cx = tx(clampedT);
      html += '<line x1="' + cx + '" y1="' + padT + '" x2="' + cx + '" y2="' + (H - padB) + '" stroke="var(--mx-amber)" stroke-width="1.5" stroke-dasharray="3 3"/>';
    }
    svg.innerHTML = html;

    var ptsBar = $("curvePoints");
    if (ptsBar) {
      ptsBar.innerHTML =
        "<span>TLO " + (tlo / 10).toFixed(1) + "°C</span>" +
        "<span>TMID " + (tmid / 10).toFixed(1) + "°C (" + istar + "mA)</span>" +
        "<span>THI " + (thi / 10).toFixed(1) + "°C</span>" +
        "<span>地板 " + floor + "mA</span>";
    }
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
    $("lcfChip").textContent = d.LCF_ENABLE === "Y" ? ("LCF 拦截 " + (d.LCF_FORCED || 0)) : "LCF 未生效";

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
    $("capVal").textContent = (d.DYN_CAP || "0") + " / " + (d.CURVE_CEILING || "—");
    var trText = (d.TIMER_COUNT || "0") + "/" + (d.CFG_TIMER_RESET_MAX || 8);
    $("targetVal").textContent = d.LAST_TARGET_MA || "0";
    $("targetUnit").textContent = "mA · TR " + trText;

    // Preset Segmented Control & Curve
    var preset = d.CFG_TEMP_PRESET || "balanced";
    var btns = $("presetSeg").querySelectorAll(".seg-btn");
    for (var i = 0; i < btns.length; i++) {
      btns[i].classList.toggle("active", btns[i].getAttribute("data-preset") === preset);
    }
    $("curveCeilBadge").textContent = "当前温限 " + (d.CURVE_CEILING || "—") + " mA";
    renderCurveSvg(
      num(d.CFG_TEMP_DERATE_TLO, 410),
      num(d.CFG_TEMP_DERATE_TMID, 450),
      num(d.CFG_TEMP_DERATE_THI, 520),
      num(d.CFG_DERATE_I_STAR, 4877),
      num(d.CFG_DERATE_FLOOR_MA, 910),
      num(d.CFG_CAP_MAX, 9100),
      num(d.BATT_TEMP, 0)
    );

    // Switches
    setSwitch("ufcsSwitch", d.CFG_UFCS_ENABLE === "1");
    setSwitch("timerResetSwitch", d.CFG_TIMER_RESET_ENABLE === "1");
    $("ufcsSwitch").disabled = (d.LCF_LOADED !== "1" || d.LCF_ENABLE !== "Y") && d.CFG_UFCS_ENABLE === "1";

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
    setSwitch("lcfEnableSwitch", d.LCF_ENABLE === "Y");
    setSwitch("lcfDebugSwitch", d.LCF_DEBUG === "Y");
    $("lcfEnableSwitch").disabled = d.LCF_LOADED !== "1";
    $("lcfDebugSwitch").disabled = d.LCF_LOADED !== "1";

    if (!state.dirty) {
      fillTuningForm(d);
    }
  }

  function fillTuningForm(d) {
    var isCustom = d.CFG_TEMP_PRESET === "custom";
    $("customCurveDesc").textContent = isCustom
      ? "当前为自定义温控曲线，保存后立即生效"
      : "当前使用预设「" + d.CFG_TEMP_PRESET + "」；切到自定义即可修改";
    $("switchCustomBtn").hidden = isCustom;

    $("inTlo").value = (num(d.CFG_TEMP_DERATE_TLO, 410) / 10).toFixed(1);
    $("inTmid").value = (num(d.CFG_TEMP_DERATE_TMID, 450) / 10).toFixed(1);
    $("inThi").value = (num(d.CFG_TEMP_DERATE_THI, 520) / 10).toFixed(1);
    $("inIstar").value = d.CFG_DERATE_I_STAR || 4877;
    $("inFloor").value = d.CFG_DERATE_FLOOR_MA || 910;

    var curveInputs = $("customCurveFields").querySelectorAll("input");
    for (var i = 0; i < curveInputs.length; i++) curveInputs[i].disabled = !isCustom;

    $("inCapMax").value = d.CFG_CAP_MAX || 9100;
    $("inSocCv").value = d.CFG_SOC_CV_ONLY || 85;
    $("inVbatCv").value = d.CFG_VBAT_CV_ONLY || 4560;
    $("inPps5vMa").value = d.CFG_PPS_5V_MA || 3000;
    $("inPpsFullVbat").value = d.CFG_PPS_FULL_VBAT || 4460;

    $("inTrInterval").value = d.CFG_TIMER_RESET_INTERVAL || 180;
    $("inTrSoc").value = d.CFG_TIMER_RESET_SOC || 80;
    $("inTrMax").value = d.CFG_TIMER_RESET_MAX || 8;
    $("inTrPulse").value = d.CFG_TIMER_RESET_PULSE_MS || 2000;
    $("inTrMargin").value = d.CFG_TIMER_RESET_VBAT_MARGIN || 50;

    $("inSetpoint").value = d.CFG_SETPOINT || 4560;
    $("inWarnZone").value = d.CFG_WARN_ZONE || 4500;
    $("inStopZone").value = d.CFG_STOP_ZONE || 4530;
    $("inVoltMax").value = d.CFG_VOLT_MAX || 4565;
    $("inHardRed").value = d.CFG_HARD_RED || 4570;
    $("inFailsafe").value = d.CFG_FAILSAFE || 4575;
    $("inFsHold").value = d.CFG_FAILSAFE_HOLD_TICKS || 3;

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
        setDirty(false);
        await loadStatus();
        return true;
      } else {
        var baseErr = ERR_MAP[kv.CODE] || ("保存失败: " + (kv.CODE || res.err));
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
    var html = [];
    if (mmiVal !== null) {
      html.push(
        '<div class="node-item ' + (mmiVal === "0" ? "forced" : "") + '">' +
        '<span class="node-name">mmi_charging_enable</span>' +
        '<span class="node-meta">当前 <b>' + mmiVal + '</b></span></div>'
      );
    }
    for (var j = 0; j < favs.length; j++) {
      var n = favs[j];
      var eff = effMap[n.name] || "NA";
      var isForced = n.fa === "1";
      html.push(
        '<div class="node-item ' + (isForced ? "forced" : "") + '">' +
        '<span class="node-name">' + n.name + '</span>' +
        '<span class="node-meta">force=<b>' + n.fa + ':' + n.fv + '</b> · eff=' + eff + '</span></div>'
      );
    }
    host.innerHTML = html.length ? html.join("") : '<div class="empty-tip">未能读取节点信息</div>';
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
        if (/ENGAGE|CAP |CV_ONLY|PPS_5V|TIMER_RESET|TERMINATE|PROTO_SWITCH|UFCS_ENABLE|start /.test(l)) filtered.push(l);
      } else if (f === "warn") {
        if (/FAILSAFE|HARD_RED|EMERG|BUS_DROP|FAIL|ERROR|MISSING|REPLUG|RELEASE_ALL|CLEANUP/.test(l)) filtered.push(l);
      } else {
        filtered.push(l);
      }
    }
    $("logPre").textContent = filtered.length ? filtered.join("\n") : "(当前过滤条件下无日志)";
  }

  async function loadCsvList() {
    var res = await execAsync(sh("csv_list"));
    var sel = $("csvSelect");
    sel.textContent = "";
    var lines = String(res.out || "").split(/\r?\n/);
    var count = 0;
    for (var i = 0; i < lines.length; i++) {
      var l = lines[i];
      if (l.indexOf("CSV=") !== 0) continue;
      var parts = l.slice(4).split("|");
      var opt = document.createElement("option");
      opt.value = parts[0];
      opt.textContent = parts[0] + " (" + parts[2] + " 行)";
      sel.appendChild(opt);
      count++;
    }
    if (count > 0) {
      await loadCsvData(sel.value);
    } else {
      var opt = document.createElement("option");
      opt.value = "";
      opt.textContent = "暂无充电 CSV 记录";
      sel.appendChild(opt);
      $("csvSvg").innerHTML = "";
    }
  }

  async function loadCsvData(filename) {
    if (!filename) return;
    var res = await execAsync(sh("csv_read " + filename));
    var kv = parseKV(res.out);
    if (kv.RESULT !== "ok") return;

    var protoLabel = PROTO_MAP[kv.PROTO] || (kv.PROTO || "—");
    $("csvStats").innerHTML =
      "<span>点数 " + (kv.ROWS || 0) + "</span>" +
      "<span>峰值 " + (kv.PEAK_W || 0) + "W</span>" +
      "<span>峰温 " + (kv.PEAK_T || 0) + "°C</span>" +
      "<span>" + protoLabel + " · TR " + (kv.TIMER_DONE || 0) + "</span>";

    var rows = String(kv._BODY || "").trim().split(/\r?\n/).filter(Boolean);
    renderCsvChart(rows);
  }

  function renderCsvChart(rows) {
    var svg = $("csvSvg");
    if (!rows.length) {
      svg.innerHTML = '<text x="170" y="78" text-anchor="middle" fill="var(--mx-text-muted)" font-size="12">该会话暂无有效采样点</text>';
      return;
    }
    var W = 340, H = 150, padL = 8, padR = 8, padT = 10, padB = 14;
    var pwrs = [], vbats = [], temps = [];
    for (var i = 0; i < rows.length; i++) {
      var c = rows[i].split(",");
      var vb = num(c[2], 0);
      var ib = Math.abs(num(c[3], 0));
      var tp = num(c[4], 0) / 10;
      pwrs.push((2 * vb * ib) / 1000000);
      vbats.push(vb / 1000);
      temps.push(tp);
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
            num(state.status.CFG_CAP_MAX, 9100),
            num(state.status.BATT_TEMP, 0)
          );
        }
        applyConfPairs(["TEMP_PRESET=" + preset], { quiet: true, revertOnFail: true });
      });
    }

    $("switchCustomBtn").addEventListener("click", function () {
      applyConfPairs(["TEMP_PRESET=custom"]);
    });

    // Switches (optimistic UI)
    $("ufcsSwitch").addEventListener("click", function () {
      if (!state.status) return;
      var next = state.status.CFG_UFCS_ENABLE === "1" ? "0" : "1";
      setSwitch("ufcsSwitch", next === "1");
      state.status.CFG_UFCS_ENABLE = next;
      applyConfPairs(["UFCS_ENABLE=" + next], { quiet: true, revertOnFail: true });
    });

    $("timerResetSwitch").addEventListener("click", function () {
      if (!state.status) return;
      var next = state.status.CFG_TIMER_RESET_ENABLE === "1" ? "0" : "1";
      setSwitch("timerResetSwitch", next === "1");
      state.status.CFG_TIMER_RESET_ENABLE = next;
      applyConfPairs(["TIMER_RESET_ENABLE=" + next], { quiet: true, revertOnFail: true });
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
      var pairs = [
        "CAP_MAX=" + Math.round(num($("inCapMax").value, 9100)),
        "SOC_CV_ONLY=" + Math.round(num($("inSocCv").value, 85)),
        "VBAT_CV_ONLY=" + Math.round(num($("inVbatCv").value, 4560)),
        "PPS_5V_MA=" + Math.round(num($("inPps5vMa").value, 3000)),
        "PPS_FULL_VBAT=" + Math.round(num($("inPpsFullVbat").value, 4460)),
        "TIMER_RESET_INTERVAL=" + Math.round(num($("inTrInterval").value, 180)),
        "TIMER_RESET_SOC=" + Math.round(num($("inTrSoc").value, 80)),
        "TIMER_RESET_MAX=" + Math.round(num($("inTrMax").value, 8)),
        "TIMER_RESET_PULSE_MS=" + Math.round(num($("inTrPulse").value, 2000)),
        "TIMER_RESET_VBAT_MARGIN=" + Math.round(num($("inTrMargin").value, 50))
      ];
      if (d.CFG_TEMP_PRESET === "custom") {
        pairs.push(
          "TEMP_PRESET=custom",
          "TEMP_DERATE_TLO=" + Math.round(num($("inTlo").value, 41) * 10),
          "TEMP_DERATE_TMID=" + Math.round(num($("inTmid").value, 45) * 10),
          "TEMP_DERATE_THI=" + Math.round(num($("inThi").value, 52) * 10),
          "DERATE_I_STAR=" + Math.round(num($("inIstar").value, 4877)),
          "DERATE_FLOOR_MA=" + Math.round(num($("inFloor").value, 910))
        );
      }
      if (state.hvUnlocked) {
        pairs.push(
          "SETPOINT=" + Math.round(num($("inSetpoint").value, 4560)),
          "WARN_ZONE=" + Math.round(num($("inWarnZone").value, 4500)),
          "STOP_ZONE=" + Math.round(num($("inStopZone").value, 4530)),
          "VOLT_MAX=" + Math.round(num($("inVoltMax").value, 4565)),
          "HARD_RED=" + Math.round(num($("inHardRed").value, 4570)),
          "FAILSAFE=" + Math.round(num($("inFailsafe").value, 4575)),
          "FAILSAFE_HOLD_TICKS=" + Math.round(num($("inFsHold").value, 3))
        );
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
        return;
      }
      openModal("解锁高压保护参数", "修改 SETPOINT / HARD_RED / FAILSAFE 直接影响电芯过压保护边界，建议保持官方默认 4560 / 4570 / 4575mV。确认解锁编辑？", function () {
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
