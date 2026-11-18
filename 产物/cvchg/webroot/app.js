/* cvchg MIUIX WebUI 前端控制逻辑 */
(function () {
  "use strict";

  var DEFAULT_MODULE_DIR = "/data/adb/modules/cvchg";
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
    "14": "SVOOC (不接管)",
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
    cvchg_not_armed: "cvchg 内核模块未启用或未加载",
    cvchg_not_loaded: "cvchg 内核模块未加载",
    invalid_curve: "温控曲线无效：需满足 20°C ≤ TLO < TMID < THI ≤ 50°C 且 地板 ≤ I* ≤ 13700",
    invalid_temp_bounds: "高温退回阈值无效：需满足 30°C ≤ 恢复 < 退回 ≤ 50°C",
    invalid_value: "参数超出安全校验范围，请检查输入",
    write_failed: "写入配置或节点失败",
    not_found: "目标文件不存在",
    mkdir_failed: "创建 Download 导出目录失败",
    copy_failed: "导出复制失败",
    no_ksu: "未检测到 KernelSU WebUI 环境",
    unknown_key: "未知配置键名",
    invalid_arg: "命令参数无效",
    unknown_cmd: "未知后端命令",
    missing_common_sh: "缺少公共库 lib/common.sh，模块文件可能不完整",
    timeout: "命令执行超时，请稍后重试",
    all_protocols_disabled: "至少保留一种快充协议，不能同时关闭 UFCS / VOOC / PPS",
    high_temp_hold: "当前处于高温退回原厂保护期（≥MAX_TEMP），禁止手动开启 lcf_enable"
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
    csvLoading: false,
    csvPoints: [],
    csvDetail: null,
    csvSeries: { power: true, current: true, temp: true, soc: false, vbat: false },
    csvScrubIdx: null,
    busy: false
  };

  var csvDetailPlot = null;
  var scrubX = 0, scrubPending = false;
  function dSvgRect(svg) { try { return svg.getBoundingClientRect(); } catch (e) { return { left: 0, width: 0 }; } }
  var csvScrubbing = false;

  var moduleDir = resolveModuleDir();
  var cbSeq = 0;
  var toastTimer = null;
  var polling = false;
  var statusGen = 0;
  var mutationGen = 0;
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
      var name = "__cvchg_cb_" + (++cbSeq) + "_" + Date.now();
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
    var val = Math.round(n * (scale || 1));
    if (!isFinite(val) || val < 0 || val > 1e12) {
      toast("数值超出允许范围: " + label);
      return null;
    }
    return val;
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
    syncScrollLock();
  }

  /* [fix] 二级界面打开时锁住一级界面滚动（见 style.css 的 html.modal-open）*/
function syncScrollLock() {
    var anyOpen = !$("csvModalBackdrop").hidden || !$("modalBackdrop").hidden;
    document.documentElement.classList.toggle("modal-open", anyOpen);
    document.body.classList.toggle("modal-open", anyOpen);
}

  /* [fix] touchmove guard：弹窗打开时，起点在弹窗外（backdrop 空白处）的拖动直接吞掉，
   * 双保险，避免 WebView 把事件当作 document 滚动（旧实现会带动一级界面）。*/
  document.addEventListener("touchmove", function (e) {
    var bd = document.getElementById("csvModalBackdrop");
    var mb = document.getElementById("modalBackdrop");
    var open = (bd && !bd.hidden) || (mb && !mb.hidden);
    if (!open) return;
    var sheet = document.querySelector(".csv-modal-sheet");
    var dlg = document.querySelector("#modalBackdrop .miuix-dialog");
    var t = e.target;
    var inside = (sheet && sheet.contains(t)) || (dlg && dlg.contains(t));
    if (!inside && e.cancelable) e.preventDefault();
  }, { passive: false });

function closeModal() {
    $("modalBackdrop").hidden = true;
    modalCallback = null;
    syncScrollLock();
  }

  function setSwitch(id, on) {
    var el = $(id);
    if (!el) return;
    el.classList.toggle("on", !!on);
    el.setAttribute("aria-checked", on ? "true" : "false");
  }

  function formatCmdError(res, kv, fallbackMsg) {
    var code = (kv && kv.CODE) || (res && res.err) || "";
    var base = ERR_MAP[code] || (fallbackMsg + (code ? (": " + code) : ""));
    if (kv && kv.DETAIL) return base + " (" + kv.DETAIL + ")";
    return base;
  }

  function syncFsRecoverMax(warnMv) {
    var fsEl = $("inFsRecover");
    if (!fsEl) return;
    var w = num(warnMv, 4500);
    if (w < 4200 || w > 4580) w = 4500;
    fsEl.max = String(w);
  }

  function updateProtoRowNodeState(pillId, enabled, disActive, disVal, isHt) {
    var el = $(pillId);
    if (!el) return;
    var forcedOff = (disActive === "1" && disVal === "1");
    el.className = "node-pill";
    if (forcedOff) {
      el.classList.add("warn");
      el.textContent = enabled ? "节点仍禁用(待同步)" : "节点已禁用";
    } else if (!enabled && isHt) {
      el.classList.add("warn");
      el.textContent = "高温放行(延迟生效)";
    } else if (!enabled) {
      el.classList.add("offline");
      el.textContent = "节点未禁用(待同步)";
    } else {
      el.classList.add("ok");
      el.textContent = "节点已放行";
    }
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

  // full_stat = "seen blocked kprobe_ok"；取第 2 个字段
  function fullBlocked(d) {
    var s = (d && d.FULL_STAT) || "";
    var parts = s.split(/\s+/);
    return parts.length >= 2 ? (parts[1] || "0") : "0";
  }

  // puc_stat = "calls patched kprobe_ok poisoned src desc_off skipped reason"
  function ladderStateText(d) {
    if (!d || d.HOOK_LOADED !== "1") return "模块未加载";
    if (d.LADDER_HOOK !== "1") return "未开启";
    var p = ((d.PUC_STAT) || "").split(/\s+/);
    if (p.length >= 8) {
      if (p[3] === "1") return "已停写（校验失败，需重置）";
      if (p[2] === "0") return "未注册（锚点解析失败）";
    }
    return "正常";
  }

  function renderNotices(d) {
    var hasK = hasKsu();
    var isHt = d.CTL_PHASE === "high_temp" || d.HT_HOLD === "1";
    var key = [
      hasK ? 1 : 0,
      d.MOD_DISABLED || "",
      d.HOOK_LOADED || "",
      d.LADDER_HOOK || "",
      d.FULL_HOOK || "",
      d.CTL_PHASE || "",
      d.HT_HOLD || "",
      d.CFG_UFCS_ENABLE || "",
      d.CFG_VOOC_ENABLE || "",
      d.CFG_PPS_ENABLE || "",
      d.WIRED_ONLINE || "",
      d.CHARGE_TYPE || "",
      d.CFG_PRESET_OVERRIDE || "",
      d.CFG_THERMAL_TARGET || "",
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
    if (!isHt && d.CFG_UFCS_ENABLE === "1") {
      if (d.HOOK_LOADED !== "1") {
        addNotice("warn", "内核辅助模块未加载，满充票拦截/阶梯改写均不可用（不影响关闭 UFCS）。");
      } else if (d.FULL_HOOK !== "1") {
        addNotice("warn", "满充票拦截未开启（full_hook=0），PPS/UFCS 可能在 4500mV 附近误判满充而掉回 5V。");
      }
    }
    if (isHt) {
      var mxT = (num(d.CFG_ENGAGE_MAX_TEMP, 500) / 10).toFixed(1);
      var rsT = (num(d.CFG_ENGAGE_RESUME_TEMP, 480) / 10).toFixed(1);
      addNotice("warn", "当前已触发高温退回（≥" + mxT + "°C），强控节点已清零且关闭 cvchg，完全交还原厂；降温至 " + rsT + "°C 以下自动恢复。");
    }
    if (d.CTL_PHASE === "failsafe") {
      var recMv = num(d.CFG_FAILSAFE_RECOVER_MV, 4200);
      addNotice("danger", "已触发 FAILSAFE 过压锁存保护（CHG_DISABLE=1），需单芯电压回落至 " + recMv + "mV 以下或物理拔线恢复。");
    }
    var protoConflict = d.WIRED_ONLINE === "1" && (
      (d.CHARGE_TYPE === "15" && d.CFG_UFCS_ENABLE === "0") ||
      (d.CHARGE_TYPE === "14" && d.CFG_VOOC_ENABLE === "0") ||
      (d.CHARGE_TYPE === "8"  && d.CFG_PPS_ENABLE === "0")
    );
    if (protoConflict) {
      var curProtoName = PROTO_MAP[d.CHARGE_TYPE] || ("type=" + d.CHARGE_TYPE);
      if (isHt) {
        addNotice("warn", "当前协议与配置不一致，需重新拔插生效（当前 " + curProtoName + "；高温退回原厂期间配置将在降温恢复后生效）。");
      } else {
        addNotice("warn", "当前协议与配置不一致，需重新拔插生效（当前仍为 " + curProtoName + "）。");
      }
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
    d.CFG_UFCS_ENABLE = d.CFG_UFCS_ENABLE === "0" ? "0" : "1";
    d.CFG_VOOC_ENABLE = d.CFG_VOOC_ENABLE === "0" ? "0" : "1";
    d.CFG_PPS_ENABLE  = d.CFG_PPS_ENABLE  === "0" ? "0" : "1";
    var isHt = d.CTL_PHASE === "high_temp" || d.HT_HOLD === "1";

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
    $("hookChip").textContent = d.FULL_HOOK === "1" ? ("满充票拦截 " + (fullBlocked(d) || 0)) : (isHt ? "钩子 高温退回" : "钩子 未生效");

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

    // 智能温控（闭环）状态
    $("curveCeilBadge").textContent = "当前温限 " + effCeil + " mA";
    if ($("thermalTemp")) $("thermalTemp").textContent = (num(d.BATT_TEMP, 0) / 10).toFixed(1);
    if ($("thermalTargetVal")) $("thermalTargetVal").textContent = (num(d.CFG_THERMAL_TARGET, 450) / 10).toFixed(1);
    if ($("thermalCeil")) $("thermalCeil").textContent = (d.DYN_CEILING && num(d.DYN_CEILING, 0) > 0) ? d.DYN_CEILING : "—";
    if ($("thermalPred")) $("thermalPred").textContent = (d.THERMAL_PRED && num(d.THERMAL_PRED, 0) > 0) ? (num(d.THERMAL_PRED, 0) / 10).toFixed(1) : "—";
    if (protoConflict) {
      var curProtoName = PROTO_MAP[d.CHARGE_TYPE] || ("type=" + d.CHARGE_TYPE);
      if (isHt) {
        addNotice("warn", "当前协议与配置不一致，需重新拔插生效（当前 " + curProtoName + "；高温退回原厂期间配置将在降温恢复后生效）。");
      } else {
        addNotice("warn", "当前协议与配置不一致，需重新拔插生效（当前仍为 " + curProtoName + "）。");
      }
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
    d.CFG_UFCS_ENABLE = d.CFG_UFCS_ENABLE === "0" ? "0" : "1";
    d.CFG_VOOC_ENABLE = d.CFG_VOOC_ENABLE === "0" ? "0" : "1";
    d.CFG_PPS_ENABLE  = d.CFG_PPS_ENABLE  === "0" ? "0" : "1";
    var isHt = d.CTL_PHASE === "high_temp" || d.HT_HOLD === "1";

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
    $("hookChip").textContent = d.FULL_HOOK === "1" ? ("满充票拦截 " + (fullBlocked(d) || 0)) : (isHt ? "钩子 高温退回" : "钩子 未生效");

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

    // 智能温控（闭环）状态
    $("curveCeilBadge").textContent = "当前温限 " + effCeil + " mA";
    if ($("thermalTemp")) $("thermalTemp").textContent = (num(d.BATT_TEMP, 0) / 10).toFixed(1);
    if ($("thermalTargetVal")) $("thermalTargetVal").textContent = (num(d.CFG_THERMAL_TARGET, 450) / 10).toFixed(1);
    if ($("thermalCeil")) $("thermalCeil").textContent = (d.DYN_CEILING && num(d.DYN_CEILING, 0) > 0) ? d.DYN_CEILING : "—";
    if ($("thermalPred")) $("thermalPred").textContent = (d.THERMAL_PRED && num(d.THERMAL_PRED, 0) > 0) ? (num(d.THERMAL_PRED, 0) / 10).toFixed(1) : "—";

    // Overview Switches & Protocol Disable Node States
    var ufcsOn = d.CFG_UFCS_ENABLE === "1";
    var voocOn = d.CFG_VOOC_ENABLE === "1";
    var ppsOn  = d.CFG_PPS_ENABLE === "1";
    setSwitch("ufcsSwitch", ufcsOn);
    setSwitch("voocSwitch", voocOn);
    setSwitch("ppsSwitch", ppsOn);
    setSwitch("timerResetSwitch", d.CFG_TIMER_RESET_ENABLE === "1");
    $("ufcsSwitch").disabled = false;
    $("voocSwitch").disabled = false;
    $("ppsSwitch").disabled = false;
    updateProtoRowNodeState("ufcsNodePill", ufcsOn, d.UFCS_DIS_ACTIVE, d.UFCS_DIS_VAL, isHt);
    updateProtoRowNodeState("voocNodePill", voocOn, d.VOOC_DIS_ACTIVE, d.VOOC_DIS_VAL, isHt);
    updateProtoRowNodeState("ppsNodePill",  ppsOn,  d.PPS_DIS_ACTIVE,  d.PPS_DIS_VAL,  isHt);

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
    $("pucPatched").textContent = d.PUC_PATCHED || "0";
    $("pucSkipped").textContent = d.PUC_SKIPPED || "0";
    $("ladderState").textContent = ladderStateText(d);
    var soh = String(d.BATT_SOH || "").split("|")[0];
    $("battSoh").textContent = soh && soh !== "0" ? soh + " %" : "—";
    setSwitch("ladderSwitch", d.LADDER_HOOK === "1");
    setSwitch("fullHookSwitch", d.FULL_HOOK === "1");
    $("ladderSwitch").disabled = d.HOOK_LOADED !== "1";
    $("fullHookSwitch").disabled = d.HOOK_LOADED !== "1";
    if ($("ladderResetHint")) $("ladderResetHint").textContent = ladderStateText(d);

    if (state.tab === "overview" && !state.csvLoaded && !state.csvLoading) {
      state.csvLoading = true;
      loadDiag(true).then(function () {
        state.csvLoaded = true;
        state.csvLoading = false;
      }, function () { state.csvLoading = false; });
    }

    if (!state.dirty) {
      fillTuningForm(d);
    } else {
      syncCurveSectionUi(d, false);
    }
  }

  function syncCurveSectionUi(d, updateValues) {
    if ($("inThermalTarget") && (updateValues || !state.dirty)) {
      $("inThermalTarget").value = (num(d.CFG_THERMAL_TARGET, 450) / 10).toFixed(1);
    }
    if ($("inThermalFloor") && (updateValues || !state.dirty)) {
      $("inThermalFloor").value = valOr(d.CFG_DERATE_FLOOR_MA, 910);
    }
  }

  function fillHvFields(d) {
    if (!d) return;
    var warnZone = valOr(d.CFG_WARN_ZONE, 4500);
    $("inSetpoint").value = valOr(d.CFG_SETPOINT, 4560);
    $("inPpsSetpoint").value = valOr(d.CFG_PPS_SETPOINT, 4480);
    $("inFvTarget").value = valOr(d.CFG_FV_TARGET, 4500);
    $("inWarnZone").value = warnZone;
    $("inStopZone").value = valOr(d.CFG_STOP_ZONE, 4530);
    $("inVoltMax").value = valOr(d.CFG_VOLT_MAX, 4565);
    $("inHardRed").value = valOr(d.CFG_HARD_RED, 4570);
    $("inFailsafe").value = valOr(d.CFG_FAILSAFE, 4575);
    $("inFsHold").value = valOr(d.CFG_FAILSAFE_HOLD_TICKS, 3);
    syncFsRecoverMax(warnZone);
    $("inFsRecover").value = valOr(d.CFG_FAILSAFE_RECOVER_MV, 4200);
  }

  function fillTuningForm(d) {
    syncCurveSectionUi(d, true);

    $("inEngageMaxTemp").value = (num(d.CFG_ENGAGE_MAX_TEMP, 500) / 10).toFixed(1);
    $("inEngageResumeTemp").value = (num(d.CFG_ENGAGE_RESUME_TEMP, 480) / 10).toFixed(1);

    $("inCapMax").value = valOr(d.CFG_CAP_MAX, 12500);
    $("inUfcsCap").value = valOr(d.CFG_UFCS_CAP_100W, 9100);
    $("inPpsCapMax").value = valOr(d.CFG_PPS_CAP_MAX, 5000);
    $("inSocCv").value = valOr(d.CFG_SOC_CV_ONLY, 85);
    $("inVbatCv").value = valOr(d.CFG_VBAT_CV_ONLY, 4560);
    $("inMaxReengage").value = valOr(d.CFG_MAX_REENGAGE, 3);

    $("inTrInterval").value = valOr(d.CFG_TIMER_RESET_INTERVAL, 180);
    $("inTrSoc").value = valOr(d.CFG_TIMER_RESET_SOC, 80);
    $("inTrMax").value = valOr(d.CFG_TIMER_RESET_MAX, 8);
    $("inTrPulse").value = valOr(d.CFG_TIMER_RESET_PULSE_MS, 2000);
    $("inTrMargin").value = valOr(d.CFG_TIMER_RESET_VBAT_MARGIN, 50);

    $("inKp").value = valOr(d.CFG_KP, 2);
    $("inKi").value = valOr(d.CFG_KI, 1);
    $("inKd").value = valOr(d.CFG_KD, 6);
    $("inTermCurr").value = valOr(d.CFG_TERM_CURR, 1100);
    $("inFullHookTemp").value = valOr(d.CFG_FULL_HOOK_MAX_TEMP, 500);
    $("inRampCoarse").value = valOr(d.CFG_RAMP_COARSE_MA, 500);
    $("inRampPct").value = valOr(d.CFG_RAMP_COARSE_BELOW_PCT, 85);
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

  async function loadStatus(force) {
    if (csvScrubbing) return;
    if (polling && !force) return;
    polling = true;
    var myStatusGen = ++statusGen;
    var startMutGen = mutationGen;
    try {
      var res = await execAsync(sh("status"));
      if (myStatusGen !== statusGen || startMutGen !== mutationGen) return;
      var kv = parseKV(res.out);
      if (kv.RESULT === "ok") {
        renderStatus(kv);
      } else {
        $("phasePill").className = "status-pill offline";
        $("phaseText").textContent = hasKsu() ? "读取失败" : "预览模式";
        renderNotices({});
      }
    } finally {
      if (myStatusGen === statusGen) polling = false;
    }
  }

  async function applyConfPairs(pairs, opts) {
    opts = opts || {};
    if (!opts.quiet) setBusy(true);
    mutationGen++;
    try {
      var res = await execAsync(sh("set_conf " + pairs.join(" ")));
      var kv = parseKV(res.out);
      if (kv.RESULT === "ok") {
        if (kv.DEFERRED_HIGH_TEMP === "1") {
          toast("配置已保存；当前处于高温退回原厂状态，降温恢复后自动生效");
        } else if (kv.REPLUG_REQUIRED === "1") {
          toast("配置已保存，请物理重新拔插充电器使其生效");
        } else {
          toast("配置已应用并生效");
        }
        if (!opts.keepDirty) setDirty(false);
        await loadStatus(true);
        return true;
      } else {
        toast(formatCmdError(res, kv, "保存失败"));
        if (opts.revertOnFail) await loadStatus(true);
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
    var subEl = $("nodesSubtitle");
    if (subEl && favs.length > 0) {
      subEl.textContent = favs.length + " 个核心强控节点实时状态";
    }
    if (!host.childNodes.length) {
      var empty = document.createElement("div");
      empty.className = "empty-tip";
      empty.textContent = "未能读取节点信息";
      host.appendChild(empty);
    }
  }

  function renderCsvSelectFromLinesRaw(lines) {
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

  // 把 CSV 列表同步到新的底部弹层；返回当前选中文件名
  function syncCsvSheet(lines, current) {
    var list = [], i;
    for (i = 0; i < lines.length; i++) if (lines[i].indexOf("CSV=") === 0) list.push(lines[i].slice(4).split("|"));
    var box = $("csvOptions");
    if (box) {
      box.textContent = "";
      for (i = 0; i < list.length; i++) {
        var nm = list[i][0], rows = list[i][1] || 0;
        var btn = document.createElement("button");
        btn.type = "button";
        btn.className = "mx-opt";
        btn.setAttribute("role", "option");
        btn.setAttribute("data-v", nm);
        btn.setAttribute("aria-selected", nm === current ? "true" : "false");
        btn.innerHTML = '<span class="mx-opt__check"><svg viewBox="0 0 26 26" aria-hidden="true">' +
          '<path d="M5.061 13.464 L10.725 18.943 L20.429 7.429" fill="none" stroke="currentColor" ' +
          'stroke-width="3.25" stroke-linecap="round" stroke-linejoin="round" pathLength="1"/></svg></span>' +
          '<span class="mx-opt__text"><span class="mx-opt__title"></span><span class="mx-opt__summary"></span></span>';
        btn.querySelector(".mx-opt__title").textContent = nm;
        btn.querySelector(".mx-opt__summary").textContent = rows + " 行";
        btn.addEventListener("click", function () {
          var v = this.getAttribute("data-v");
          var sel = $("csvSelect");
          if (sel) sel.value = v;
          markCsvSelected();
          closeCsvSheet();
          loadCsvData(v);
        });
        box.appendChild(btn);
      }
    }
    var lbl = $("csvSelectValue");
    if (lbl) lbl.textContent = current || "—";
    var sm = $("csvSelectSummary");
    if (sm) {
      var cur = null;
      for (i = 0; i < list.length; i++) if (list[i][0] === current) cur = list[i];
      sm.textContent = cur ? (cur[1] || 0) + " 行 · 共 " + list.length + " 份会话" : "选择要绘制的 CSV 记录";
    }
    return current || "";
  }

  function markCsvSelected() {
    var sel = $("csvSelect");
    var cur = sel ? sel.value : "";
    var box = $("csvOptions");
    if (!box) return;
    var opts = box.children;
    for (var i = 0; i < opts.length; i++) {
      opts[i].setAttribute("aria-selected", opts[i].getAttribute("data-v") === cur ? "true" : "false");
    }
    if ($("csvSelectValue")) $("csvSelectValue").textContent = cur || "—";
  }

  var csvSheetBusy = false;
  function openCsvSheet() {
    if (csvSheetBusy) return;
    var layer = $("csvSheet");
    if (!layer || !$("csvOptions").children.length) { toast("暂无充电会话记录"); return; }
    var sheet = layer.querySelector(".mx-sheet");
    markCsvSelected();
    layer.hidden = false;
    $("csvSelectTrigger").setAttribute("aria-expanded", "true");
    document.documentElement.classList.add("modal-open");
    var started = false;
    function startAnim() {
      if (started) return;
      started = true;
      layer.classList.add("is-open");
      sheet.classList.add("is-in");
      var cur = $("csvOptions").querySelector('[aria-selected="true"]');
      if (cur && cur.scrollIntoView) cur.scrollIntoView({ block: "center" });
    }
    requestAnimationFrame(function () { requestAnimationFrame(startAnim); });
    setTimeout(startAnim, 32);   // 兜底：页面在后台时 rAF 不触发，避免弹层永远停在屏幕外
  }
  function closeCsvSheet() {
    var layer = $("csvSheet");
    if (!layer || layer.hidden || csvSheetBusy) return;
    csvSheetBusy = true;
    var sheet = layer.querySelector(".mx-sheet");
    sheet.classList.remove("is-in");
    sheet.classList.add("is-out");
    layer.classList.remove("is-open");
    setTimeout(function () {
      layer.hidden = true;
      sheet.classList.remove("is-out");
      document.documentElement.classList.remove("modal-open");
      if ($("csvSelectTrigger")) $("csvSelectTrigger").setAttribute("aria-expanded", "false");
      csvSheetBusy = false;
    }, 270);
  }

  function renderCsvSelectFromLines(lines) {
    var v = renderCsvSelectFromLinesRaw(lines);
    syncCsvSheet(lines, v);
    return v;
  }

  async function loadDiag(includeCsvChart) {
    var res = await execAsync(sh("diag"));
    var kv = parseKV(res.out);
    if (kv.RESULT !== "ok") {
      if (hasKsu()) toast(formatCmdError(res, kv, "加载诊断信息失败"));
      return;
    }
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
    var kv = parseKV(res.out);
    if (kv.RESULT !== "ok") {
      if (hasKsu()) toast(formatCmdError(res, kv, "读取节点失败"));
      return false;
    }
    renderNodesFromLines(String(res.out || "").split(/\r?\n/));
    return true;
  }

  async function loadLogs() {
    var res = await execAsync(sh("logs 120"));
    var kv = parseKV(res.out);
    if (kv.RESULT !== "ok") {
      if (hasKsu()) toast(formatCmdError(res, kv, "读取日志失败"));
      return false;
    }
    state.rawLogs = kv._BODY || "(暂无日志)";
    renderLogs();
    return true;
  }

  function renderLogs() {
    var lines = String(state.rawLogs || "").split(/\r?\n/);
    var f = state.logFilter;
    var filtered = [];
    for (var i = 0; i < lines.length; i++) {
      var l = lines[i];
      if (!l) continue;
      if (f === "events") {
        if (/ENGAGE|CAP |CV_ONLY|HIGH_TEMP_RELEASE|HIGH_TEMP_HOLD|HIGH_TEMP_BOOT_HOLD|HIGH_TEMP_RESUME|TIMER_RESET|TERMINATE|PROTO_SWITCH|PROTOCOLS_SWITCH|UFCS_ENABLE|VOOC_ENABLE|PPS_ENABLE|ALL_PROTOCOLS_DISABLED|start /.test(l)) filtered.push(l);
      } else if (f === "warn") {
        if (/FAILSAFE|HARD_RED|EMERG|BUS_DROP|HIGH_TEMP_RELEASE|HIGH_TEMP_HOLD|HIGH_TEMP_BOOT_HOLD|ALL_PROTOCOLS_DISABLED|STOP_AND_CLEAR|FAIL|ERROR|MISSING|REPLUG|RELEASE_ALL|CLEANUP/.test(l)) filtered.push(l);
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
      // 跳过表头/init 行/空行：SOC 与 VBAT 必须是纯数字且电压 > 0，
      // 否则会生成一个"电流 0、功率 0、温度 0"的假点（既污染极值标注也会让曲线末端掉到 0）
      var s0 = String(c[0] || "").trim(), s1 = String(c[1] || "").trim(), s2 = String(c[2] || "").trim();
      if (!/^[0-9]+(\.[0-9]+)?$/.test(s0) || !/^[0-9]+$/.test(s1) || !/^[0-9]+$/.test(s2)) continue;
      if (Number(s2) <= 0) continue;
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
    var badRows = num(kv.BAD_ROWS, 0);
    grid.appendChild(createKvCell("等效容量与事件", fccVal, "保护 " + valOr(kv.PROTECT_HITS, 0) + " · TR " + valOr(kv.TIMER_DONE, 0) + " · CV " + cvText + (badRows > 0 ? " · 坏行 " + badRows + " 已跳过" : "")));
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
      var friendly = "";
      var mAdj = /adj=(-?\d+)/.exec(pt.note);
      var mErr = /err=(-?\d+)/.exec(pt.note);
      if (mAdj) friendly += "每拍调整 " + (Number(mAdj[1]) > 0 ? "+" : "") + mAdj[1] + "%";
      if (mErr) friendly += (friendly ? " · " : "") + "电压误差 " + mErr[1] + " mV";
      if (friendly) {
        var noteEl = document.createElement("span");
        noteEl.className = "readout-note";
        noteEl.textContent = friendly;
        top.appendChild(noteEl);
      }
    }
    var metrics = document.createElement("div");
    metrics.className = "readout-metrics";
    var pairs = [
      ["功率(包)", pt.power.toFixed(1) + "W"],
      ["电流", pt.ibat + "mA"],
      ["单芯电压", (pt.vbat / 1000).toFixed(3) + "V"],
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

  function abbrVal(v, meta) {
    var unit = meta.unit || "";
    if (unit === "mA" && Math.abs(v) >= 1000) return (v / 1000).toFixed(2) + "A";
    if (Math.abs(v) >= 10000) return (v / 1000).toFixed(1) + "k" + unit;
    return v.toFixed(meta.dec === 3 ? 2 : (meta.dec === 1 ? 1 : 0)) + unit;
  }

  function niceCeil(v, steps) {
    for (var i = 0; i < steps.length; i++) { if (v <= steps[i]) return steps[i]; }
    var m = steps[steps.length - 1];
    return Math.ceil(v / m) * m;
  }

  // 多量纲显示策略（参考 BatteryRecorder 的做法，但修正它的问题）：
  //   左轴 = 功率(包)   —— 唯一"真轴"，也是会话主指标
  //   右轴 = 电流(包)   —— 语义**永久固定**，不再"谁先开谁占右"
  //   温度 / SOC / 电压 —— 归一化曲线，固定物理域，无刻度、只标极值
  // 这样 W÷V 反推电流的错误（BR 的 ×2 坑）也不会发生：口径在浮层与轴标题里写明。
  var CSV_FIXED_DOMAIN = {
    temp: { lo: 20, hi: 45 },
    soc: { lo: 0, hi: 100 },
    vbat: { lo: 3.0, hi: 4.5 }
  };

  // 归一化曲线的显示域：跟随本次会话数据（留 8% 余量），保证最小跨度
  function normDomain(points, key, minSpan) {
    var lo = Infinity, hi = -Infinity;
    for (var i = 0; i < points.length; i++) {
      var v = getSeriesVal(points[i], key);
      if (v < lo) lo = v;
      if (v > hi) hi = v;
    }
    if (!isFinite(lo) || !isFinite(hi)) return { lo: 0, hi: 1 };
    // 与 BatteryRecorder 一致：每条曲线严格按自身 min~max 归一化，不留余量、不做物理夹紧
    if (hi - lo < minSpan) { var mid = (hi + lo) / 2; lo = mid - minSpan / 2; hi = mid + minSpan / 2; }
    return { lo: lo, hi: hi };
  }

  // 降采样：时间桶内保留 首/最小/最大/末 四个真实采样点（保尖峰，绝不插值）
  function downsampleIdx(points, key, target) {
    var n = points.length;
    if (n <= target) { var all = []; for (var q = 0; q < n; q++) all.push(q); return all; }
    var buckets = Math.max(1, Math.floor(target / 4));
    var size = Math.ceil(n / buckets);
    var out = [], seen = {};
    for (var b = 0; b < n; b += size) {
      var e = Math.min(n - 1, b + size - 1);
      var iMin = b, iMax = b;
      for (var i2 = b; i2 <= e; i2++) {
        var v2 = getSeriesVal(points[i2], key);
        if (v2 < getSeriesVal(points[iMin], key)) iMin = i2;
        if (v2 > getSeriesVal(points[iMax], key)) iMax = i2;
      }
      var cand = [b, iMin, iMax, e].sort(function (x, y) { return x - y; });
      for (var c = 0; c < cand.length; c++) {
        if (!seen[cand[c]]) { seen[cand[c]] = 1; out.push(cand[c]); }
      }
    }
    return out;
  }

  // 覆盖层元素一次性创建，拖动时只改属性（不重建 DOM）
  var csvScrubEls = null;
  function buildScrubOverlay(svg) {
    var g = document.createElementNS("http://www.w3.org/2000/svg", "g");
    g.setAttribute("id", "csvScrubGroup");
    var line = document.createElementNS("http://www.w3.org/2000/svg", "line");
    line.setAttribute("stroke", "var(--mx-text-muted)");
    line.setAttribute("stroke-width", "1.2");
    line.setAttribute("stroke-dasharray", "3 2");
    line.style.display = "none";
    g.appendChild(line);
    var dots = {};
    for (var i = 0; i < CSV_SERIES_META.length; i++) {
      var k = CSV_SERIES_META[i].key;
      var cir = document.createElementNS("http://www.w3.org/2000/svg", "circle");
      cir.setAttribute("r", "3.6");
      cir.setAttribute("fill", CSV_SERIES_META[i].color);
      cir.setAttribute("stroke", "var(--mx-surface)");
      cir.setAttribute("stroke-width", "1.5");
      cir.style.display = "none";
      g.appendChild(cir);
      dots[k] = cir;
    }
    svg.appendChild(g);
    csvScrubEls = { g: g, line: line, dots: dots };
  }

  var csvReadoutEls = null;
  function syncSeriesChipsUi() {
    var bar = $("csvSeriesBar");
    if (!bar) return;
    var btns = bar.querySelectorAll(".series-chip");
    for (var i = 0; i < btns.length; i++) {
      var k = btns[i].getAttribute("data-series");
      btns[i].classList.toggle("active", !!state.csvSeries[k]);
    }
  }

  function buildReadoutDom() {
    var box = $("csvDetailReadout");
    if (!box) return;
    box.textContent = "";
    var top = document.createElement("div");
    top.className = "readout-top";
    var timeEl = document.createElement("span");
    var noteEl = document.createElement("span");
    noteEl.className = "readout-note";
    noteEl.hidden = true;
    top.appendChild(timeEl);
    top.appendChild(noteEl);
    var metrics = document.createElement("div");
    metrics.className = "readout-metrics";
    var vals = {};
    var spec = [["power", "功率(包)", "W"], ["ibat", "电流", "mA"], ["vbat", "单芯电压", "V"], ["temp", "温度", "°C"], ["vbus", "VBUS", "V"], ["target", "目标电流", "mA"]];
    for (var i = 0; i < spec.length; i++) {
      var wrap = document.createElement("span");
      var em = document.createElement("span");
      em.className = "ro-k";
      em.textContent = spec[i][1] + " ";
      var b = document.createElement("b");
      wrap.appendChild(em);
      wrap.appendChild(b);
      metrics.appendChild(wrap);
      vals[spec[i][0]] = b;
    }
    box.appendChild(top);
    box.appendChild(metrics);
    csvReadoutEls = { box: box, timeEl: timeEl, noteEl: noteEl, vals: vals };
  }

  // 温度轴：按 20℃ 档位吸附（BatteryRecorder 的 computeTempAxisRange 思路），
  // 避免"37.9→41.7℃"这种 4℃ 变化被拉满整个高度
  function tempBucketDomain(points) {
    var lo = Infinity, hi = -Infinity;
    for (var i = 0; i < points.length; i++) {
      var v = points[i].temp;
      if (v < lo) lo = v;
      if (v > hi) hi = v;
    }
    if (!isFinite(lo) || !isFinite(hi)) return { lo: 20, hi: 60 };
    var a2 = Math.floor(lo / 20) * 20, b2 = Math.ceil(hi / 20) * 20;
    if (b2 - a2 < 20) b2 = a2 + 20;
    return { lo: a2, hi: b2 };
  }

  function renderCsvDetailChart() {
    var svg = $("csvDetailSvg");
    if (!svg) return;
    var detail = state.csvDetail;
    var points = detail ? detail.points : [];
    var kv = detail ? detail.kv : {};
    if (!points.length) {
      csvDetailPlot = null;
      csvScrubEls = null;
      svg.innerHTML = '<text x="180" y="102" text-anchor="middle" fill="var(--mx-text-muted)" font-size="12">该会话暂无有效采样点</text>';
      updateCsvScrubVisual();
      return;
    }
    var active = [];
    for (var si = 0; si < CSV_SERIES_META.length; si++) {
      if (state.csvSeries[CSV_SERIES_META[si].key]) active.push(CSV_SERIES_META[si]);
    }
    if (!active.length) active.push(CSV_SERIES_META[0]);

    var W = 360, H = 198, padL = 21, padR = 10, padT = 27, padB = 20;
    var plotW = W - padL - padR, plotH = H - padT - padB;

    var maxP = 0;
    for (var k = 0; k < points.length; k++) if (points[k].power > maxP) maxP = points[k].power;
    maxP = Math.max(maxP, num(kv.PEAK_W, 0));
    // 覆盖到 200W（本机峰值 124W），4 等分后每格都是整数
    var axP = niceCeil(maxP * 1.06, [20, 30, 40, 60, 80, 100, 120, 140, 160, 200]);
    // 与 BatteryRecorder 一致：SOC 固定 0~100、单芯电压固定 2.8~5.0V、
    // 温度按 20℃ 档位、电流按自身 min~max（BR 不显示电流，这条是我们自己的取舍）
    var domains = { temp: tempBucketDomain(points), soc: { lo: 0, hi: 100 }, vbat: { lo: 2.8, hi: 5.0 }, current: { lo: 0, hi: niceCeil(Math.max(1000, (function () {
      var mx = 0; for (var ci2 = 0; ci2 < points.length; ci2++) if (points[ci2].ibat > mx) mx = points[ci2].ibat;
      return mx * 1.05;
    })()), [2000, 4000, 6000, 8000, 10000, 12000, 14000]) } };

    var t0 = points[0].ts, t1 = points[points.length - 1].ts;
    var useTs = points.length > 1 && t1 > t0 && t0 > 0;
    var px = [], ysArr = {};
    for (var aj = 0; aj < active.length; aj++) ysArr[active[aj].key] = [];
    for (var p2 = 0; p2 < points.length; p2++) {
      var pt = points[p2];
      var rx = points.length === 1 ? 0.5 : (useTs ? ((pt.ts - t0) / (t1 - t0)) : (p2 / (points.length - 1)));
      rx = Math.max(0, Math.min(1, rx));
      var x = padL + rx * plotW;
      px.push(x);
      for (var aj2 = 0; aj2 < active.length; aj2++) {
        var mm = active[aj2], val, ry;
        if (mm.key === "power") { val = pt.power; ry = val / axP; }
        else { var d = domains[mm.key] || { lo: 0, hi: 1 }; val = getSeriesVal(pt, mm.key); ry = (val - d.lo) / (d.hi - d.lo || 1); }
        ry = Math.max(0, Math.min(1, ry));
        // 功率用整轴；其余系列归一化后在绘图区 90% 高度内展开（顶部留白，避免与轴标题打架）
        var yy2 = (mm.key === "power") ? (H - padB - ry * plotH) : (padT + (1 - ry) * plotH * 0.92);
        ysArr[mm.key].push(yy2);
      }
    }
    csvDetailPlot = { W: W, H: H, padL: padL, padR: padR, padT: padT, padB: padB, active: active, px: px, ys: ysArr, rect: null };

    var html = [];
    for (var g2 = 0; g2 <= 4; g2++) {
      var gy = padT + (g2 / 4) * plotH;
      html.push('<line x1="' + padL + '" y1="' + gy.toFixed(1) + '" x2="' + (W - padR) + '" y2="' + gy.toFixed(1) + '" stroke="var(--mx-border)" stroke-width="1"/>');
    }
    if (state.csvSeries.power) {
      for (var gl = 0; gl <= 4; gl++) {
        var lv = axP * (4 - gl) / 4;
        html.push('<text x="' + (padL - 4) + '" y="' + (padT + (gl / 4) * plotH + 3).toFixed(1) + '" text-anchor="end" fill="var(--mx-text-muted)" font-size="9">' + Math.round(lv) + '</text>');
      }
      html.push('<text x="2" y="9" text-anchor="start" fill="var(--mx-text-muted)" font-size="9" font-weight="600">功率 W</text>');
    }

    // 降采样后绘制（保尖峰），但命中/读数仍用全量真实点
    for (var ci = 0; ci < active.length; ci++) {
      var m2 = active[ci];
      var idxs = downsampleIdx(points, m2.key, 600);
      var buf = [];
      for (var ii = 0; ii < idxs.length; ii++) buf.push(px[idxs[ii]].toFixed(1) + "," + ysArr[m2.key][idxs[ii]].toFixed(1));
      html.push('<polyline fill="none" stroke="' + m2.color + '" stroke-width="' + (m2.key === "power" ? 1.6 : 1.1) + '" stroke-linejoin="round" stroke-linecap="round" points="' + buf.join(" ") + '"/>');
    }

    // 各系列最高/最低点标注（同侧按系列序号错行，避免堆在一起）
    var placed = [];
    for (var ti = 0; ti < active.length; ti++) {
      var mm2 = active[ti];
      var hiIdx = -1, loIdx = -1, hiV = -Infinity, loV = Infinity;
      for (var qi = 0; qi < points.length; qi++) {
        var qv = getSeriesVal(points[qi], mm2.key);
        if (qv > hiV) { hiV = qv; hiIdx = qi; }
        if (qv < loV) { loV = qv; loIdx = qi; }
      }
      var tagAt = function (idx2, isMax) {
        if (idx2 < 0 || ysArr[mm2.key][idx2] === undefined) return;
        var yy = ysArr[mm2.key][idx2];
        var v = getSeriesVal(points[idx2], mm2.key);
        var txt = mm2.key === "power" ? v.toFixed(1) + "W"
          : mm2.key === "current" ? Math.round(v) + "mA"
          : mm2.key === "temp" ? v.toFixed(1) + "℃"
          : mm2.key === "soc" ? Math.round(v) + "%"
          : v.toFixed(3) + "V";
        html.push('<circle cx="' + px[idx2].toFixed(1) + '" cy="' + yy.toFixed(1) + '" r="2.4" fill="' + mm2.color + '"/>');
        var tx = Math.max(padL + 20, Math.min(W - padR - 18, px[idx2]));
        // 先贴着点放；只有和已放置的标签撞车时才顺移，尽量别离开曲线
        var topL = padT + 4, botL = H - padB + 2;
        var ty = isMax ? (yy - 5) : (yy + 9);
        for (var attempt = 0; attempt < 4; attempt++) {
          var clash = false;
          for (var qq = 0; qq < placed.length; qq++) {
            if (Math.abs(placed[qq].y - ty) < 8 && Math.abs(placed[qq].x - tx) < 46) { clash = true; break; }
          }
          if (!clash) break;
          ty += isMax ? -9 : 9;
        }
        if (ty > botL) ty = yy - 5;
        if (ty < topL) ty = yy + 9;
        ty = Math.max(topL, Math.min(botL, ty));
        placed.push({ x: tx, y: ty });
        html.push('<text x="' + tx.toFixed(1) + '" y="' + ty.toFixed(1) + '" text-anchor="middle" fill="' + mm2.color + '" font-size="8" font-weight="700">' + txt + '</text>');
      };
      tagAt(hiIdx, true);
      if (loIdx !== hiIdx) tagAt(loIdx, false);
    }

    var xShort = (t1 - t0) < 120;
    var fmtX = function (ts) { var s = fmtClock(ts, false); return xShort ? s : s.slice(0, 5); };
    html.push('<text x="' + padL + '" y="' + (H - 5) + '" text-anchor="start" fill="var(--mx-text-muted)" font-size="9.5">' + fmtX(t0) + '</text>');
    if (points.length > 2) {
      var midTs = useTs ? (t0 + (t1 - t0) * 0.5) : points[Math.floor(points.length / 2)].ts;
      html.push('<text x="' + (padL + plotW / 2).toFixed(1) + '" y="' + (H - 5) + '" text-anchor="middle" fill="var(--mx-text-muted)" font-size="9.5">' + fmtX(midTs) + '</text>');
    }
    html.push('<text x="' + (W - padR) + '" y="' + (H - 5) + '" text-anchor="end" fill="var(--mx-text-muted)" font-size="9.5">' + fmtX(t1) + '</text>');

    if ($("csvAxisNote")) {
      var parts = [];
      if (state.csvSeries.power) parts.push("左轴 功率(包) 0–" + axP + "W");
      if (state.csvSeries.current) parts.push("电流 0–" + Math.round(domains.current.hi) + "mA");
      if (state.csvSeries.temp) parts.push("温度 " + domains.temp.lo + "–" + domains.temp.hi + "℃ 档");
      if (state.csvSeries.soc) parts.push("SOC 0–100%");
      if (state.csvSeries.vbat) parts.push("电压 2.8–5.0V(单芯)");
      $("csvAxisNote").textContent = "显示口径：" + parts.join("　·　");
    }

    svg.innerHTML = html.join("");
    buildScrubOverlay(svg);
  }

  function updateCsvScrubVisual() {
    var els = csvScrubEls;
    if (!els) { renderCsvDetailReadout(); return; }
    var plot = csvDetailPlot;
    var idx = state.csvScrubIdx;
    if (!plot || idx === null || idx < 0 || idx >= plot.px.length) {
      els.line.style.display = "none";
      for (var dk in els.dots) if (els.dots.hasOwnProperty(dk)) els.dots[dk].style.display = "none";
      renderCsvDetailReadout();
      return;
    }
    var xv = plot.px[idx];
    els.line.setAttribute("x1", xv.toFixed(1));
    els.line.setAttribute("x2", xv.toFixed(1));
    els.line.setAttribute("y1", plot.padT);
    els.line.setAttribute("y2", plot.H - plot.padB);
    els.line.style.display = "";
    var act = {};
    for (var i = 0; i < plot.active.length; i++) act[plot.active[i].key] = 1;
    for (var k2 in els.dots) {
      if (!els.dots.hasOwnProperty(k2)) continue;
      if (act[k2] && plot.ys[k2] && plot.ys[k2][idx] !== undefined) {
        els.dots[k2].setAttribute("cx", xv.toFixed(1));
        els.dots[k2].setAttribute("cy", plot.ys[k2][idx].toFixed(1));
        els.dots[k2].style.display = "";
      } else {
        els.dots[k2].style.display = "none";
      }
    }
    renderCsvDetailReadout();
  }

  function friendlyNote(note) {
    var s = "";
    var mAdj = /adj=(-?\d+)/.exec(note || "");
    var mErr = /err=(-?\d+)/.exec(note || "");
    if (mAdj) s += "每拍调整 " + (Number(mAdj[1]) > 0 ? "+" : "") + mAdj[1] + "%";
    if (mErr) s += (s ? " · " : "") + "电压误差 " + mErr[1] + " mV";
    return s;
  }

  function renderCsvDetailReadout() {
    if (!csvReadoutEls) buildReadoutDom();
    var R = csvReadoutEls;
    if (!R) return;
    var detail = state.csvDetail;
    var idx = state.csvScrubIdx;
    if (!detail || !detail.points.length || idx === null || idx < 0 || idx >= detail.points.length) {
      R.box.classList.remove("active");
      R.timeEl.textContent = "触摸图表查看详细数据";
      R.noteEl.hidden = true;
      for (var z in R.vals) if (R.vals.hasOwnProperty(z)) R.vals[z].textContent = "—";
      return;
    }
    var pt = detail.points[idx];
    R.box.classList.add("active");
    R.timeEl.textContent = fmtClock(pt.ts, false) + " · SOC " + pt.soc + "% · " + (PROTO_MAP[pt.chgtype] || (pt.chgtype || "—"));
    if (pt._nf === undefined) pt._nf = friendlyNote(pt.note);
    R.noteEl.textContent = pt._nf;
    R.noteEl.hidden = !pt._nf;
    R.vals.power.textContent = pt.power.toFixed(1);
    R.vals.ibat.textContent = pt.ibat;
    R.vals.vbat.textContent = (pt.vbat / 1000).toFixed(3);
    R.vals.temp.textContent = pt.temp.toFixed(1);
    R.vals.vbus.textContent = (pt.vbus / 1000).toFixed(2);
    R.vals.target.textContent = pt.target;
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
    try { renderCsvDetailChart(); } catch (e) { csvDetailPlot = null; }
    $("csvModalBackdrop").hidden = false;
    syncScrollLock();
  }

  function closeCsvModal() {
    var bd = $("csvModalBackdrop");
    if (bd) bd.hidden = true;
    csvScrubbing = false;
    scrubPending = false;
    if (csvDetailPlot) csvDetailPlot.rect = null;
    syncScrollLock();
  }

  function scrubCsvAtClientX(clientX) {
    if (!csvDetailPlot || !csvDetailPlot.px || !csvDetailPlot.px.length) return;
    var svg = $("csvDetailSvg");
    if (!svg) return;
    var rect = csvDetailPlot.rect;
    if (!rect || !rect.width) { rect = dSvgRect(svg); csvDetailPlot.rect = rect; }
    if (!rect.width) return;
    var svgX = ((clientX - rect.left) / rect.width) * csvDetailPlot.W;
    var bestIdx = 0;
    var bestDist = Infinity;
    var pxs = csvDetailPlot.px;
    for (var i = 0; i < pxs.length; i++) {
      var d = Math.abs(pxs[i] - svgX);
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
    state.csvPoints = points;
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

  var tabScroll = { overview: 0, tuning: 0, diag: 0 };
  function switchTab(tab) {
    if (state.tab === tab) return;
    var appEl = $("app");
    if (appEl) tabScroll[state.tab] = appEl.scrollTop;
    state.tab = tab;
    var panels = document.querySelectorAll(".tab-panel");
    for (var i = 0; i < panels.length; i++) {
      var on = panels[i].id === "tab-" + tab;
      if (on) {
        panels[i].classList.remove("active");
        void panels[i].offsetWidth;          // 强制 reflow，让进场动画可重播
        panels[i].classList.add("active");
      } else {
        panels[i].classList.remove("active");
      }
    }
    if (appEl) {
      var maxS = Math.max(0, appEl.scrollHeight - appEl.clientHeight);
      appEl.scrollTop = Math.min(tabScroll[tab] || 0, maxS);   // 绘制前设回，避免"瞬移"
    }
    var navs = document.querySelectorAll(".nav-item");
    for (var j = 0; j < navs.length; j++) {
      navs[j].classList.toggle("active", navs[j].getAttribute("data-tab") === tab);
    }
    if (tab === "overview" && state.csvLoaded) {
      setTimeout(function () { try { renderCsvChart(state.csvPoints || []); } catch (e) {} }, 30);
    }
    if (tab === "diag") {
      var needChart = !state.csvLoaded;
      state.csvLoaded = true;
      requestAnimationFrame(function () {
        setTimeout(function () { loadDiag(needChart); }, 0);
      });
    }
  }

  // 首次触摸时尝试进入全屏（隐藏状态栏/任务栏）；WebView 不支持则静默失败
  function tryFullscreen() {
    try {
      if (document.fullscreenElement) return;
      var el = document.documentElement;
      if (!el.requestFullscreen) return;
      var pr = el.requestFullscreen({ navigationUI: "hide" });
      if (pr && pr.catch) pr.catch(function () {});
    } catch (e) {}
  }

  function initTheme() {
    // 与「一加13解容」一致：默认完全跟随系统（不持久化），只有本次会话手动切过才覆盖
    // 这样系统切换深色时页面会自动跟随，不会因为上次点过按钮而"卡"在某个主题
    // 三态循环：跟随系统 -> 浅色 -> 深色 -> 跟随系统
    $("themeBtn").addEventListener("click", function () {
      var cur = document.documentElement.getAttribute("data-theme") || "auto";
      var next = cur === "auto" ? "light" : (cur === "light" ? "dark" : "auto");
      if (next === "auto") {
        document.documentElement.removeAttribute("data-theme");
        toast("已跟随系统外观");
      } else {
        document.documentElement.setAttribute("data-theme", next);
        toast(next === "dark" ? "已切换暗色主题" : "已切换亮色主题");
      }
    });
  }

  function bindEvents() {
    // 面板级事件委托：任何输入变动都标记 dirty（避免个别输入没绑上监听时保存栏不出现）
  (function bindDirtyDelegation() {
    var panel = $("tab-tuning");
    if (!panel) return;
    panel.addEventListener("input", function () { if (!state.dirty) setDirty(true); }, true);
    panel.addEventListener("change", function () { if (!state.dirty) setDirty(true); }, true);
    // 开关/分段按钮是 <button>，改状态时不触发 input/change，要单独兜
    panel.addEventListener("click", function (e) {
      var t = e.target;
      while (t && t !== panel && !(t.classList && (t.classList.contains("miuix-switch") || t.classList.contains("seg-btn")))) t = t.parentElement;
      if (t && t !== panel && !state.dirty) setDirty(true);
    }, true);
  })();

  // Bottom nav
    var navs = document.querySelectorAll(".nav-item");
    for (var i = 0; i < navs.length; i++) {
      navs[i].addEventListener("click", function () {
        switchTab(this.getAttribute("data-tab"));
      });
    }

    $("refreshBtn").addEventListener("click", function () {
      loadStatus(true);
      if (state.tab === "diag") { loadDiag(true); }
      toast("已刷新");
    });

    function handleProtoSwitchClick(cfgKey, switchId) {
      if (!state.status) return;
      var curU = state.status.CFG_UFCS_ENABLE === "0" ? "0" : "1";
      var curV = state.status.CFG_VOOC_ENABLE === "0" ? "0" : "1";
      var curP = state.status.CFG_PPS_ENABLE === "0" ? "0" : "1";
      var curVal = state.status[cfgKey] === "0" ? "0" : "1";
      var next = curVal === "1" ? "0" : "1";

      var nextU = cfgKey === "CFG_UFCS_ENABLE" ? next : curU;
      var nextV = cfgKey === "CFG_VOOC_ENABLE" ? next : curV;
      var nextP = cfgKey === "CFG_PPS_ENABLE" ? next : curP;

      if (nextU === "0" && nextV === "0" && nextP === "0") {
        setSwitch(switchId, curVal === "1");
        toast("至少保留一种快充协议，不能同时关闭 UFCS / VOOC / PPS");
        return;
      }

      setSwitch(switchId, next === "1");
      state.status[cfgKey] = next;
      var confKey = cfgKey.replace(/^CFG_/, "");
      applyConfPairs([confKey + "=" + next], { quiet: true, revertOnFail: true, keepDirty: true });
    }

    // Overview Switches (optimistic UI, isolated from Tab 2 dirty state)
    $("ufcsSwitch").addEventListener("click", function () {
      handleProtoSwitchClick("CFG_UFCS_ENABLE", "ufcsSwitch");
    });

    $("voocSwitch").addEventListener("click", function () {
      handleProtoSwitchClick("CFG_VOOC_ENABLE", "voocSwitch");
    });

    $("ppsSwitch").addEventListener("click", function () {
      handleProtoSwitchClick("CFG_PPS_ENABLE", "ppsSwitch");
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
      openModal("重启控制服务", "将停止当前控制器并清理全部强控节点后拉起 service.sh（开机缓冲约 25 秒）。是否继续？", async function () {
        setBusy(true);
        mutationGen++;
        try {
          var res = await execAsync(sh("restart_service"));
          var kv = parseKV(res.out);
          if (kv.RESULT !== "ok") {
            toast(formatCmdError(res, kv, "重启控制服务失败"));
            return;
          }
          toast("服务已重启，约 25 秒后重新接入监听");
          setTimeout(function () { loadStatus(true); }, 1500);
        } finally { setBusy(false); }
      });
    });

    $("stopClearBtn").addEventListener("click", function () {
      openModal("停用控充并释放节点", "将停止所有后台服务、清零全部强控 votable 节点并恢复 mmi=1，立即退回原厂充电策略（不卸载模块）。", async function () {
        setBusy(true);
        mutationGen++;
        try {
          var res = await execAsync(sh("stop_and_clear"));
          var kv = parseKV(res.out);
          if (kv.RESULT !== "ok") {
            toast(formatCmdError(res, kv, "停用控充失败"));
            await loadStatus(true);
            return;
          }
          toast("已停用控充并释放全部强控节点");
          await loadStatus(true);
        } finally { setBusy(false); }
      });
    });

    $("clearNodesBtn").addEventListener("click", async function () {
      setBusy(true);
      mutationGen++;
      try {
        var res = await execAsync(sh("clear_forces"));
        var kv = parseKV(res.out);
        if (kv.RESULT !== "ok") {
          toast(formatCmdError(res, kv, "清理节点失败"));
          return;
        }
        toast("已清理全部强控节点并恢复 mmi=1");
        await loadStatus(true);
        if (state.tab === "diag") loadNodes();
      } finally { setBusy(false); }
    });

    $("resetConfBtn").addEventListener("click", function () {
      openModal("恢复默认配置", "将把 cvchg.conf 重置为默认参数（balanced + UFCS/VOOC/PPS 全开）。确认重置？", async function () {
        setBusy(true);
        mutationGen++;
        try {
          var res = await execAsync(sh("reset_conf"));
          var kv = parseKV(res.out);
          if (kv.RESULT !== "ok") {
            toast(formatCmdError(res, kv, "恢复默认配置失败"));
            await loadStatus(true);
            return;
          }
          state.dirty = false;
          if (kv.DEFERRED_HIGH_TEMP === "1") {
            toast("已恢复默认配置；当前处于高温退回原厂状态，降温恢复后自动生效");
          } else if (kv.REPLUG_REQUIRED === "1") {
            toast("已恢复默认配置，请物理重新拔插充电器使其生效");
          } else {
            toast("已恢复默认配置");
          }
          await loadStatus(true);
        } finally { setBusy(false); }
      });
    });

    // Tuning inputs dirty detection
    var inputs = document.querySelectorAll("#tab-tuning input");
    for (var k = 0; k < inputs.length; k++) {
      inputs[k].addEventListener("input", function () { setDirty(true); });
    }
    $("inWarnZone").addEventListener("input", function () {
      var w = Number(String(this.value || "").trim());
      if (isFinite(w) && w >= 4200 && w <= 4580) {
        syncFsRecoverMax(Math.round(w));
      }
    });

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
        ["UFCS_CAP_100W", "inUfcsCap", "UFCS_CAP_100W", 1],
        ["PPS_CAP_MAX", "inPpsCapMax", "PPS_CAP_MAX", 1],
        ["SOC_CV_ONLY", "inSocCv", "SOC_CV_ONLY", 1],
        ["VBAT_CV_ONLY", "inVbatCv", "VBAT_CV_ONLY", 1],
        ["MAX_REENGAGE", "inMaxReengage", "MAX_REENGAGE", 1],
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
        ["VOTABLE_DIV", "inVotableDiv", "VOTABLE_DIV", 1],
        ["FULL_HOOK_MAX_TEMP", "inFullHookTemp", "FULL_HOOK_MAX_TEMP", 1],
        ["RAMP_COARSE_MA", "inRampCoarse", "RAMP_COARSE_MA", 1],
        ["RAMP_COARSE_BELOW_PCT", "inRampPct", "RAMP_COARSE_BELOW_PCT", 1]
      ];
      spec.push(["THERMAL_TARGET", "inThermalTarget", "目标温度", 10]);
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
      var vals = {};
      for (var sIdx = 0; sIdx < spec.length; sIdx++) {
        var row = spec[sIdx];
        var val = readNumInput(row[1], row[2], row[3]);
        if (val === null) return;
        vals[row[0]] = val;
        pairs.push(row[0] + "=" + val);
      }
      if (state.hvUnlocked && vals.FAILSAFE_RECOVER_MV > vals.WARN_ZONE) {
        toast("解锁电压 FAILSAFE_RECOVER_MV (" + vals.FAILSAFE_RECOVER_MV + "mV) 不能大于慢升区 WARN_ZONE (" + vals.WARN_ZONE + "mV)");
        return;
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
    function hookToggle(btnId, field, node, label) {
      $(btnId).addEventListener("click", async function () {
        if (!state.status) return;
        var on = state.status[field] === "1";
        var next = on ? "0" : "1";
        setBusy(true);
        mutationGen++;
        try {
          var res = await execAsync(sh("set_hook " + node + " " + next));
          var kv = parseKV(res.out);
          if (kv.RESULT !== "ok") {
            toast(formatCmdError(res, kv, (on ? "关闭" : "开启") + label + " 失败"));
            await loadStatus(true);
            return;
          }
          toast((on ? "已关闭 " : "已开启 ") + label);
          await loadStatus(true);
        } finally { setBusy(false); }
      });
    }
    hookToggle("ladderSwitch", "LADDER_HOOK", "ladder", "阶梯末档改写");
    hookToggle("fullHookSwitch", "FULL_HOOK", "full", "满充票拦截");

    $("ladderResetBtn").addEventListener("click", async function () {
      setBusy(true);
      mutationGen++;
      try {
        var res = await execAsync(sh("set_hook reset 1"));
        var kv = parseKV(res.out);
        if (kv.RESULT !== "ok") {
          toast(formatCmdError(res, kv, "重置阶梯钩子失败"));
          await loadStatus(true);
          return;
        }
        toast("已清除停写标记，拔插充电器后生效");
        await loadStatus(true);
      } finally { setBusy(false); }
    });

    $("reloadNodesBtn").addEventListener("click", async function () {
      if (await loadNodes()) toast("节点已刷新");
    });

    $("csvSelect").addEventListener("change", function () {
      loadCsvData(this.value);
    });
    $("csvSelectTrigger").addEventListener("click", openCsvSheet);
    $("csvSelectTrigger").addEventListener("keydown", function (e) {
      if (e.key === "Enter" || e.key === " ") { e.preventDefault(); openCsvSheet(); }
    });
    $("csvSheet").addEventListener("click", function (e) {
      if (e.target.hasAttribute("data-close")) closeCsvSheet();
    });
    document.addEventListener("keydown", function (e) {
      if (e.key === "Escape" && !$("csvSheet").hidden) closeCsvSheet();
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
        try { renderCsvDetailChart(); } catch (e2) { csvDetailPlot = null; }
        updateCsvScrubVisual();
      });
    }

    var dSvg = $("csvDetailSvg");
    function flushScrub() { scrubPending = false; scrubCsvAtClientX(scrubX); }
    dSvg.addEventListener("pointerdown", function (e) {
      csvScrubbing = true;
      if (csvDetailPlot) csvDetailPlot.rect = dSvgRect(dSvg);
      try { dSvg.setPointerCapture(e.pointerId); } catch (_err) {}
      scrubX = e.clientX;
      scrubPending = false;
      scrubCsvAtClientX(scrubX);
    });
    dSvg.addEventListener("pointermove", function (e) {
      if (!csvScrubbing) return;
      scrubX = e.clientX;
      if (scrubPending) return;
      scrubPending = true;
      requestAnimationFrame(flushScrub);
    });
    dSvg.addEventListener("pointerup", function () {
      csvScrubbing = false;
      if (scrubPending) flushScrub();
    });
    dSvg.addEventListener("pointercancel", function () { csvScrubbing = false; scrubPending = false; });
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
      toast(kv.RESULT === "ok" ? ("已导出: " + kv.PATH) : formatCmdError(res, kv, "导出失败"));
    });

    $("reloadLogBtn").addEventListener("click", async function () {
      if (await loadLogs()) toast("日志已刷新");
    });

    $("exportLogBtn").addEventListener("click", async function () {
      var res = await execAsync(sh("export log"));
      var kv = parseKV(res.out);
      toast(kv.RESULT === "ok" ? ("已导出: " + kv.PATH) : formatCmdError(res, kv, "导出失败"));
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

  document.addEventListener("pointerdown", function once() {
    document.removeEventListener("pointerdown", once);
    tryFullscreen();
  }, { passive: true });
  // 弹性回弹（自绘，参数取自 hybrid_mount：上限 96px / 阻力 0.5）
  function bindElasticBounce() {
    var app = $("app");
    if (!app) return;
    var MAX = 96, RES = 0.5;
    var startY = 0, dragging = false, off = 0, raf = 0, pending = 0;
    function apply() { raf = 0; app.style.transform = pending ? "translate3d(0," + pending.toFixed(1) + "px,0)" : ""; }
    function sched(v) { pending = v; if (!raf) raf = requestAnimationFrame(apply); }
    function atTop() { return app.scrollTop <= 0; }
    function atBottom() { return app.scrollTop + app.clientHeight >= app.scrollHeight - 1; }
    app.addEventListener("touchstart", function (e) {
      if (e.touches.length !== 1 || (!atTop() && !atBottom())) { dragging = false; return; }
      startY = e.touches[0].clientY; dragging = true; off = 0;
      app.style.transition = "none"; app.style.willChange = "transform";
    }, { passive: true });
    app.addEventListener("touchmove", function (e) {
      if (!dragging || e.touches.length !== 1) return;
      var dy = e.touches[0].clientY - startY;
      if (dy > 0 && atTop()) off = Math.min(dy * RES, MAX);
      else if (dy < 0 && atBottom()) off = Math.max(dy * RES, -MAX);
      else off = 0;
      sched(off);
    }, { passive: true });
    function end() {
      if (!dragging) return;
      dragging = false;
      app.style.transition = "transform .394s var(--mx-spring-bounce)";
      off = 0; sched(0);
      setTimeout(function () { app.style.transition = ""; app.style.willChange = ""; }, 420);
    }
    app.addEventListener("touchend", end, { passive: true });
    app.addEventListener("touchcancel", end, { passive: true });
  }

  // 首屏门控：等 inset 注入 + 首次数据 + 字体，再淡入，避免"加载后整页下移"
  function whenInsets(maxWaitMs) {
    return new Promise(function (resolve) {
      var t0 = Date.now();
      (function tick() {
        var cs = getComputedStyle(document.documentElement);
        var top = cs.getPropertyValue("--window-inset-top").trim();
        var bot = cs.getPropertyValue("--window-inset-bottom").trim();
        if (top || bot || Date.now() - t0 > maxWaitMs) return resolve();
        requestAnimationFrame(tick);
      })();
    });
  }
  var bootDone = false;
  function markReady() {
    if (bootDone) return;
    bootDone = true;
    requestAnimationFrame(function () {
      requestAnimationFrame(function () { document.documentElement.classList.remove("mx-boot"); });
    });
  }

  initTheme();
  bindEvents();
  bindElasticBounce();
  Promise.all([
    whenInsets(120),
    loadStatus(true).catch(function () {}),
    (document.fonts && document.fonts.ready) || Promise.resolve()
  ]).then(markReady);
  setTimeout(markReady, 900);
  document.addEventListener("pointerdown", markReady, { passive: true });
  setInterval(function () {
    if (!document.hidden && state.tab === "overview") loadStatus(false);
  }, POLL_MS);
})();
