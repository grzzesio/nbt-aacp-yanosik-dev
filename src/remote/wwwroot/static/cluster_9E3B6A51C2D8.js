// Cluster: nbt_cluster's demo and a plain 6WA's layout (nbt_remote's cluster_* messages). The demo is in RAM (gone after a
// restart): our scenes, or exactly what is set here, sent as it changes; nothing: the phone's guidance. The layout is
// kept in the package folder and sent when a slider is let go; "Revert to defaults" removes it. What the page shows is
// what nbt_cluster says it uses (its values in RAM), so its defaults are only nbt_cluster's.
var cluster_active = false, cluster_state = null, cluster_timer = null, cluster_dragging = false;
const cluster_sliders = [   // the layout's values: key, label, min, max
    ["dx", "[[Drawing: left / right]]", -80, 80], ["dy", "[[Drawing: up / down]]", -60, 60], ["scale", "[[Drawing: size %]]", 40, 130],
    ["sx", "[[Speed sign: x]]", 0, 227], ["sy", "[[Speed sign: y]]", 0, 161], ["sr", "[[Speed sign: radius (0 hides it)]]", 0, 45],
    ["ax", "[[Alert: x]]", 0, 227], ["ay", "[[Alert: y]]", 0, 161], ["ar", "[[Alert: radius (0 hides it)]]", 0, 40],
];
const cluster_shapes = [   // nav.state's lane shapes
    [1, "[[straight]]"], [2, "[[slight left]]"], [3, "[[slight right]]"], [4, "[[left]]"], [5, "[[right]]"],
    [6, "[[sharp left]]"], [7, "[[sharp right]]"], [8, "[[U-turn left]]"], [9, "[[U-turn right]]"],
];
var cluster_lanes = [ [1, false], [1, true], [1, true] ];

function Cluster_Send(action, content) {
    if (socket !== undefined && socket.readyState === WebSocket.OPEN)
        socket.send(JSON.stringify({ "action": action, "content": JSON.stringify(content || {}) }));
}
function Cluster_Ask() {
    if (cluster_active && !document.hidden) Cluster_Send("cluster_state");
}
function Cluster_Display(e) {
    displayDefault(e);
    cluster_active = true;
    Cluster_Ask();
    if (!cluster_timer) cluster_timer = setInterval(Cluster_Ask, 2000);
    if (e) updateUrl(e);
}
const Cluster_Value = (id) => document.getElementById(id).value;
// the demo as set: off, our scenes, or exactly the fields
function Cluster_Demo() {
    const mode = document.querySelector('input[name="clusterMode"]:checked').value;
    document.getElementById("clusterManual").classList.toggle("d-none", mode != "manual");
    const d = { mode: mode };
    if (mode == "manual") {
        d.type = Cluster_Value("clusterType");
        const ring = d.type == "34" || d.type == "32";
        d.exitno = ring ? Cluster_Value("clusterExit") : "0";
        d.angle = ring ? Cluster_Value("clusterAngle") : "";
        d.dist = Cluster_Value("clusterDist");
        d.street = Cluster_Value("clusterStreet");
        d.speed = Cluster_Value("clusterSpeed") || "0";
        d.alert = document.getElementById("clusterAlert").checked ? "1" : "0";
        d.lanes = cluster_lanes.map((l) => l[0] + (l[1] ? "h" : "o")).join(",");
    }
    Cluster_Send("cluster_demo", d);
}
var cluster_demo_timer = null;
function Cluster_DemoSoon() {   // typing: at most one a 150 ms
    if (cluster_demo_timer) clearTimeout(cluster_demo_timer);
    cluster_demo_timer = setTimeout(() => { cluster_demo_timer = null; Cluster_Demo(); }, 150);
}
function Cluster_LanesShow() {
    const box = document.getElementById("clusterLanes");
    box.textContent = "";
    cluster_lanes.forEach((l, i) => {
        const div = document.createElement("div");
        div.className = "border rounded p-1";
        const sel = document.createElement("select");
        sel.className = "form-select form-select-sm";
        for (const s of cluster_shapes) {
            const o = document.createElement("option");
            o.value = s[0]; o.textContent = s[1]; o.selected = s[0] == l[0];
            sel.appendChild(o);
        }
        sel.addEventListener("change", () => { cluster_lanes[i][0] = parseInt(sel.value); Cluster_Demo(); });
        const take = document.createElement("input");
        take.type = "checkbox"; take.className = "form-check-input ms-1"; take.checked = l[1];
        take.addEventListener("change", () => { cluster_lanes[i][1] = take.checked; Cluster_Demo(); });
        div.appendChild(sel); div.appendChild(take);
        box.appendChild(div);
    });
}
function Cluster_SlidersMake() {
    const box = document.getElementById("clusterSliders");
    for (const s of cluster_sliders) {
        const row = document.createElement("div");
        row.innerHTML = '<label class="form-label small mb-0">' + s[1] + ' <span class="fw-bold" id="clusterV_' + s[0] +
                        '"></span></label><input type="range" class="form-range" id="clusterS_' + s[0] + '" min="' + s[2] +
                        '" max="' + s[3] + '" step="1">';
        box.appendChild(row);
        const r = row.querySelector("input");
        r.addEventListener("input", () => { cluster_dragging = true; document.getElementById("clusterV_" + s[0]).textContent = r.value; });
        r.addEventListener("change", () => { cluster_dragging = false; Cluster_Layout(); });
    }
}
// the layout as the sliders say: kept, then read back from nbt_cluster
function Cluster_Layout() {
    const l = {};
    for (const s of cluster_sliders) l[s[0]] = document.getElementById("clusterS_" + s[0]).value;
    Cluster_Send("cluster_layout", l);
    setTimeout(Cluster_Ask, 400);
}
function Cluster_Show() {
    const st = cluster_state;
    if (!st) return;
    const L = st.layout || {};
    const sign = (L.sign || "").split(","), alert = (L.alert || "").split(",");
    const v = { dx: L.dx, dy: L.dy, scale: L.scale, sx: sign[0], sy: sign[1], sr: sign[2], ax: alert[0], ay: alert[1], ar: alert[2] };
    if (!cluster_dragging)
        for (const s of cluster_sliders)
            if (v[s[0]] !== undefined && v[s[0]] !== "") {
                document.getElementById("clusterS_" + s[0]).value = v[s[0]];
                document.getElementById("clusterV_" + s[0]).textContent = v[s[0]];
            }
    document.getElementById("clusterSaved").textContent = L.saved === undefined ? "([[nbt_cluster has not said yet]])" :
        L.saved == "1" ? "([[kept]])" : "([[built in]])";
    const mode = (st.demo || {}).mode || "off";
    const radio = document.getElementById(mode == "demo" ? "clusterModeDemo" : mode == "manual" ? "clusterModeManual" :
                                          mode == "colours" ? "clusterModeColours" : "clusterModeOff");
    if (!radio.checked) { radio.checked = true; document.getElementById("clusterManual").classList.toggle("d-none", mode != "manual"); }
    Cluster_YanosikShow(st);
}
var yan_last_frame_ts = 0;
function Cluster_YanosikShow(st) {
    const d = st.yanosik || {}, a = st.yanosik_alert || {}, sim = st.yanosik_sim || {};
    const simPreset = sim.preset || "off";
    document.querySelectorAll("#yanSimBtns [data-yan-sim]").forEach((b) => {
        const on = b.getAttribute("data-yan-sim") === simPreset && simPreset !== "off";
        b.classList.toggle("active", on);
    });
    const badge = document.getElementById("yanStatusBadge");
    if (badge) {
        if (sim.active == "1") {
            badge.className = "badge bg-warning text-dark ms-1";
            badge.textContent = "SIM: " + (sim.label || "") + " (" + (sim.dist_m || "0") + " m)";
        } else if (a.active == "1" || d.active == "1") {
            badge.className = "badge " + (d.in_zone == "1" ? "bg-success" : "bg-danger") + " ms-1";
            badge.textContent = (a.label || d.label || "Alert") + " • " + (a.dist_m || d.dist_m || "0") + " m";
        } else if (d.enabled == "1") {
            badge.className = "badge bg-primary ms-1";
            badge.textContent = d.carplay_vis == "1" ? "CarPlay OK" : "Armed";
        } else {
            badge.className = "badge bg-secondary ms-1";
            badge.textContent = "Idle";
        }
    }
    const diagBox = document.getElementById("yanDiagBox");
    if (diagBox) {
        const colors = ["-", "yellow", "blue", "green", "orange", "red", "white"];
        const ic = colors[parseInt(d.icon_color || "0")] || "-";
        const lines = [
            "enabled=" + (d.enabled || "0") + "  carplay_vis=" + (d.carplay_vis || "0") + "  popup_vis=" + (d.popup_vis || "0") +
                "  frames=" + (d.frames || "0") + " (" + (d.res || "-") + ")",
            "active=" + (d.active || "0") + "  in_zone=" + (d.in_zone || "0") + "  cat=" + (d.category || "-") +
                "  color=" + ic + "  dist=" + (d.dist_m || "0") + " m",
            "opp_limit=" + (d.limit_kmh || "0") + " km/h  opp_len=" + (d.section_len_m || "0") + " m  opp_avg=" + (d.avg_kmh || "0") +
                " km/h  map_sli=" + (d.sli_kmh || "0") + " km/h  car_speed=" + (d.speed_kmh || "0") + " km/h",
            "ocr_title=\"" + (d.raw_title || "") + "\"",
            "ocr_detail=\"" + (d.raw_detail || "") + "\""
        ];
        diagBox.innerText = lines.join("\n");
    }
    const fts = parseInt(st.yanosik_frame || 0);
    if (fts > 0 && fts !== yan_last_frame_ts) {
        yan_last_frame_ts = fts;
        const img = document.getElementById("yanFrameImg");
        img.src = "/yanosik-frame.bmp?t=" + fts;
        img.classList.remove("d-none");
        document.getElementById("yanFrameEmpty").classList.add("d-none");
        document.getElementById("yanFrameLink").classList.remove("d-none");
    }
}

Cluster_SlidersMake();
Cluster_LanesShow();
document.querySelectorAll('input[name="clusterMode"]').forEach((r) => r.addEventListener("change", Cluster_Demo));
for (const id of ["clusterType", "clusterExit", "clusterSpeed", "clusterAlert"])
    document.getElementById(id).addEventListener("change", Cluster_Demo);
for (const id of ["clusterDist", "clusterStreet", "clusterExit", "clusterAngle", "clusterSpeed"])
    document.getElementById(id).addEventListener("input", Cluster_DemoSoon);
document.getElementById("clusterLaneAdd").addEventListener("click", () => {
    if (cluster_lanes.length < 8) { cluster_lanes.push([1, false]); Cluster_LanesShow(); Cluster_Demo(); }
});
document.getElementById("clusterLaneRemove").addEventListener("click", () => {
    if (cluster_lanes.length) { cluster_lanes.pop(); Cluster_LanesShow(); Cluster_Demo(); }
});
document.getElementById("clusterRevert").addEventListener("click", () => { Cluster_Send("cluster_revert"); setTimeout(Cluster_Ask, 400); setTimeout(Cluster_Ask, 2500); });
document.querySelectorAll("#yanSimBtns [data-yan-sim]").forEach((b) => {
    b.addEventListener("click", () => {
        if (b.getAttribute("data-yan-sim") !== "off") {
            const offRadio = document.getElementById("clusterModeOff");
            if (offRadio && !offRadio.checked) { offRadio.checked = true; Cluster_Demo(); }
        }
        Cluster_Send("yanosik_sim", { preset: b.getAttribute("data-yan-sim") });
    });
});
const yanGrabBtn = document.getElementById("yanGrabBtn");
if (yanGrabBtn) {
    yanGrabBtn.addEventListener("click", () => {
        Cluster_Send("yanosik_grab");
        setTimeout(Cluster_Ask, 700);
        setTimeout(Cluster_Ask, 1600);
    });
}
const yanBeepBtn = document.getElementById("yanBeepBtn");
if (yanBeepBtn) {
    yanBeepBtn.addEventListener("click", () => { Cluster_Send("yanosik_beep"); });
}
document.addEventListener("visibilitychange", Cluster_Ask);
cbDisplayDefault.push((e) => { cluster_active = false; });
cbSocketOnOpen.push((event) => { if (cluster_active) Cluster_Ask(); });
cbSocketOnMessage.push((event) => {
    if (typeof event.data != "string") return;
    if (event.data.startsWith('{"action":"cluster_state"')) {
        cluster_state = JSON.parse(event.data).data;
        if (cluster_active) Cluster_Show();
    }
});
