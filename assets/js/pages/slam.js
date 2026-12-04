/*
 * @description : SLAM实时建图及历史地图管理页面
 */

import { get, post } from "../core/api.js";

const state = {
    root: null,
    status: null,
    busy: false,
    polling: false
};

function query(selector) {
    return state.root.querySelector(selector);
}

function feedback(message) {
    query("#slam-feedback").textContent = message;
}

/*
 * @description : 绘制真实占据栅格地图
 * @param map : ROS2地图及位姿快照
 */
function drawMap(map) {

    const canvas = query("#slam-canvas");
    const ctx = canvas.getContext("2d");

    ctx.clearRect(0, 0, canvas.width, canvas.height);

    if (!map) {

        query("#slam-map-info").textContent = "等待地图数据";
        return;

    }

    const w = map.width;
    const h = map.height;

    const pixels = atob(map.gray);

    if (pixels.length !== w * h) {
        throw new Error("地图数据长度不正确");
    }

    const image = new ImageData(w, h);

    for (let i = 0; i < pixels.length; i++) {

        const gray = pixels.charCodeAt(i);

        image.data[i * 4] = gray;
        image.data[i * 4 + 1] = gray;
        image.data[i * 4 + 2] = gray;
        image.data[i * 4 + 3] = 255;

    }

    const buffer = document.createElement("canvas");

    buffer.width = w;
    buffer.height = h;

    buffer.getContext("2d").putImageData(image, 0, 0);

    const scale = Math.min(
        (canvas.width - 30) / w,
        (canvas.height - 30) / h
    );

    const ox = (canvas.width - w * scale) / 2;
    const oy = (canvas.height - h * scale) / 2;

    ctx.imageSmoothingEnabled = false;

    ctx.drawImage(
        buffer,
        ox, oy,
        w * scale,
        h * scale
    );

    // SLAM位姿转换为地图栅格坐标。
    if (Array.isArray(map.pose)) {

        const [x, y, yaw] = map.pose;
        const [mx, my, angle] = map.origin;

        const dx = x - mx;
        const dy = y - my;

        const gx = (
            Math.cos(angle) * dx +
            Math.sin(angle) * dy
        ) / map.resolution;

        const gy = (
            -Math.sin(angle) * dx +
            Math.cos(angle) * dy
        ) / map.resolution;

        ctx.save();

        ctx.translate(
            ox + gx * scale,
            oy + (h - gy) * scale
        );

        ctx.rotate(-(yaw - angle));

        // 位姿暂时过期时保留青色箭头，
        // 降低透明度，表示最后有效位置。
        ctx.globalAlpha = map.pose_stale ? 0.55 : 1.0;

        ctx.fillStyle = "#39c5bb";
        ctx.strokeStyle = "#ffffff";
        ctx.lineWidth = 2;

        ctx.beginPath();
        ctx.moveTo(12, 0);
        ctx.lineTo(-8, -8);
        ctx.lineTo(-8, 8);
        ctx.closePath();
        ctx.fill();
        ctx.stroke();

        ctx.restore();

    }

    const mode = {
        live: "实时地图",
        frozen: "已停止建图",
        preview: "历史地图预览"
    }[map.kind] ?? "地图";

    query("#slam-map-info").textContent =
        `${mode} · ${w} × ${h} · ` +
        `${map.resolution.toFixed(3)} m/格`;

    if (map.kind === "live") {

        if (map.pose_stale) {

            query("#slam-map-info").textContent +=
                " · 位姿过期，显示最后位置";

        } else if (!Array.isArray(map.pose)) {

            query("#slam-map-info").textContent +=
                " · 等待机器人TF位姿";

        } else {

            query("#slam-map-info").textContent +=
                " · 实时定位";

        }

    }

}

/*
 * @description : 执行SLAM管理操作
 * @param action : 操作名称
 * @param name : 可选地图名称
 */
async function action(action, name = "") {

    if (state.busy) return;

    if (action === "load" && !window.confirm(
        "请确认小车已经放回该地图的建图起始位置，" +
        "且朝向与原始建图一致。是否继续？"
    )) return;

    if (action === "stop" && !window.confirm(
        "停止SLAM建图后，未保存的位姿图将丢失。继续？"
    )) return;

    state.busy = true;
    renderStatus();

    feedback("正在执行操作……");

    try {

        const result = await post(
            "/api/slam/action",
            {
                action,
                name,
                confirm_origin: action === "load"
            },
            { timeout: 95000 }
        );

        if (!result?.success) {

            throw new Error(
                result?.message ?? "操作失败"
            );

        }

        feedback({
            start: "建图已启动，请使用手柄缓慢移动。",
            stop: "建图已停止。",
            save: "地图已完整保存。",
            preview: "历史地图已加载到预览区。",
            load: "续建已启动，请先确认扫描与历史地图对齐。"
        }[action]);

    } catch (error) {

        feedback(error.message);

    } finally {

        state.busy = false;

        await refresh();

        renderStatus();

    }

}

/*
 * @description : 绘制历史地图列表
 */
function renderMaps() {

    const list = query("#slam-map-list");

    list.replaceChildren();

    for (const map of state.status?.maps ?? []) {

        const row = document.createElement("div");
        row.className = "slam-map-row";

        const info = document.createElement("div");

        const title = document.createElement("strong");
        title.textContent = map.name;

        const detail = document.createElement("small");

        detail.textContent =
            `${(map.size_bytes / 1024).toFixed(1)} KB · ` +
            new Date(map.updated_at * 1000).toLocaleString();

        info.append(title, detail);

        const preview = document.createElement("button");

        preview.textContent = "预览";
        preview.disabled = state.busy || state.status.running;

        preview.onclick = () => action("preview", map.name);

        const load = document.createElement("button");

        load.textContent = "继续建图";
        load.disabled = state.busy || state.status.running;

        load.onclick = () => action("load", map.name);

        row.append(info, preview, load);

        list.append(row);

    }

    if (!list.children.length) {

        list.textContent = "暂无已保存地图";

    }

}

/*
 * @description : 更新管理页面状态
 */
function renderStatus() {

    const data = state.status;

    const labels = {
        idle: "空闲",
        starting: "启动中",
        loading: "加载中",
        mapping: "建图中",
        error: "异常"
    };

    query("#slam-state").textContent =
        state.busy
            ? "处理中"
            : labels[data?.phase] ?? "服务未连接";

    const unavailable = !data?.success || state.busy;

    query("#slam-start").disabled =
        unavailable || data.running;

    query("#slam-stop").disabled =
        unavailable || !data.running;

    query("#slam-save").disabled =
        unavailable ||
        !data.running ||
        data.map_kind !== "live" ||
        !data.map_ready ||
        data.map_age_s == null ||
        data.map_age_s > 8;

    query("#slam-selected").textContent =
        data?.selected_map ?? "未命名地图";

    renderMaps();

}

/*
 * @description : 刷新SLAM状态及地图
 */
async function refresh() {

    if (
        !state.root ||
        state.root.hidden ||
        state.busy ||
        state.polling ||
        document.visibilityState !== "visible"
    ) return;

    state.polling = true;

    try {

        const status = await get(
            "/api/slam/status",
            { t: Date.now() },
            { timeout: 6000 }
        );

        if (status?.success !== true) {

            throw new Error(
                status?.message ?? "SLAM管理器不可用"
            );

        }

        state.status = status;

        renderStatus();

        const result = await get(
            "/api/slam/map",
            { t: Date.now() },
            { timeout: 6000 }
        );

        if (result?.success !== true) {
            throw new Error(result?.message ?? "地图读取失败");
        }

        if (!state.busy) {
            drawMap(result.map);
        }

        if (status.last_error) {
            feedback(status.last_error);
        }

        if (
            status.running &&
            status.map_age_s != null &&
            status.map_age_s > 8
        ) {
            feedback("地图数据已过期，请检查雷达和里程计。");
        }

    } catch (error) {

        state.status = null;

        feedback(error.message);

        renderStatus();

    } finally {

        state.polling = false;

    }

}

/*
 * @description : 初始化SLAM页面及侧边栏入口
 */
export function initializeSlamPage() {

    if (state.root) return true;

    const container =
        document.getElementById("page-container");

    const odomNav = document.querySelector(
        '[data-route="odom"]'
    )?.closest("li");

    if (!container || !odomNav) return false;

    const nav = document.createElement("li");

    nav.innerHTML = `
        <button class="sidebar-nav-item"
                type="button" data-route="slam">

            <span class="sidebar-nav-icon">
                <svg width="20" height="20"
                     viewBox="0 0 24 24"
                     fill="none"
                     stroke="currentColor"
                     stroke-width="1.8">
                    <path d="M3 6L9 3L15 6L21 3
                             V18L15 21L9 18L3 21Z
                             M9 3V18M15 6V21"/>
                </svg>
            </span>

            <span class="sidebar-nav-label">
                SLAM 地图管理
            </span>

        </button>
    `;

    odomNav.after(nav);

    const section = document.createElement("section");

    section.id = "page-slam";
    section.className = "page-view slam-page";
    section.dataset.page = "slam";
    section.hidden = true;

    section.innerHTML = `
        <div class="page-header">

            <div class="page-header-info">

                <span class="page-eyebrow">
                    LOCALIZATION / MAPPING
                </span>

                <h2 class="page-title">SLAM 地图管理</h2>

                <p class="page-description">
                    Online Mapping & Map Management
                </p>

            </div>

            <strong id="slam-state">等待连接</strong>

        </div>

        <div class="slam-panel">

            <div class="slam-toolbar">

                <button id="slam-start" disabled>
                    开始建图
                </button>

                <button id="slam-stop" disabled>
                    停止建图
                </button>

                <input id="slam-name"
                       placeholder="地图名称（可留空）"
                       maxlength="64">

                <button id="slam-save" disabled>
                    保存地图
                </button>

                <button id="slam-disarm" class="slam-danger">
                    底盘停车
                </button>

            </div>

            <p id="slam-feedback" aria-live="polite">
                开始或保存地图前，请停止小车并撤销运动授权。
            </p>

        </div>

        <div class="slam-layout">

            <div class="slam-panel">

                <div class="slam-heading">

                    <h3>二维地图</h3>

                    <span id="slam-map-info">等待地图</span>

                </div>

                <canvas id="slam-canvas"
                        width="900"
                        height="650">
                </canvas>

                <p>
                    当前地图：
                    <strong id="slam-selected">--</strong>
                </p>

                <p class="slam-help">
                    白色：自由空间 · 黑色：障碍物 ·
                    灰色：未知区域 · 青色箭头：机器人
                </p>

            </div>

            <div class="slam-panel">

                <h3>历史地图</h3>

                <p class="slam-help">
                    支持地图预览及从原始起点继续建图。
                </p>

                <div id="slam-map-list">
                    暂无地图
                </div>

            </div>

        </div>
    `;

    container.appendChild(section);

    state.root = section;

    const css = document.createElement("link");

    css.rel = "stylesheet";

    css.href = new URL(
        "../../css/pages/slam.css",
        import.meta.url
    ).href;

    document.head.appendChild(css);

    query("#slam-start").onclick =
        () => action("start");

    query("#slam-stop").onclick =
        () => action("stop");

    query("#slam-save").onclick =
        () => action(
            "save",
            query("#slam-name").value.trim()
        );

    query("#slam-disarm").onclick = async () => {

        try {

            const result = await post(
                "/api/motion/ros2/disarm",
                {},
                { timeout: 5000 }
            );

            if (!result?.success) {
                throw new Error(result?.message ?? "停车失败");
            }

            feedback("已请求停车并撤销授权，请确认小车停止。");

        } catch (error) {

            feedback(error.message);

        }

    };

    window.setInterval(refresh, 1000);

    return true;

}
