/*
 * @description : SLAM实时建图及历史地图管理页面
 */

import { get, post } from "../core/api.js";

let activeOperation = false;
let operationRevision = 0;

/*
 * @description : 创建独立地图工作区
 * @param route : slam或navigation
 * @return : 页面初始化函数
 */
export function createMapPage(route) {

const navigation = route === "navigation";

const state = {
    root: null,
    status: null,
    busy: false,
    polling: false,

    lastMap: null,

    rasterCache: null,
    view: null,
    draft: null,
    drag: null,
    settingPose: false,
    requestRevision: 0,

    selectingGoal: false
};

function query(selector) {
    const target = navigation
        ? selector.replace(/^#slam-/, "#navigation-")
        : selector;

    return state.root.querySelector(target);
}

function feedback(message) {
    query("#slam-feedback").textContent = message;
}

/*
 * @description : 绘制真实占据栅格地图
 * @param map : ROS2地图及位姿快照
 */
function drawMap(map) {

    if (
        map &&
        (
            (navigation && map.kind !== "manual") ||
            (!navigation && map.kind === "manual")
        )
    ) {

        map = null;

    }

    state.lastMap = map;
    state.view = null;

    const canvas = query("#slam-canvas");
    const ctx = canvas.getContext("2d");

    ctx.clearRect(0, 0, canvas.width, canvas.height);

    if (!map) {

        query("#slam-map-info").textContent = "等待地图数据";
        return;

    }

    const w = map.width;
    const h = map.height;

    // 地图内容不变时复用底图缓存。
    if (
        !state.rasterCache ||
        state.rasterCache.gray !== map.gray ||
        state.rasterCache.width !== w ||
        state.rasterCache.height !== h
    ) {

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

        const raster = document.createElement("canvas");

        raster.width = w;
        raster.height = h;

        raster.getContext("2d")
            .putImageData(image, 0, 0);

        state.rasterCache = {
            gray: map.gray,
            width: w,
            height: h,
            canvas: raster
        };

    }

    const buffer = state.rasterCache.canvas;

    const scale = Math.min(
        (canvas.width - 30) / w,
        (canvas.height - 30) / h
    );

    const ox = (canvas.width - w * scale) / 2;
    const oy = (canvas.height - h * scale) / 2;

    state.view = { scale, ox, oy, w, h };

    ctx.imageSmoothingEnabled = false;

    ctx.drawImage(
        buffer,
        ox, oy,
        w * scale,
        h * scale
    );

    if (navigation) {

        drawNavigationPath(ctx, map);

    }

    // SLAM位姿转换为地图栅格坐标。
    const draft =
        state.draft &&
        state.draft.revision === map.manual_revision &&
        map.kind === "manual"
            ? state.draft
            : null;

    const pose = draft
        ? [draft.x, draft.y, draft.yaw]
        : map.pose;

    if (Array.isArray(pose)) {

        const [x, y, yaw] = pose;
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

        if (draft) {

            // 橙色方向线代表待标定的车头朝向。
            ctx.strokeStyle = "#f59e0b";
            ctx.lineWidth = 3;

            ctx.beginPath();

            ctx.moveTo(14, 0);
            ctx.lineTo(55, 0);
            ctx.lineTo(46, -7);

            ctx.moveTo(55, 0);
            ctx.lineTo(46, 7);

            ctx.stroke();

        }

        // 位姿暂时过期时保留青色箭头，
        // 降低透明度，表示最后有效位置。
        ctx.globalAlpha = map.pose_stale ? 0.55 : 1.0;

        ctx.globalAlpha = draft
            ? 1
            : map.pose_stale ? 0.55 : 1;

        ctx.fillStyle = draft
            ? "#f59e0b"
            : "#39c5bb";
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
        preview: "历史地图预览",
        manual: "历史地图定位"
    }[map.kind] ?? "地图";

    query("#slam-map-info").textContent =
        `${mode} · ${w} × ${h} · ` +
        `${map.resolution.toFixed(3)} m/格`;

    if (map.kind === "manual") {

        const label = query("#slam-map-info");

        label.textContent += draft
            ? (
                ` · X: ${draft.x.toFixed(2)} m` +
                ` · Y: ${draft.y.toFixed(2)} m` +
                ` · Yaw: ${(draft.yaw * 180 / Math.PI).toFixed(1)}°` +
                (state.drag
                    ? " · 正在调整方向"
                    : " · 待应用")
            )
            : !Array.isArray(map.pose)
                ? " · 待标定"
                : map.pose_stale
                    ? " · 定位失效，请重新标定"
                    : " · 里程计定位";

    }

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
/*
 * @description : 将鼠标坐标转换为地图世界坐标
 * @param event : PointerEvent
 * @param bounded : 是否要求位置在地图范围内
 * @return : 地图坐标[x,y]
 */
function pointerToWorld(event, bounded = true) {

    const map = state.lastMap;
    const view = state.view;

    if (!map || !view) return null;

    const canvas = query("#slam-canvas");

    const rect = canvas.getBoundingClientRect();

    const px =
        (event.clientX - rect.left) *
        canvas.width / rect.width;

    const py =
        (event.clientY - rect.top) *
        canvas.height / rect.height;

    const gx = (px - view.ox) / view.scale;
    const gy = view.h - (py - view.oy) / view.scale;

    if (
        bounded &&
        (gx < 0 || gx >= view.w ||
         gy < 0 || gy >= view.h)
    ) return null;

    const [mx, my, angle] = map.origin;

    const x = gx * map.resolution;
    const y = gy * map.resolution;

    return [
        mx + Math.cos(angle) * x - Math.sin(angle) * y,
        my + Math.sin(angle) * x + Math.cos(angle) * y
    ];

}

/*
 * @description : 开始设置机器人初始位姿
 */
/*
 * @description : 世界坐标转换为Canvas坐标
 */
function worldToCanvas(point) {

    const map = state.lastMap;
    const view = state.view;

    const [mx, my, angle] = map.origin;

    const dx = point[0] - mx;
    const dy = point[1] - my;

    const gx = (
        Math.cos(angle) * dx +
        Math.sin(angle) * dy
    ) / map.resolution;

    const gy = (
        -Math.sin(angle) * dx +
        Math.cos(angle) * dy
    ) / map.resolution;

    return [
        view.ox + gx * view.scale,
        view.oy + (view.h - gy) * view.scale
    ];

}

/*
 * @description : 绘制全局规划路径及目标点
 */
function drawNavigationPath(ctx, map) {

    const plan = map.nav_plan;

    if (
        !plan ||
        plan.revision !== map.manual_revision ||
        state.settingPose ||
        state.draft
    ) return;

    const points = plan.points.map(worldToCanvas);

    if (!points.length) return;

    ctx.save();

    ctx.strokeStyle =
        plan.valid ? "#2563eb" : "#f59e0b";

    ctx.lineWidth = 3;
    ctx.lineJoin = "round";
    ctx.lineCap = "round";

    if (!plan.valid) {

        ctx.setLineDash([6, 5]);

    }

    ctx.beginPath();

    ctx.moveTo(...points[0]);

    for (const point of points.slice(1)) {

        ctx.lineTo(...point);

    }

    ctx.stroke();

    ctx.setLineDash([]);

    const [x, y] = worldToCanvas(plan.goal);

    ctx.fillStyle = "#ef4444";
    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 2;

    ctx.beginPath();

    ctx.arc(x, y, 7, 0, Math.PI * 2);

    ctx.fill();
    ctx.stroke();

    ctx.font = "bold 12px sans-serif";

    ctx.fillText("GOAL", x + 11, y - 10);

    ctx.restore();

}

/*
 * @description : 判断是否允许规划导航路径
 */
function canPlanNavigation() {

    return Boolean(
        state.status?.success &&
        state.status?.manual_active &&
        state.status?.manual_ready &&
        state.lastMap?.kind === "manual" &&
        state.lastMap.manual_revision ===
            state.status.manual_revision &&
        !state.lastMap.pose_stale &&
        !state.busy &&
        !activeOperation &&
        !state.settingPose &&
        !state.draft
    );

}

/*
 * @description : 更新路径规划按钮及状态
 */
function renderPlannerControls() {

    if (!navigation) return;

    const ready = canPlanNavigation();

    const plan = state.lastMap?.nav_plan;

    query("#slam-nav-goal").disabled = !ready;

    query("#slam-nav-replan").disabled =
        !ready || !plan;

    query("#slam-nav-clear").disabled =
        state.busy || activeOperation || !plan;

    const info = query("#slam-nav-plan-info");

    if (state.selectingGoal && !ready) {

        state.selectingGoal = false;

        query("#slam-canvas").style.cursor = "default";

    }

    if (state.selectingGoal) {

        info.textContent = "请点击地图目标位置";

    } else if (state.busy || activeOperation) {

        info.textContent = "正在处理……";

    } else if (plan && plan.valid && ready) {

        info.textContent =
            `路径长度：${plan.length_m.toFixed(2)} m` +
            ` · 耗时：${plan.duration_ms} ms`;

    } else if (plan) {

        info.textContent = "路径已过期，请重新规划";

    } else {

        info.textContent = ready
            ? "请选择导航目标"
            : "请先加载地图并应用初始位姿";

    }

}

/*
 * @description : 开始选择导航目标点
 */
function beginGoalSelection() {

    if (!canPlanNavigation()) return;

    state.selectingGoal = true;

    query("#slam-canvas").style.cursor = "crosshair";

    feedback("停车后点击地图白色区域。");

    renderPlannerControls();

}

/*
 * @description : 处理用户选择的目标位置
 */
function selectNavigationGoal(event) {

    if (
        !state.selectingGoal ||
        !canPlanNavigation()
    ) return;

    const goal = pointerToWorld(event);

    if (!goal) return;

    state.selectingGoal = false;

    query("#slam-canvas").style.cursor = "default";

    action("nav_plan", "", {
        x: goal[0],
        y: goal[1],
        revision: state.lastMap.manual_revision
    });

}

function beginCalibration() {

    state.selectingGoal = false;

    if (!state.status?.manual_active) return;

    state.settingPose = true;
    state.draft = null;
    state.drag = null;

    query("#slam-canvas").style.cursor = "crosshair";

    feedback("在地图白色区域按住鼠标，实时拖动橙色箭头确定车头方向。");

    renderStatus();

}

/*
 * @description : 记录用户选定的机器人初始位置
 */
function calibrationPointerDown(event) {

    if (
        !state.settingPose ||
        state.busy ||
        activeOperation ||
        !event.isPrimary ||
        event.button !== 0 ||
        state.lastMap?.kind !== "manual" ||
        state.lastMap.manual_revision !==
            state.status?.manual_revision
    ) return;

    const point = pointerToWorld(event);

    if (!point) return;

    const initialYaw = Number.isFinite(
        state.lastMap.pose?.[2]
    )
        ? state.lastMap.pose[2]
        : state.lastMap.origin[2];

    state.drag = {
        x: point[0],
        y: point[1],
        revision: state.lastMap.manual_revision,
        pointerId: event.pointerId
    };

    // 按下鼠标后立即绘制待标定箭头。
    state.draft = {
        x: point[0],
        y: point[1],
        revision: state.drag.revision,
        yaw: initialYaw
    };

    event.currentTarget.setPointerCapture(
        event.pointerId
    );

    event.preventDefault();

    drawMap(state.lastMap);

    feedback("初始位置已选定，请继续拖动确定车头方向。");

    renderStatus();

}

/*
 * @description : 根据鼠标拖动方向计算初始航向
 */
/*
 * @description : 实时更新机器人标定朝向
 * @param event : 鼠标或触摸拖动事件
 */
function calibrationPointerMove(event) {

    const start = state.drag;

    if (
        !start ||
        !state.settingPose ||
        state.busy ||
        activeOperation ||
        event.pointerId !== start.pointerId ||
        start.revision !==
            state.lastMap?.manual_revision
    ) return;

    const end = pointerToWorld(event, false);

    if (!end) return;

    const dx = end[0] - start.x;
    const dy = end[1] - start.y;

    if (Math.hypot(dx, dy) < 0.03) return;

    state.draft = {
        x: start.x,
        y: start.y,
        revision: start.revision,
        yaw: Math.atan2(dy, dx)
    };

    drawMap(state.lastMap);

    const degrees =
        state.draft.yaw * 180 / Math.PI;

    feedback(
        `当前车头朝向：${degrees.toFixed(1)}°`
        + " · 松开鼠标完成选择"
    );

}

function calibrationPointerUp(event) {

    const start = state.drag;

    if (
        !start ||
        event.pointerId !== start.pointerId
    ) return;

    state.drag = null;

    if (
        !state.settingPose ||
        state.busy ||
        activeOperation ||
        start.revision !==
            state.lastMap?.manual_revision
    ) {

        state.draft = null;

        renderStatus();

        return;

    }

    const end = pointerToWorld(event, false);

    const dx = end ? end[0] - start.x : 0;
    const dy = end ? end[1] - start.y : 0;

    if (Math.hypot(dx, dy) < 0.03) {

        state.draft = null;

        drawMap(state.lastMap);

        feedback("请重新按住并拖动，确定车头方向。");

        renderStatus();

        return;

    }

    state.draft = {
        x: start.x,
        y: start.y,
        revision: start.revision,
        yaw: Math.atan2(dy, dx)
    };

    state.settingPose = false;

    query("#slam-canvas").style.cursor = "default";

    drawMap(state.lastMap);

    feedback(
        "请检查橙色箭头的位置和方向，"
        + "正确后点击应用初始位姿。"
    );

    renderStatus();

}

/*
 * @description : 更新历史地图选择及标定状态
 */
function renderManualControls() {

    const data = state.status;

    const select = query("#slam-map-select");

    const previous = select.value;

    const names = (data?.maps ?? []).map(
        map => map.name
    );

    const current = Array.from(select.options)
        .map(option => option.value);

    if (JSON.stringify(current) !== JSON.stringify(names)) {

        select.replaceChildren();

        for (const name of names) {

            const option = document.createElement("option");

            option.value = name;
            option.textContent = name;

            select.append(option);

        }

        if (names.includes(previous)) {

            select.value = previous;

        } else if (names.includes(data?.selected_map)) {

            select.value = data.selected_map;

        }

    }

    const unavailable =
        !data?.success || state.busy || activeOperation;

    const active = Boolean(data?.manual_active);

    if (
        state.draft &&
        state.draft.revision !== data?.manual_revision
    ) {

        state.draft = null;
        state.settingPose = false;
        state.drag = null;

    }

    select.disabled = unavailable || data?.running;

    query("#slam-manual-open").disabled =
        unavailable ||
        data?.running ||
        names.length === 0;

    query("#slam-manual-close").disabled =
        unavailable || !active;

    query("#slam-set-pose").disabled =
        unavailable ||
        !active ||
        state.lastMap?.manual_revision !== data?.manual_revision;

    query("#slam-confirm-pose").disabled =
        unavailable ||
        !active ||
        !state.draft ||
        state.settingPose ||
        Boolean(state.drag);

    renderPlannerControls();

    if (active) {



        query("#slam-localization").textContent =
            data.manual_ready
                ? "手动定位有效 · 里程计追踪"
                : data.manual_reason ?? "请设置初始位姿";

    } else {

        query("#slam-localization").textContent =
            "未进入历史地图定位模式";

    }

}

/*
 * @description : 执行SLAM或历史地图定位操作
 */
async function action(action, name = "", extra = {}) {

    if (state.busy || activeOperation) return;

    const allowed = navigation
        ? [
            "manual_open",
            "manual_close",
            "manual_pose",
            "nav_plan",
            "nav_clear"
        ]
        : ["start", "stop", "save", "preview", "load"];

    if (!allowed.includes(action)) return;

    if (action === "load" && !window.confirm(
        "请确认小车已经放回该地图的建图起始位置，" +
        "且朝向与原始建图一致。是否继续？"
    )) return;

    if (action === "stop" && !window.confirm(
        "停止SLAM建图后，未保存的位姿图将丢失。继续？"
    )) return;

    operationRevision += 1;

    activeOperation = true;

    state.busy = true;
    renderStatus();

    feedback("正在执行操作……");

    try {

        const result = await post(
            "/api/slam/action",
            {
                action,
                name,
                confirm_origin: action === "load",
                ...extra
            },
            { timeout: 95000 }
        );

        if (!result?.success) {

            throw new Error(
                result?.message ?? "操作失败"
            );

        }

        state.status = result;

        if (action.startsWith("manual_")) {

            state.selectingGoal = false;

            state.draft = null;
            state.drag = null;
            state.settingPose = false;

            query("#slam-canvas").style.cursor = "default";

            if (action !== "manual_pose") {

                state.lastMap = null;
                state.view = null;

                drawMap(null);

            }

        }

        feedback({
            nav_plan: "规划成功，尚未执行运动。",
            nav_clear: "已清除导航路径。",
            manual_open: "地图已加载，请设置初始位姿。",
            manual_close: "已退出历史地图定位模式。",
            manual_pose: "初始位姿已生效，青色箭头实时跟踪机器人。",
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

        activeOperation = false;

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

        if (map.can_resume === false) {

            detail.textContent +=
                " · 仅二维地图";

        }

        info.append(title, detail);

        const preview = document.createElement("button");

        preview.textContent = "预览";
        preview.disabled =
            state.busy ||
            activeOperation ||
            state.status.running ||
            state.status.manual_active;

        preview.onclick = () => action("preview", map.name);

        const load = document.createElement("button");

        load.textContent = "继续建图";
        load.disabled =
            state.busy ||
            activeOperation ||
            state.status.running ||
            state.status.manual_active ||
            map.can_resume === false;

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
        manual: "历史地图定位",
        starting: "启动中",
        loading: "加载中",
        mapping: "建图中",
        error: "异常"
    };

    const unavailable =
        !data?.success ||
        state.busy ||
        activeOperation;

    query("#slam-state").textContent =
        state.busy || activeOperation
            ? "处理中"
            : labels[data?.phase] ?? "服务未连接";

    if (navigation) {

        query("#slam-selected").textContent =
            data?.manual_active
                ? data.selected_map
                : "尚未加载地图";

        renderManualControls();

        if (data?.running) {

            query("#slam-localization").textContent =
                "请先在SLAM建图页面停止建图";

        }

        return;

    }

    const manualActive = Boolean(data?.manual_active);

    query("#slam-start").disabled =
        unavailable ||
        data?.running ||
        manualActive;

    query("#slam-stop").disabled =
        unavailable || !data?.running;

    query("#slam-save").disabled =
        unavailable ||
        !data?.running ||
        data.map_kind !== "live" ||
        !data.map_ready ||
        data.map_age_s == null ||
        data.map_age_s > 8;

    query("#slam-selected").textContent =
        manualActive
            ? "导航模式运行中"
            : data?.selected_map ?? "未命名地图";

    if (manualActive) {

        query("#slam-state").textContent =
            "请先在自主导航页面退出定位";

    }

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
        activeOperation ||
        state.polling ||
        document.visibilityState !== "visible"
    ) return;

    state.polling = true;

    const revision = operationRevision;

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

        if (revision !== operationRevision) return;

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

        if (
            revision === operationRevision &&
            !state.busy
        ) {

            drawMap(result.map);

            if (navigation) {

                renderManualControls();

            }
        }

        if (revision !== operationRevision) return;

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

        if (revision !== operationRevision) return;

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
function initializePage() {

    if (state.root) return true;

    const container =
        document.getElementById("page-container");

    const odomNav = document.querySelector(
        navigation
            ? '[data-route="slam"]'
            : '[data-route="odom"]' 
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

    nav.querySelector("[data-route]").dataset.route =
        route;

    nav.querySelector(".sidebar-nav-label").textContent =
        navigation ? "自主导航" : "SLAM 建图";

    odomNav.after(nav);

    const section = document.createElement("section");

    section.id = `page-${route}`;
    section.className = "page-view slam-page";
    section.dataset.page = route;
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

                <h3>历史地图定位</h3>

                <div class="slam-manual-controls">

                    <select id="slam-map-select"></select>

                    <button id="slam-manual-open">
                        加载历史地图
                    </button>

                    <button id="slam-manual-close">
                        退出定位模式
                    </button>

                    <button id="slam-set-pose">
                        设置初始位姿
                    </button>

                    <button id="slam-confirm-pose">
                        应用初始位姿
                    </button>

                    <p id="slam-localization">
                        未进入历史地图定位模式
                    </p>

                </div>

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

    if (navigation) {

        // 导航页面只提供地图加载及位姿标定。
        for (const id of [
            "slam-start",
            "slam-stop",
            "slam-save",
            "slam-name"
        ]) {

            section.querySelector(`#${id}`).remove();

        }

        const list =
            section.querySelector("#slam-map-list");

        const description =
            list.previousElementSibling;

        const heading =
            description.previousElementSibling;

        list.remove();
        description.remove();
        heading.remove();

        section.querySelector(".page-title").textContent =
            "自主导航";

        section.querySelector(".page-eyebrow").textContent =
            "NAVIGATION";

        section.querySelector(".page-description").textContent =
            "Map Selection & Manual Localization";

        section.querySelector("#slam-feedback").textContent =
            "选择历史地图，停车后设置机器人初始位姿。";

        const plannerControls = section.querySelector(
            ".slam-manual-controls"
        );

        plannerControls.insertAdjacentHTML("afterend", `
            <h3>全局路径规划</h3>

            <div class="slam-manual-controls">

                <button id="slam-nav-goal">
                    选择目标点
                </button>

                <button id="slam-nav-replan">
                    重新规划
                </button>

                <button id="slam-nav-clear">
                    清除路径
                </button>

                <p id="slam-nav-plan-info"
                   class="slam-help"
                   style="grid-column:1/-1">
                    等待定位
                </p>

                <p class="slam-help"
                   style="grid-column:1/-1">
                    蓝色：规划路径 · 红色：目标点
                    · 橙色虚线：过期路径
                </p>

            </div>
        `);

        // 避免两个页面出现重复的HTML元素ID。
        section.querySelectorAll("[id]").forEach(element => {

            element.id = element.id.replace(
                /^slam-/,
                "navigation-"
            );

        });

    } else {

        // 建图页面不包含导航定位控制区。
        const controls = section.querySelector(
            ".slam-manual-controls"
        );

        controls.previousElementSibling.remove();

        controls.remove();

        section.querySelector(".page-title").textContent =
            "SLAM 建图";

    }

    container.appendChild(section);

    state.root = section;

    const css = document.createElement("link");

    css.rel = "stylesheet";

    css.href = new URL(
        "../../css/pages/slam.css",
        import.meta.url
    ).href;

    if (!document.querySelector(
        'link[data-map-workspace-css]'
    )) {

        css.dataset.mapWorkspaceCss = "true";

        document.head.appendChild(css);

    }

    if (!navigation) {

    query("#slam-start").onclick =
        () => action("start");

    query("#slam-stop").onclick =
        () => action("stop");

    query("#slam-save").onclick =
        () => action(
            "save",
            query("#slam-name").value.trim()
        );

    }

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

    if (navigation) {

    query("#slam-manual-open").onclick = () => {

        const name = query("#slam-map-select").value;

        if (name) action("manual_open", name);

    };

    query("#slam-manual-close").onclick =
        () => action("manual_close");

    query("#slam-set-pose").onclick =
        beginCalibration;

    query("#slam-confirm-pose").onclick = () => {

        if (
            state.draft &&
            !state.settingPose &&
            !state.drag
        ) {

            action("manual_pose", "", {
                ...state.draft
            });

        }

    };

    const canvas = query("#slam-canvas");

    canvas.addEventListener(
        "pointerdown",
        calibrationPointerDown
    );

    canvas.addEventListener(
        "pointermove",
        calibrationPointerMove
    );

    canvas.addEventListener(
        "pointerup",
        calibrationPointerUp
    );

    canvas.addEventListener(
        "pointercancel",
        () => {

            state.drag = null;
            state.draft = null;

            drawMap(state.lastMap);

            renderStatus();

        }
    );

    canvas.style.touchAction = "none";

    query("#slam-nav-goal").onclick =
        beginGoalSelection;

    query("#slam-nav-replan").onclick = () => {

        const plan = state.lastMap?.nav_plan;

        if (!plan || !canPlanNavigation()) return;

        action("nav_plan", "", {
            x: plan.requested_goal[0],
            y: plan.requested_goal[1],
            revision: state.lastMap.manual_revision
        });

    };

    query("#slam-nav-clear").onclick = () => {

        state.selectingGoal = false;

        query("#slam-canvas").style.cursor = "default";

        action("nav_clear");

    };

    canvas.addEventListener(
        "click",
        selectNavigationGoal
    );

    renderManualControls();

    }

    renderStatus();

    window.setInterval(refresh, 1000);

    return true;

}

return initializePage;

}
