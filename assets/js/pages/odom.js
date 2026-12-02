/*
 * @description : 轮式里程计与 EKF 融合调试页面
 */

import {
    MCU_STATUS
} from "../config.js";

import {
    MCU_EVENTS,
    subscribeMCUEvent
} from "../services/mcu-service.js";


// =====================================================
// 1. 页面配置
// =====================================================

const MAX_POINTS = 2000;

const MIN_DISTANCE_M = 0.002;

const TELEMETRY_TIMEOUT_MS = 500;

const COLORS = {

    wheel: "#60a5fa",

    fused: "#39c5bb",

    grid: "#303b4b",

    axis: "#64748b",

    text: "#94a3b8",

    origin: "#f59e0b"

};

const MODE_LABELS = {

    waiting: "等待数据",

    baseline: "建立基准",

    fused: "正常融合",

    stationary: "静止锁定",

    wheel_only: "仅轮式里程计",

    imu_rejected: "IMU 观测拒绝",

    invalid: "融合失效"

};


// =====================================================
// 2. 页面运行状态
// =====================================================

const state = {

    root: null,

    latest: null,

    lastAt: null,

    wheelPoints: [],

    fusedPoints: [],

    headingBaseline: null,

    lastFusedSample: null,

    lastTotalDistance: null,

    lastOriginId: null,

    resetRequestId: null,

    resetPending: false

};


// =====================================================
// 3. 辅助函数
// =====================================================

function query(selector) {

    return state.root.querySelector(selector);

}


function isVisible() {

    return Boolean(state.root) &&
        !state.root.hidden &&
        document.visibilityState === "visible";

}


function format(value, digits = 3) {

    return Number.isFinite(value)

        ? value.toFixed(digits)

        : "--";

}


function normalizeAngle(angle) {

    const pi = Math.PI;

    return (
        ((angle + pi) % (2 * pi) + 2 * pi)
        % (2 * pi)
    ) - pi;

}


function radToDeg(angle) {

    return Number.isFinite(angle)

        ? angle * 180 / Math.PI

        : null;

}


/*
 * @description : 检查里程计位姿有效性
 * @param odom : 里程计状态
 * @return : true 表示位姿有效
 */
function validPose(odom) {

    return (

        odom?.valid === true &&

        [
            odom.x_m,
            odom.y_m,
            odom.yaw_rad
        ].every(Number.isFinite)

    );

}


// =====================================================
// 4. 页面组件
// =====================================================

function metric(id, label, unit = "") {

    return `
        <div class="odom-metric">

            <span>${label}</span>

            <div>
                <strong id="${id}">--</strong>
                <small>${unit}</small>
            </div>

        </div>
    `;

}


/*
 * @description : 创建里程计实时位姿区块
 * @param prefix : DOM ID 前缀
 * @param title : 区块标题
 * @param type : 里程计类型
 * @return : HTML 字符串
 */
function posePanel(prefix, title, type) {

    return `
        <section class="odom-panel odom-pose-${type}">

            <div class="odom-panel-header">

                <h3>${title}</h3>

                <span
                    id="${prefix}-status"
                    class="odom-state-label">

                    等待数据

                </span>

            </div>

            <div class="odom-metric-grid">

                ${metric(`${prefix}-x`, "X 坐标", "m")}

                ${metric(`${prefix}-y`, "Y 坐标", "m")}

                ${metric(`${prefix}-yaw`, "航向角", "°")}

                ${metric(`${prefix}-linear`, "线速度", "m/s")}

                ${metric(`${prefix}-angular`, "角速度", "rad/s")}

                ${metric(`${prefix}-interval`, "更新周期", "ms")}

            </div>

        </section>
    `;

}


// =====================================================
// 5. 页面结构
// =====================================================

function createPage() {

    const poseRows = [

        ["x", "X 坐标", "m"],

        ["y", "Y 坐标", "m"],

        ["yaw", "航向角", "°"],

        ["linear", "线速度", "m/s"],

        ["angular", "角速度", "rad/s"],

        ["interval", "更新周期", "ms"]

    ].map(([key, label, unit]) => `

        <tr>

            <td>
                ${label}
                <small>${unit}</small>
            </td>

            <td
                id="wheel-${key}"
                class="odom-wheel-value">
                --
            </td>

            <td
                id="fused-${key}"
                class="odom-fused-value">
                --
            </td>

        </tr>

    `).join("");

    return `
        <section
            id="page-odom"
            class="page-view odom-page"
            data-page="odom"
            hidden
            aria-hidden="true">

            <!-- 页面标题 -->

            <div class="page-header">

                <div class="page-header-info">

                    <span class="page-eyebrow">
                        LOCALIZATION
                    </span>

                    <h2 class="page-title">
                        里程计与状态估计
                    </h2>

                    <p class="page-description">
                        Wheel Odometry / IMU Fusion
                    </p>

                </div>

            </div>

            <!-- 主工作区 -->

            <div class="odom-workspace">

                <!-- 左侧：二维轨迹 -->

                <section class="odom-panel odom-trajectory">

                    <div class="odom-panel-header">

                        <h3>二维运动轨迹</h3>

                        <button
                            id="odom-reset"
                            type="button"
                            class="motor-control-button">

                            重置里程计

                        </button>

                        <button
                            id="odom-clear"
                            type="button"
                            class="motor-control-button">

                            清空轨迹

                        </button>

                    </div>

                    <div class="odom-track-options">

                        <label class="odom-legend-wheel">

                            <input
                                id="show-wheel-track"
                                type="checkbox"
                                checked>

                            轮式里程计

                        </label>

                        <label class="odom-legend-fused">

                            <input
                                id="show-fused-track"
                                type="checkbox"
                                checked>

                            EKF 融合里程计

                        </label>

                    </div>

                    <canvas
                        id="odom-canvas"
                        aria-label="双里程计运动轨迹">
                    </canvas>

                    <div class="odom-track-summary">

                        ${metric(
                            "track-position-difference",
                            "位置估计差",
                            "m"
                        )}

                        ${metric(
                            "track-heading-difference",
                            "航向估计差",
                            "°"
                        )}

                    </div>

                    <p
                        id="odom-chart-info"
                        class="odom-note">
                    </p>

                </section>

                <!-- 右侧：实时位姿 -->

                <section class="odom-panel odom-data-panel">

                    <div class="odom-panel-header">

                        <h3>实时位姿</h3>

                        <span class="odom-frame">
                            odom / base_footprint
                        </span>

                    </div>

                    <div class="odom-table-wrapper">

                        <table class="odom-pose-table">

                            <thead>

                                <tr>

                                    <th>参数</th>

                                    <th class="odom-wheel-value">

                                        轮式

                                        <small
                                            id="wheel-status"
                                            class="odom-state-label">

                                            等待数据

                                        </small>

                                    </th>

                                    <th class="odom-fused-value">

                                        融合

                                        <small
                                            id="fused-status"
                                            class="odom-state-label">

                                            等待数据

                                        </small>

                                    </th>

                                </tr>

                            </thead>

                            <tbody>

                                ${poseRows}

                            </tbody>

                        </table>

                    </div>

                    <div class="odom-section-divider"></div>

                    <h4>编码器与累计里程</h4>

                    <div class="odom-metric-grid">

                        ${metric(
                            "odom-right",
                            "M1 右轮位移",
                            "m"
                        )}

                        ${metric(
                            "odom-left",
                            "M2 左轮位移",
                            "m"
                        )}

                        ${metric(
                            "odom-distance",
                            "累计路程",
                            "m"
                        )}

                        ${metric(
                            "odom-age",
                            "数据年龄",
                            "ms"
                        )}

                    </div>

                </section>

                <!-- 下方：EKF 运行状态 -->

                <section class="odom-panel odom-diagnostics">

                    <div class="odom-panel-header">

                        <h3>EKF 运行诊断</h3>

                        <span
                            id="ekf-mode"
                            class="odom-state-label">

                            等待数据

                        </span>

                    </div>

                    <div class="odom-diagnostic-grid">

                        ${metric(
                            "ekf-gain",
                            "卡尔曼增益"
                        )}

                        ${metric(
                            "ekf-innovation",
                            "观测残差",
                            "°"
                        )}

                        ${metric(
                            "ekf-samples",
                            "更新次数"
                        )}

                        ${metric(
                            "ekf-imu-used",
                            "IMU 参与融合"
                        )}

                        ${metric(
                            "ekf-interval",
                            "融合周期",
                            "ms"
                        )}

                        ${metric(
                            "ekf-imu-age",
                            "IMU 数据年龄",
                            "ms"
                        )}

                    </div>

                    <div class="odom-weight-panel">

                        <div class="odom-weight-label">

                            <span class="odom-wheel-value">

                                轮式权重

                                <strong id="wheel-weight">
                                    --
                                </strong>

                            </span>

                            <span class="odom-fused-value">

                                IMU 权重

                                <strong id="imu-weight">
                                    --
                                </strong>

                            </span>

                        </div>

                        <div class="odom-weight-track">

                            <div id="wheel-weight-bar"></div>

                            <div id="imu-weight-bar"></div>

                        </div>

                    </div>

                    <p
                        id="ekf-error"
                        class="odom-note">

                        等待融合数据

                    </p>

                </section>

                <!-- 高级诊断：默认折叠 -->

                <details class="odom-panel odom-advanced">

                    <summary>
                        高级诊断
                        <small>航向对比 / 协方差</small>
                    </summary>

                    <div class="odom-advanced-grid">

                        <div>

                            <h4>相对航向</h4>

                            <div class="odom-metric-grid">

                                ${metric(
                                    "heading-wheel",
                                    "轮式航向",
                                    "°"
                                )}

                                ${metric(
                                    "heading-imu",
                                    "IMU 航向",
                                    "°"
                                )}

                                ${metric(
                                    "heading-fused",
                                    "融合航向",
                                    "°"
                                )}

                                ${metric(
                                    "heading-difference",
                                    "相对航向差",
                                    "°"
                                )}

                            </div>

                        </div>

                        <div>

                            <h4>位姿估计不确定性</h4>

                            <div class="odom-metric-grid">

                                ${metric(
                                    "ekf-cov-x",
                                    "X 方差",
                                    "m²"
                                )}

                                ${metric(
                                    "ekf-cov-y",
                                    "Y 方差",
                                    "m²"
                                )}

                                ${metric(
                                    "ekf-cov-yaw",
                                    "Yaw 方差",
                                    "rad²"
                                )}

                                ${metric(
                                    "ekf-yaw-std",
                                    "航向标准差",
                                    "°"
                                )}

                            </div>

                        </div>

                    </div>

                    <p class="odom-note">
                        相对航向以首次共同有效的采样为基准。
                        协方差表示滤波器估计的不确定性。
                        清空轨迹仅清除网页历史记录，
                        不改变 MCU 或 EKF 状态。
                    </p>

                </details>

            </div>

        </section>
    `;

}


// =====================================================
// 6. 历史轨迹管理
// =====================================================

function clearHistory() {

    state.wheelPoints.length = 0;

    state.fusedPoints.length = 0;

    state.headingBaseline = null;

}


function invalidateTelemetry() {

    state.latest = null;

    state.lastAt = null;

    state.lastFusedSample = null;

    state.lastTotalDistance = null;

    clearHistory();

}


/*
 * @description : 添加有效轨迹点
 * @param points : 历史轨迹数组
 * @param odom : 里程计状态
 */
function appendPoint(points, odom) {

    if (!validPose(odom)) {

        return;

    }

    const point = {

        x: odom.x_m,

        y: odom.y_m

    };

    const last = points.at(-1);

    if (

        !last ||

        Math.hypot(
            point.x - last.x,
            point.y - last.y
        ) >= MIN_DISTANCE_M

    ) {

        points.push(point);

        if (points.length > MAX_POINTS) {

            points.shift();

        }

    }

}


// =====================================================
// 7. 遥测数据处理
// =====================================================


async function requestOdomReset() {

    if (state.resetPending) {

        return;

    }

    if (!window.confirm(

        "将当前位置和朝向设置为新的里程计原点？" +

        "\\n请确认机器人已经停止且驱动器关闭。"

    )) {

        return;

    }

    const button = query("#odom-reset");

    state.resetPending = true;

    button.disabled = true;

    button.textContent = "重置中...";

    try {

        const response = await fetch(

            "/api/odom/reset",

            {
                method: "POST",

                headers: {
                    "Content-Type": "application/json"
                },

                body: JSON.stringify({
                    confirm: true
                }),

                signal: AbortSignal.timeout(3000)
            }

        );

        const result = await response.json();

        if (!response.ok || result.success !== true) {

            throw new Error(

                result.message || "Reset request failed."

            );

        }

        state.resetRequestId = result.request_id;

        const requestId = result.request_id;

        // 只有收到后端实际执行结果，才显示重置成功

        window.setTimeout(() => {

            if (
                state.resetPending &&
                state.resetRequestId === requestId
            ) {

                finishOdomReset();

                window.alert(
                    "未收到重置确认，请检查当前里程计状态。"
                );

            }

        }, 3500);

    } catch (error) {

        finishOdomReset();

        window.alert(

            `里程计重置失败：${error.message}`

        );

    }

}


function finishOdomReset() {

    state.resetPending = false;

    state.resetRequestId = null;

    const button = query("#odom-reset");

    button.disabled = false;

    button.textContent = "重置里程计";

}


function handleTelemetry(event) {

    const payload = event?.payload ?? event;

    const chassis = payload?.chassis;

    const wheel = chassis?.odom;

    const imu = chassis?.imu;

    const fused = chassis?.fused_odom;

    const originId = wheel?.origin_id;

    const resetResult = chassis?.odom_reset;

    if (Number.isInteger(originId)) {

        if (
            state.lastOriginId !== null &&
            originId !== state.lastOriginId
        ) {

            // 不连接不同原点下的运动轨迹

            clearHistory();

            state.lastFusedSample = null;

            state.lastTotalDistance = null;

        }

        state.lastOriginId = originId;

    }

    if (
        state.resetPending &&
        state.resetRequestId !== null &&
        resetResult?.request_id === state.resetRequestId
    ) {

        if (resetResult.state === "completed") {

            finishOdomReset();

            console.info(
                "Odometry reset completed:",
                resetResult.origin_id
            );

        } else if (resetResult.state === "failed") {

            finishOdomReset();

            window.alert(
                `重置失败：${resetResult.message}`
            );

        }

    }

    const now = performance.now();

    // 通信间断后不连接新旧轨迹

    if (

        state.lastAt !== null &&

        now - state.lastAt >
            TELEMETRY_TIMEOUT_MS

    ) {

        clearHistory();

    }

    // 检测轮式累计里程重置

    if (

        Number.isFinite(wheel?.total_distance_m) &&

        Number.isFinite(state.lastTotalDistance) &&

        wheel.total_distance_m <
            state.lastTotalDistance - 0.0005

    ) {

        clearHistory();

    }

    if (validPose(wheel)) {

        state.lastTotalDistance =
            wheel.total_distance_m;

    }

    // 检测融合模块重新初始化

    if (

        Number.isInteger(fused?.sample_count) &&

        Number.isInteger(state.lastFusedSample) &&

        fused.sample_count <
            state.lastFusedSample

    ) {

        clearHistory();

    }

    if (Number.isInteger(fused?.sample_count)) {

        state.lastFusedSample =
            fused.sample_count;

    }

    state.latest = {

        wheel,

        imu,

        fused

    };

    state.lastAt = now;

    // 分别记录两条轨迹

    if (validPose(wheel)) {

        appendPoint(
            state.wheelPoints,
            wheel
        );

    } else {

        state.wheelPoints.length = 0;

    }

    if (validPose(fused)) {

        appendPoint(
            state.fusedPoints,
            fused
        );

    } else {

        // 融合状态失效时不继续延伸旧轨迹

        state.fusedPoints.length = 0;

    }

    // 建立统一航向比较基准

    if (

        validPose(wheel) &&

        validPose(fused) &&

        imu?.valid === true &&

        Number.isFinite(
            imu.continuous_yaw_rad
        )

    ) {

        if (!state.headingBaseline) {

            state.headingBaseline = {

                wheel: wheel.yaw_rad,

                fused: fused.yaw_rad,

                imu: imu.continuous_yaw_rad

            };

        }

    } else {

        state.headingBaseline = null;

    }

}


// =====================================================
// 8. Canvas 绘图辅助函数
// =====================================================

/*
 * @description : 绘制单条运动轨迹
 */
function drawPath(
    ctx,
    points,
    odom,
    px,
    py,
    color
) {

    if (!points.length) {

        return;

    }

    ctx.strokeStyle = color;

    ctx.lineWidth = 2.5;

    ctx.lineJoin = "round";

    ctx.lineCap = "round";

    ctx.beginPath();

    points.forEach((point, index) => {

        if (index === 0) {

            ctx.moveTo(
                px(point.x),
                py(point.y)
            );

        } else {

            ctx.lineTo(
                px(point.x),
                py(point.y)
            );

        }

    });

    if (validPose(odom)) {

        ctx.lineTo(
            px(odom.x_m),
            py(odom.y_m)
        );

    }

    ctx.stroke();

}


/*
 * @description : 绘制机器人位置及朝向
 */
function drawRobot(
    ctx,
    odom,
    px,
    py,
    color,
    filled
) {

    if (!validPose(odom)) {

        return;

    }

    ctx.save();

    ctx.translate(

        px(odom.x_m),

        py(odom.y_m)

    );

    // Canvas Y 轴向下，需要对航向反号

    ctx.rotate(-odom.yaw_rad);

    ctx.beginPath();

    ctx.moveTo(17, 0);

    ctx.lineTo(-11, -10);

    ctx.lineTo(-6, 0);

    ctx.lineTo(-11, 10);

    ctx.closePath();

    ctx.strokeStyle = color;

    ctx.fillStyle = color;

    ctx.lineWidth = 2;

    if (filled) {

        ctx.fill();

    } else {

        ctx.stroke();

    }

    ctx.restore();

}


// =====================================================
// 9. 双轨迹 Canvas 绘制
// =====================================================

function drawTrajectory(wheel, fused) {

    const canvas = query("#odom-canvas");

    const width = canvas.clientWidth;

    const height = canvas.clientHeight;

    if (width < 100 || height < 100) {

        return;

    }

    const ratio = window.devicePixelRatio || 1;

    const pixelWidth = Math.round(width * ratio);

    const pixelHeight = Math.round(height * ratio);

    if (

        canvas.width !== pixelWidth ||

        canvas.height !== pixelHeight

    ) {

        canvas.width = pixelWidth;

        canvas.height = pixelHeight;

    }

    const ctx = canvas.getContext("2d");

    if (!ctx) {

        return;

    }

    ctx.setTransform(
        ratio, 0, 0,
        ratio, 0, 0
    );

    ctx.clearRect(
        0, 0,
        width, height
    );

    const showWheel =
        query("#show-wheel-track").checked;

    const showFused =
        query("#show-fused-track").checked;

    // ---------------------------------------------
    // 9.1 统一坐标范围
    // ---------------------------------------------

    const points = [

        { x: 0, y: 0 },

        ...state.wheelPoints,

        ...state.fusedPoints

    ];

    for (const odom of [wheel, fused]) {

        if (validPose(odom)) {

            points.push({

                x: odom.x_m,

                y: odom.y_m

            });

        }

    }

    const minX = Math.min(
        ...points.map(p => p.x)
    );

    const maxX = Math.max(
        ...points.map(p => p.x)
    );

    const minY = Math.min(
        ...points.map(p => p.y)
    );

    const maxY = Math.max(
        ...points.map(p => p.y)
    );

    const spanX = Math.max(
        0.5,
        maxX - minX
    );

    const spanY = Math.max(
        0.5,
        maxY - minY
    );

    const centerX = (minX + maxX) / 2;

    const centerY = (minY + maxY) / 2;

    const padding = 40;

    const scale = Math.min(

        (width - padding * 2) / spanX,

        (height - padding * 2) / spanY

    );

    if (!Number.isFinite(scale) || scale <= 0) {

        return;

    }

    const px = x =>

        width / 2 +
        (x - centerX) * scale;

    const py = y =>

        height / 2 -
        (y - centerY) * scale;


    // ---------------------------------------------
    // 9.2 自适应网格
    // ---------------------------------------------

    const rawStep = 55 / scale;

    const magnitude = Math.pow(

        10,

        Math.floor(
            Math.log10(rawStep)
        )

    );

    const gridStep = [1, 2, 5, 10]
        .map(v => v * magnitude)
        .find(v => v >= rawStep);

    const left =
        centerX - width / 2 / scale;

    const right =
        centerX + width / 2 / scale;

    const bottom =
        centerY - height / 2 / scale;

    const top =
        centerY + height / 2 / scale;

    ctx.strokeStyle = COLORS.grid;

    ctx.lineWidth = 1;

    ctx.beginPath();

    for (

        let x =
            Math.ceil(left / gridStep) * gridStep;

        x <= right;

        x += gridStep

    ) {

        ctx.moveTo(px(x), 0);

        ctx.lineTo(px(x), height);

    }

    for (

        let y =
            Math.ceil(bottom / gridStep) * gridStep;

        y <= top;

        y += gridStep

    ) {

        ctx.moveTo(0, py(y));

        ctx.lineTo(width, py(y));

    }

    ctx.stroke();


    // ---------------------------------------------
    // 9.3 坐标轴与原点
    // ---------------------------------------------

    ctx.strokeStyle = COLORS.axis;

    ctx.beginPath();

    ctx.moveTo(0, py(0));

    ctx.lineTo(width, py(0));

    ctx.moveTo(px(0), 0);

    ctx.lineTo(px(0), height);

    ctx.stroke();

    ctx.font = "12px monospace";

    ctx.fillStyle = COLORS.text;

    ctx.fillText(
        "X",
        width - 20,
        py(0) - 8
    );

    ctx.fillText(
        "Y",
        px(0) + 8,
        18
    );

    ctx.fillStyle = COLORS.origin;

    ctx.beginPath();

    ctx.arc(

        px(0),

        py(0),

        4,

        0,

        Math.PI * 2

    );

    ctx.fill();


    // ---------------------------------------------
    // 9.4 原始轮式里程计轨迹
    // ---------------------------------------------

    if (showWheel) {

        drawPath(

            ctx,

            state.wheelPoints,

            wheel,

            px,

            py,

            COLORS.wheel

        );

    }


    // ---------------------------------------------
    // 9.5 EKF 融合里程计轨迹
    // ---------------------------------------------

    if (showFused) {

        drawPath(

            ctx,

            state.fusedPoints,

            fused,

            px,

            py,

            COLORS.fused

        );

    }


    // ---------------------------------------------
    // 9.6 当前机器人位置
    // ---------------------------------------------

    if (showFused) {

        drawRobot(

            ctx,

            fused,

            px,

            py,

            COLORS.fused,

            true

        );

    }

    if (showWheel) {

        drawRobot(

            ctx,

            wheel,

            px,

            py,

            COLORS.wheel,

            false

        );

    }


    // ---------------------------------------------
    // 9.7 比例尺
    // ---------------------------------------------

    const ruler = gridStep * scale;

    ctx.strokeStyle = COLORS.text;

    ctx.lineWidth = 1.5;

    ctx.beginPath();

    ctx.moveTo(18, height - 20);

    ctx.lineTo(18 + ruler, height - 20);

    ctx.stroke();

    ctx.fillStyle = COLORS.text;

    ctx.fillText(

        `${Number(gridStep.toPrecision(3))} m`,

        18,

        height - 28

    );

}


// =====================================================
// 10. 位姿面板渲染
// =====================================================

function renderPose(prefix, odom) {

    const valid = validPose(odom);

    const status = query(
        `#${prefix}-status`
    );

    status.textContent = valid

        ? "数据有效"

        : "数据无效";

    status.dataset.valid = String(valid);

    const data = valid ? odom : null;

    const values = {

        x: data?.x_m,

        y: data?.y_m,

        yaw: radToDeg(data?.yaw_rad),

        linear: data?.velocity_valid

            ? data.linear_mps

            : null,

        angular: data?.velocity_valid

            ? data.angular_radps

            : null,

        interval: data?.sample_interval_ms

    };

    for (const [key, value] of Object.entries(values)) {

        query(
            `#${prefix}-${key}`
        ).textContent = format(value);

    }

}


// =====================================================
// 11. 航向对比渲染
// =====================================================

function renderHeading(wheel, imu, fused) {

    let wheelAngle = null;

    let imuAngle = null;

    let fusedAngle = null;

    let difference = null;

    const baseline = state.headingBaseline;

    if (

        baseline &&

        validPose(wheel) &&

        validPose(fused) &&

        imu?.valid === true &&

        Number.isFinite(
            imu.continuous_yaw_rad
        )

    ) {

        wheelAngle = normalizeAngle(

            wheel.yaw_rad -
            baseline.wheel

        );

        imuAngle = normalizeAngle(

            imu.continuous_yaw_rad -
            baseline.imu

        );

        fusedAngle = normalizeAngle(

            fused.yaw_rad -
            baseline.fused

        );

        difference = normalizeAngle(

            fusedAngle -
            wheelAngle

        );

    }

    query("#heading-wheel").textContent =
        format(radToDeg(wheelAngle));

    query("#heading-imu").textContent =
        format(radToDeg(imuAngle));

    query("#heading-fused").textContent =
        format(radToDeg(fusedAngle));

    query("#heading-difference").textContent =
        format(radToDeg(difference));

}


// =====================================================
// 12. EKF 状态渲染
// =====================================================

function renderEKF(fused, imu) {

    const valid = validPose(fused);

    const mode = query("#ekf-mode");

    mode.textContent =

        MODE_LABELS[fused?.mode] ??
        "等待数据";

    mode.dataset.valid = String(valid);

    mode.dataset.mode =
        fused?.mode ?? "waiting";

    query("#ekf-gain").textContent =
        format(fused?.kalman_gain, 4);

    query("#ekf-innovation").textContent =
        format(
            radToDeg(fused?.innovation_rad),
            4
        );

    query("#ekf-samples").textContent =
        format(fused?.sample_count, 0);

    query("#ekf-interval").textContent =
        format(fused?.sample_interval_ms, 2);

    query("#ekf-imu-age").textContent =
        format(imu?.age_ms, 1);

    query("#ekf-imu-used").textContent =

        valid

            ? fused.imu_used ? "是" : "否"

            : "--";


    // ---------------------------------------------
    // 12.1 融合权重
    // ---------------------------------------------

    const gain = fused?.kalman_gain;

    const weightValid =

        valid &&

        fused.mode !== "baseline" &&

        fused.mode !== "stationary" &&

        Number.isFinite(gain) &&

        gain >= 0 && gain <= 1;

    const imuWeight = weightValid

        ? gain * 100

        : 0;

    const wheelWeight = weightValid

        ? 100 - imuWeight

        : 0;

    query("#wheel-weight").textContent =

        weightValid

            ? `${wheelWeight.toFixed(2)}%`

            : "--";

    query("#imu-weight").textContent =

        weightValid

            ? `${imuWeight.toFixed(2)}%`

            : "--";

    query("#wheel-weight-bar").style.width =
        `${wheelWeight}%`;

    query("#imu-weight-bar").style.width =
        `${imuWeight}%`;


    // ---------------------------------------------
    // 12.2 协方差
    // ---------------------------------------------

    const covariance = valid

        ? fused.pose_covariance

        : null;

    const px = covariance?.[0]?.[0];

    const py = covariance?.[1]?.[1];

    const pt = covariance?.[2]?.[2];

    query("#ekf-cov-x").textContent =
        format(px, 6);

    query("#ekf-cov-y").textContent =
        format(py, 6);

    query("#ekf-cov-yaw").textContent =
        format(pt, 6);

    query("#ekf-yaw-std").textContent =

        Number.isFinite(pt) && pt >= 0

            ? format(
                radToDeg(Math.sqrt(pt)),
                3
            )

            : "--";


    // ---------------------------------------------
    // 12.3 异常状态
    // ---------------------------------------------

    const message = query("#ekf-error");

    if (fused?.error) {

        message.textContent =
            `融合异常：${fused.error}`;

    } else if (fused?.mode === "imu_rejected") {

        message.textContent =
            "IMU 本次观测异常，已拒绝该观测。";

    } else if (fused?.mode === "stationary") {

        const duration = format(

            fused.stationary_duration_ms / 1000,

            1

        );

        message.textContent =

            `静止航向约束已启用，持续 ${duration} s。`;

    } else if (fused?.mode === "wheel_only") {

        message.textContent =
            "当前仅使用轮式里程计。";

    } else if (fused?.mode === "baseline") {

        message.textContent =
            "已建立初始位姿，等待下一次采样。";

    } else if (valid) {

        message.textContent =
            "融合数据正常，无运行异常。";

    } else {

        message.textContent =
            "等待有效融合数据。";

    }

}


// =====================================================
// 13. 页面刷新
// =====================================================

function render() {

    if (!isVisible()) {

        return;

    }

    const age = state.lastAt === null

        ? Infinity

        : performance.now() - state.lastAt;

    const fresh =

        state.latest !== null &&

        age <= TELEMETRY_TIMEOUT_MS;

    const wheel = fresh

        ? state.latest.wheel

        : null;

    const imu = fresh

        ? state.latest.imu

        : null;

    const fused = fresh

        ? state.latest.fused

        : null;


    // ---------------------------------------------
    // 13.1 实时位姿
    // ---------------------------------------------

    renderPose("wheel", wheel);

    renderPose("fused", fused);


    // ---------------------------------------------
    // 13.2 编码器累计数据
    // ---------------------------------------------

    const raw = validPose(wheel)

        ? wheel

        : null;

    query("#odom-right").textContent =
        format(raw?.right_distance_m);

    query("#odom-left").textContent =
        format(raw?.left_distance_m);

    query("#odom-distance").textContent =
        format(raw?.total_distance_m);

    query("#odom-age").textContent =
        format(age, 1);


    // ---------------------------------------------
    // 13.3 航向与 EKF
    // ---------------------------------------------

    renderHeading(
        wheel,
        imu,
        fused
    );

    renderEKF(
        fused,
        imu
    );


    // ---------------------------------------------
    // 13.4 两组位姿差异
    // ---------------------------------------------

    let positionDifference = null;

    let headingDifference = null;

    if (

        validPose(wheel) &&

        validPose(fused)

    ) {

        positionDifference = Math.hypot(

            fused.x_m - wheel.x_m,

            fused.y_m - wheel.y_m

        );

        headingDifference = radToDeg(

            normalizeAngle(

                fused.yaw_rad -
                wheel.yaw_rad

            )

        );

    }

    query("#track-position-difference").textContent =
        format(positionDifference, 4);

    query("#track-heading-difference").textContent =
        format(headingDifference, 3);


    // ---------------------------------------------
    // 13.5 轨迹刷新
    // ---------------------------------------------

    query("#odom-chart-info").textContent =

        `${fresh ? "实时数据" : "数据已过期，保留历史轨迹"}` +

        ` · 轮式 ${state.wheelPoints.length}` +

        ` · 融合 ${state.fusedPoints.length}` +

        ` · 每组最多 ${MAX_POINTS} 点`;

    drawTrajectory(
        wheel,
        fused
    );

}


// =====================================================
// 14. 页面初始化
// =====================================================

export function initializeOdomPage() {

    if (state.root) {

        return true;

    }

    const container = document.getElementById(
        "page-container"
    );

    const headingNav = document.querySelector(
        '[data-route="heading"]'
    )?.closest("li");

    if (!container || !headingNav) {

        return false;

    }


    // ---------------------------------------------
    // 14.1 创建导航入口
    // ---------------------------------------------

    const nav = document.createElement("li");

    nav.innerHTML = `
        <button
            type="button"
            class="sidebar-nav-item"
            data-route="odom">

            <span class="sidebar-nav-icon">

                <svg
                    width="20"
                    height="20"
                    viewBox="0 0 24 24"
                    fill="none"
                    stroke="currentColor"
                    stroke-width="1.8">

                    <circle cx="5" cy="19" r="2"/>

                    <circle cx="19" cy="5" r="2"/>

                    <path d="M7 19H14Q19 19 19 14V7"/>

                </svg>

            </span>

            <span class="sidebar-nav-label">
                里程计
            </span>

        </button>
    `;

    headingNav.after(nav);


    // ---------------------------------------------
    // 14.2 创建页面
    // ---------------------------------------------

    const wrapper = document.createElement("div");

    wrapper.innerHTML = createPage();

    state.root = wrapper.firstElementChild;

    container.appendChild(state.root);


    // ---------------------------------------------
    // 14.3 加载样式
    // ---------------------------------------------

    const stylesheet = document.createElement("link");

    stylesheet.rel = "stylesheet";

    stylesheet.href = new URL(

        "../../css/pages/odom.css",

        import.meta.url

    ).href;

    document.head.appendChild(stylesheet);


    // ---------------------------------------------
    // 14.4 绑定页面操作
    // ---------------------------------------------

    query("#odom-reset").addEventListener(

        "click",

        requestOdomReset

    );

    query("#odom-clear").addEventListener(

        "click",

        () => {

            clearHistory();

            render();

        }

    );

    for (const id of [

        "#show-wheel-track",

        "#show-fused-track"

    ]) {

        query(id).addEventListener(
            "change",
            render
        );

    }


    // ---------------------------------------------
    // 14.5 订阅 MCU 遥测
    // ---------------------------------------------

    subscribeMCUEvent(

        MCU_EVENTS.TELEMETRY,

        handleTelemetry

    );

    subscribeMCUEvent(

        MCU_EVENTS.STATUS,

        event => {

            if (
                event.status !==
                MCU_STATUS.CONNECTED
            ) {

                invalidateTelemetry();

            }

        }

    );


    // ---------------------------------------------
    // 14.6 定时刷新
    // ---------------------------------------------

    // 仅页面可见时绘制 Canvas

    setInterval(
        render,
        100
    );

    return true;

}