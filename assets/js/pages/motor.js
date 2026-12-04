/*
 * @description : 双轮开环 PWM 调试页面
 */

import {
    MCU_STATUS,
    MOTOR_LIST,
    PWM_CONFIG,
    HARDWARE_CONFIG,
    COMMUNICATION_CONFIG
} from "../config.js";

import {
    getState,
    subscribe
} from "../core/store.js";

import {
    sendMessage,
    isSocketConnected
} from "../core/socket.js";

import {
    getWheelSpeed,
    formatMetric
} from "../core/speed.js";

import {
    sendMCUCommand,
    sendMotorPWM,
    stopMotor,
    stopAllMotors,
    requestTelemetry,
    subscribeMCUEvent,
    MCU_EVENTS
} from "../services/mcu-service.js";


// =====================================================
// 1. 页面状态
// =====================================================

// MOTOR_SPEED_CHART_V1

const SPEED_CHART_CONFIG = Object.freeze({

    duration: 30000,

    maxSamples: 1000,

    maxGap: 1000,

    m1Color: "#60a5fa",

    m2Color: "#39c5bb"

});

const pageState = {

    speedHistory: [],

    speedChartBreak: true,
    root: null,
    telemetry: null,
    lastTelemetryAt: 0,
    pending: new Map(),

    // 当前等待确认的双轮PWM指令。
    dualPending: null,

    direction: {
        M1: "forward",
        M2: "forward"
    },

    pwm: {
        M1: PWM_CONFIG.default,
        M2: PWM_CONFIG.default
    }
};


// =====================================================
// 2. 页面组件
// =====================================================

/*
 * @description : 创建实时指标组件
 * @return      : HTML 字符串
 */
function metric(id, label, unit) {

    return `
        <div class="motor-metric">
            <span class="motor-metric-label">
                ${label}
            </span>

            <strong class="motor-metric-value" id="${id}">
                --
            </strong>

            <span class="motor-metric-unit">
                ${unit}
            </span>
        </div>
    `;

}

/*
 * @description : 创建单轮电机调试卡片
 * @return      : HTML 字符串
 */
function createMotorCard(motor) {

    const id = motor.id;

    return `
        <article class="motor-wheel-card">

            <header class="motor-wheel-header">
                <div>
                    <p class="motor-wheel-subtitle">
                        ${motor.side.toUpperCase()} WHEEL
                    </p>
                    <h3>${id} · ${motor.label}</h3>
                </div>

                <span class="motor-wheel-state"
                      id="${id}-mode">--</span>
            </header>

            <div class="motor-wheel-metrics">

                ${metric(`${id}-mmps`, "车轮线速度", "mm/s")}

                ${metric(`${id}-rpm`, "实际转速", "RPM")}

                ${metric(`${id}-pwm`, "输出 PWM", "/ 255")}

                ${metric(`${id}-cps`, "编码器频率", "CPS")}

                ${metric(`${id}-count`, "累计计数", "Count")}

            </div>

            <div class="motor-control-section">

                <label class="motor-control-label">
                    电机方向
                </label>

                <div class="motor-direction-group">

                    <button class="motor-direction-button is-active"
                            data-action="direction"
                            data-motor="${id}"
                            data-direction="forward">
                        ↑ 正转
                    </button>

                    <button class="motor-direction-button"
                            data-action="direction"
                            data-motor="${id}"
                            data-direction="reverse">
                        ↓ 反转
                    </button>

                </div>

            </div>

            <div class="motor-control-section">

                <div class="motor-pwm-header">
                    <span class="motor-control-label">
                        PWM 设置
                    </span>
                    <strong class="motor-pwm-value"
                            id="${id}-draft">
                        ${PWM_CONFIG.default}
                    </strong>
                </div>

                <input type="range"
                       class="motor-pwm-slider"
                       min="0"
                       max="${PWM_CONFIG.max}"
                       step="1"
                       value="${PWM_CONFIG.default}"
                       data-slider="${id}">

                <div class="motor-pwm-scale">
                    <span>0</span>
                    <span>64</span>
                    <span>128</span>
                    <span>192</span>
                    <span>255</span>
                </div>

                <input type="number"
                       class="motor-pwm-number"
                       min="0"
                       max="${PWM_CONFIG.max}"
                       step="1"
                       value="${PWM_CONFIG.default}"
                       data-number="${id}">

            </div>

            <div class="motor-wheel-actions">

                <button class="motor-control-button is-primary"
                        data-action="apply"
                        data-motor="${id}">
                    应用 PWM
                </button>

                <button class="motor-control-button"
                        data-action="stop"
                        data-motor="${id}">
                    停止电机
                </button>

            </div>

        </article>
    `;

}

/*
 * @description : 创建电机控制页面
 * @return      : HTML 字符串
 */
function createPage() {

    return `
        <section id="page-motor"
                 class="page-view motor-page"
                 data-page="motor"
                 hidden
                 aria-hidden="true">

            <div class="page-header">
                <div class="page-header-info">
                    <span class="page-eyebrow">
                        MOTOR CONTROL / PWM
                    </span>
                    <h2 class="page-title">
                        双轮电机控制
                    </h2>
                    <p class="page-description">
                        开环 PWM、编码器及车轮线速度测试。
                    </p>
                </div>
            </div>

            <div class="page-body motor-control-body">

                <section class="motor-control-toolbar">

                    <div class="motor-control-toolbar-header">
                        <div>
                            <h3>驱动器管理</h3>
                            <p>AT8833CQ / Dual Motor Driver</p>
                        </div>

                        <div class="motor-control-statuses">
                            <span id="motor-link"
                                  class="motor-status-badge">
                                MCU 未连接
                            </span>
                            <span id="motor-driver"
                                  class="motor-status-badge">
                                状态未知
                            </span>
                        </div>
                    </div>

                    <div class="motor-control-actions">

                        <button class="motor-control-button is-primary"
                                data-action="enable">
                            使能驱动器
                        </button>

                        <button class="motor-control-button"
                                data-action="disable">
                            关闭驱动器
                        </button>

                        <!-- DUAL_PWM_OUTPUT_V1 -->

                        <button class="motor-control-button is-primary"
                                data-action="apply-both">
                            双轮同步输出
                        </button>

                        <button class="motor-control-button"
                                data-action="stop-all">
                            双轮停止
                        </button>

                        <button class="motor-control-button is-danger"
                                data-action="disable">
                            紧急停止
                        </button>

                        <button class="motor-control-button"
                                data-action="refresh">
                            刷新数据
                        </button>

                    </div>

                    <div class="motor-telemetry-meta">

                        <span>
                            轮径
                            <strong>
                                ${HARDWARE_CONFIG.chassis.wheelDiameter}
                            </strong> mm
                        </span>

                        <span>
                            编码器 CPR
                            <strong>
                                ${HARDWARE_CONFIG.encoder.cpr}
                            </strong>
                        </span>

                        <span>
                            遥测频率
                            <strong id="motor-rate">--</strong> Hz
                        </span>

                        <span>
                            RPC 延迟
                            <strong id="motor-latency">--</strong> ms
                        </span>

                    </div>

                </section>

                <section class="motor-wheel-grid">
                    ${MOTOR_LIST.map(createMotorCard).join("")}
                </section>

                <section class="motor-control-toolbar">
                    <div id="motor-feedback"
                         class="motor-command-status"
                         data-level="info">
                        等待操作
                    </div>

                    <p class="motor-safety-note">
                        开环测试前请将机器人架空，
                        从低 PWM 开始逐步增加。
                    </p>
                </section>

                <section class="motor-control-toolbar motor-speed-panel">

                    <div class="motor-control-toolbar-header">

                        <div>
                            <h3>双轮实时速度曲线</h3>
                            <p>实际轮速 / 最近30秒 / mm/s</p>
                        </div>

                        <button type="button"
                                id="motor-clear-speed-chart"
                                class="motor-control-button">
                            清空曲线
                        </button>

                    </div>

                    <div class="motor-speed-summary">

                        <div>
                            <span>M1 右轮速度</span>
                            <strong id="motor-chart-m1">--</strong>
                            <small>mm/s</small>
                        </div>

                        <div>
                            <span>M2 左轮速度</span>
                            <strong id="motor-chart-m2">--</strong>
                            <small>mm/s</small>
                        </div>

                        <div>
                            <span>双轮速度差（绝对值）</span>
                            <strong id="motor-chart-difference">--</strong>
                            <small>mm/s</small>
                        </div>

                    </div>

                    <div class="motor-speed-legend">

                        <span class="motor-legend-m1">
                            M1 右轮实际速度
                        </span>

                        <span class="motor-legend-m2">
                            M2 左轮实际速度
                        </span>

                    </div>

                    <canvas id="motor-speed-chart"
                            class="motor-speed-chart"
                            role="img"
                            aria-label="双轮最近30秒实际速度曲线">
                    </canvas>

                    <p class="motor-speed-note">
                        正值表示正转，负值表示反转。
                        曲线使用MCU实际遥测，不代表PWM目标速度。
                    </p>

                </section>


            </div>

        </section>
    `;

}


// =====================================================
// 3. 辅助接口
// =====================================================

/*
 * @description : 获取页面元素
 * @return      : DOM 元素
 */
function query(selector) {
    return pageState.root.querySelector(selector);
}

/*
 * @description : 判断当前遥测是否有效
 * @return      : true 表示遥测可用
 */
function isReady() {

    return isSocketConnected() &&
        getState().connection.mcu.status === MCU_STATUS.CONNECTED &&
        pageState.telemetry !== null &&
        performance.now() - pageState.lastTelemetryAt < 1000;

}

/*
 * @description : 设置控制台反馈
 */
function feedback(message, level = "info") {

    const element = query("#motor-feedback");

    element.textContent = message;
    element.dataset.level = level;

}

/*
 * @description : 发送驱动器关闭指令
 * @return      : 请求 ID
 */
function disableDriver() {

    const requestId =
        `disable-${Date.now()}-${Math.random().toString(36).slice(2)}`;

    sendMessage({
        version: COMMUNICATION_CONFIG.socketio.protocolVersion,
        type: "command",
        command: "motor.disable",
        request_id: requestId,
        timestamp: Date.now(),
        payload: {}
    });

    return requestId;

}

/*
 * @description : 执行控制指令并跟踪 ACK
 */
function execute(action, dual = false) {

    try {

        const id = action();

        const timer = setTimeout(() => {

            pageState.pending.delete(id);

            if (pageState.dualPending === id) {

                pageState.dualPending = null;

                // 双轮指令确认超时，尝试关闭驱动器。
                if (
                    !pageState.root.hidden &&
                    isSocketConnected()
                ) {

                    execute(disableDriver);

                }

                feedback(
                    "双轮输出确认超时，请确认驱动器已停止。",
                    "error"
                );

            } else {

                feedback("指令确认超时", "error");

            }

            render();

        }, 3000);

        pageState.pending.set(id, timer);

        if (dual) {

            pageState.dualPending = id;

        }

        render();

        feedback("等待 MCU 确认", "pending");

    } catch (error) {

        feedback(error.message, "error");

    }

}


// =====================================================
// 4. 页面渲染
// =====================================================

/*
 * @description : 刷新电机实时状态
 */
function render() {

    if (!pageState.root) return;

    const ready = isReady();

    const enabled =
        ready && pageState.telemetry.driver_enabled === true;

    const fault =
        ready && pageState.telemetry.driver_fault === true;

    const link = query("#motor-link");

    link.textContent = ready ? "MCU 已连接" : "等待遥测";

    link.className =
        `motor-status-badge ${ready ? "is-online" : "is-offline"}`;

    const driver = query("#motor-driver");

    driver.textContent =
        !ready ? "状态未知" :
        fault ? "驱动器故障" :
        enabled ? "已使能" : "休眠";

    driver.className =
        `motor-status-badge ${
            fault ? "is-fault" :
            enabled ? "is-online" : "is-idle"
        }`;

    query("#motor-rate").textContent = formatMetric(
        ready ? pageState.telemetry.sample_rate_hz : null,
        1
    );

    query("#motor-latency").textContent = formatMetric(
        ready ? pageState.telemetry.rpc_latency_ms : null,
        2
    );

    for (const id of ["M1", "M2"]) {

        const data = ready
            ? pageState.telemetry.motors[id] ?? {}
            : {};

        const speed = getWheelSpeed(data);

        query(`#${id}-mmps`).textContent =
            formatMetric(speed.actualMMPS);

        query(`#${id}-rpm`).textContent =
            formatMetric(speed.actualRPM);

        query(`#${id}-pwm`).textContent =
            formatMetric(data.pwm, 0);

        query(`#${id}-cps`).textContent =
            formatMetric(data.cps, 1);

        query(`#${id}-count`).textContent =
            data.encoder_count ?? data.count ?? "--";

        query(`#${id}-mode`).textContent =
            data.mode === "pid" ? "速度闭环" :
            data.mode === "pwm" ? "开环 PWM" :
            ready ? "待机" : "--";

        pageState.root.querySelectorAll(
            `[data-action="direction"][data-motor="${id}"]`
        ).forEach(button => {

            button.classList.toggle(
                "is-active",
                button.dataset.direction === pageState.direction[id]
            );

        });

    }

    query('[data-action="enable"]').disabled =
        !ready || enabled || fault;

    query('[data-action="refresh"]').disabled = !ready;

    // 双轮输出必须等待驱动器就绪及上一条指令完成。
    query('[data-action="apply-both"]').disabled =
        !ready ||
        !enabled ||
        fault ||
        pageState.pending.size > 0;

    pageState.root.querySelectorAll(
        '[data-action="apply"],' +
        '[data-action="direction"],' +
        '[data-slider],[data-number]'
    ).forEach(element => {

        element.disabled =
            !enabled ||
            fault ||
            pageState.dualPending !== null;

    });

    pageState.root.querySelectorAll(
        '[data-action="disable"],' +
        '[data-action="stop"],' +
        '[data-action="stop-all"]'
    ).forEach(element => {

        element.disabled = !isSocketConnected();

    });

}


// =====================================================
// 5. 遥测与确认处理
// =====================================================

/*
 * @description : 接收实时遥测
 */

// =====================================================
// 实时双轮速度曲线
// =====================================================

/*
 * @description : 判断电机速度曲线是否可见
 * @return : true表示允许采样及绘制
 */
function speedChartVisible() {

    return Boolean(pageState.root) &&
        !pageState.root.hidden &&
        document.visibilityState === "visible";

}


/*
 * @description : 清理超出时间窗口的速度历史
 * @param now : 当前单调时钟时间，单位ms
 */
function trimSpeedHistory(now) {

    const history = pageState.speedHistory;

    while (
        history.length >
            SPEED_CHART_CONFIG.maxSamples ||

        (
            history.length > 0 &&
            history[0].time <
                now - SPEED_CHART_CONFIG.duration
        )
    ) {

        history.shift();

    }

}


/*
 * @description : 采集MCU真实双轮速度
 * @param payload : 电机遥测数据
 */
function recordMotorSpeed(payload) {

    if (!speedChartVisible() || !isReady()) {

        pageState.speedChartBreak = true;

        return;

    }

    const now = performance.now();

    const m1 = getWheelSpeed(
        payload.motors.M1
    ).actualMMPS;

    const m2 = getWheelSpeed(
        payload.motors.M2
    ).actualMMPS;

    pageState.speedHistory.push({

        time: now,

        m1: Number.isFinite(m1) ? m1 : null,

        m2: Number.isFinite(m2) ? m2 : null,

        breakBefore: pageState.speedChartBreak

    });

    pageState.speedChartBreak = false;

    trimSpeedHistory(now);

}


/*
 * @description : 更新速度曲线及实时速度差
 */
function drawMotorSpeedChart() {

    if (!speedChartVisible()) {

        pageState.speedChartBreak = true;

        return;

    }

    const canvas = query("#motor-speed-chart");

    if (!canvas) return;

    const ready = isReady();

    const m1 = ready
        ? getWheelSpeed(
            pageState.telemetry.motors.M1
        ).actualMMPS
        : null;

    const m2 = ready
        ? getWheelSpeed(
            pageState.telemetry.motors.M2
        ).actualMMPS
        : null;

    if (!ready) {

        pageState.speedChartBreak = true;

    }

    query("#motor-chart-m1").textContent =
        formatMetric(m1, 1);

    query("#motor-chart-m2").textContent =
        formatMetric(m2, 1);

    query("#motor-chart-difference").textContent =
        Number.isFinite(m1) && Number.isFinite(m2)
            ? Math.abs(m1 - m2).toFixed(1)
            : "--";

    const width = canvas.clientWidth;
    const height = canvas.clientHeight;

    if (width < 100 || height < 80) return;

    // 高清屏幕适配。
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

    if (!ctx) return;

    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);

    ctx.clearRect(0, 0, width, height);

    const now = performance.now();

    trimSpeedHistory(now);

    const samples = pageState.speedHistory;

    const plot = {

        left: 58,

        right: width - 24,

        top: 18,

        bottom: height - 30

    };

    const plotWidth = plot.right - plot.left;
    const plotHeight = plot.bottom - plot.top;

    const values = samples.flatMap(
        sample => [sample.m1, sample.m2]
    ).filter(Number.isFinite);

    // 根据实际轮速自动调整纵轴。
    const limit = Math.max(

        100,

        Math.ceil(
            Math.max(0, ...values.map(Math.abs)) / 50
        ) * 50

    );

    const minimum = -limit;
    const maximum = limit;

    const x = time =>

        plot.left +
        (
            1 - (now - time) /
                SPEED_CHART_CONFIG.duration
        ) * plotWidth;

    const y = value =>

        plot.bottom -
        (value - minimum) /
        (maximum - minimum) * plotHeight;

    ctx.font = "11px monospace";

    ctx.lineWidth = 1;

    // -----------------------------------------
    // 纵轴及水平网格
    // -----------------------------------------

    for (let i = 0; i <= 4; i++) {

        const value =
            maximum -
            (maximum - minimum) * i / 4;

        const py = y(value);

        ctx.strokeStyle =
            value === 0 ? "#506071" : "#303b4b";

        ctx.beginPath();

        ctx.moveTo(plot.left, py);
        ctx.lineTo(plot.right, py);

        ctx.stroke();

        ctx.fillStyle = "#94a3b8";
        ctx.textAlign = "right";
        ctx.textBaseline = "middle";

        ctx.fillText(
            value.toFixed(0),
            plot.left - 8,
            py
        );

    }

    // -----------------------------------------
    // 横轴及时间网格
    // -----------------------------------------

    for (let i = 0; i <= 6; i++) {

        const px =
            plot.left + plotWidth * i / 6;

        ctx.strokeStyle = "#303b4b";

        ctx.beginPath();

        ctx.moveTo(px, plot.top);
        ctx.lineTo(px, plot.bottom);

        ctx.stroke();

        ctx.fillStyle = "#94a3b8";
        ctx.textAlign = "center";
        ctx.textBaseline = "top";

        ctx.fillText(
            `${-30 + i * 5}s`,
            px,
            plot.bottom + 9
        );

    }

    // -----------------------------------------
    // 绘制M1和M2实际速度
    // -----------------------------------------

    ctx.save();

    ctx.beginPath();

    ctx.rect(
        plot.left,
        plot.top,
        plotWidth,
        plotHeight
    );

    ctx.clip();

    for (const [key, color] of [

        ["m1", SPEED_CHART_CONFIG.m1Color],

        ["m2", SPEED_CHART_CONFIG.m2Color]

    ]) {

        ctx.strokeStyle = color;
        ctx.lineWidth = 1.8;

        ctx.beginPath();

        let previous = null;

        for (const sample of samples) {

            const value = sample[key];

            if (!Number.isFinite(value)) {

                previous = null;

                continue;

            }

            const px = x(sample.time);
            const py = y(value);

            if (
                previous === null ||
                sample.breakBefore ||
                sample.time - previous >
                    SPEED_CHART_CONFIG.maxGap
            ) {

                ctx.moveTo(px, py);

            } else {

                ctx.lineTo(px, py);

            }

            previous = sample.time;

        }

        ctx.stroke();

        // 单独绘制最新有效采样点。
        const last = samples[samples.length - 1];

        if (
            last &&
            Number.isFinite(last[key])
        ) {

            ctx.fillStyle = color;

            ctx.beginPath();

            ctx.arc(
                x(last.time),
                y(last[key]),
                2.5,
                0,
                Math.PI * 2
            );

            ctx.fill();

        }

    }

    ctx.restore();

    if (!values.length) {

        ctx.fillStyle = "#94a3b8";

        ctx.font = "13px sans-serif";

        ctx.textAlign = "center";
        ctx.textBaseline = "middle";

        ctx.fillText(
            "等待有效电机速度遥测",
            (plot.left + plot.right) / 2,
            (plot.top + plot.bottom) / 2
        );

    }

}


function handleTelemetry(event) {

    const payload = event?.payload ?? event;

    if (!payload?.motors) return;

    pageState.telemetry = payload;

    pageState.lastTelemetryAt = performance.now();

    recordMotorSpeed(payload);

    render();

}

/*
 * @description : 处理指令确认
 */
function handleAck(message) {

    const id = message.request_id;

    if (!pageState.pending.has(id)) return;

    clearTimeout(pageState.pending.get(id));

    pageState.pending.delete(id);

    if (pageState.dualPending === id) {

        pageState.dualPending = null;

    }

    const payload = message.payload ?? {};

    feedback(
        payload.success
            ? `MCU 已确认：${payload.command}`
            : payload.message ?? "执行失败",
        payload.success ? "success" : "error"
    );

}

/*
 * @description : 清除失效遥测
 */
function handleStatus(event) {

    if (event.status !== MCU_STATUS.CONNECTED) {

        pageState.telemetry = null;

        for (const timer of pageState.pending.values()) {
            clearTimeout(timer);
        }

        pageState.pending.clear();

        pageState.dualPending = null;

        feedback("MCU 未连接，电机状态无法确认", "warning");

    }

    render();

}


// =====================================================
// 6. 页面交互
// =====================================================

/*
 * @description : 同步 PWM 输入
 */
function handleInput(event) {

    const input = event.target;

    const id = input.dataset.slider || input.dataset.number;

    if (!id || !Number.isFinite(input.valueAsNumber)) return;

    const pwm = Math.max(
        0,
        Math.min(PWM_CONFIG.max, Math.round(input.valueAsNumber))
    );

    pageState.pwm[id] = pwm;

    query(`[data-slider="${id}"]`).value = pwm;

    query(`[data-number="${id}"]`).value = pwm;

    query(`#${id}-draft`).textContent = pwm;

}

/*
 * @description : 处理电机控制按钮
 */
function handleClick(event) {

    const button = event.target.closest("[data-action]");

    if (!button || button.disabled) return;

    const id = button.dataset.motor;

    switch (button.dataset.action) {

        case "enable":
            execute(() => sendMCUCommand("motor.enable"));
            break;

        case "disable":
            execute(disableDriver);
            break;

        case "stop-all":
            execute(stopAllMotors);
            break;

        case "stop":
            execute(() => stopMotor(id));
            break;

        case "refresh":
            execute(requestTelemetry);
            break;

        case "direction":
            pageState.direction[id] = button.dataset.direction;
            render();
            break;

        case "apply-both":

            if (
                !isReady() ||
                pageState.telemetry.driver_enabled !== true ||
                pageState.telemetry.driver_fault !== false ||
                pageState.pending.size > 0
            ) {

                return;

            }

            execute(() => sendMCUCommand(
                "motor.set_pwms",
                {
                    m1_pwm: pageState.direction.M1 === "forward"
                        ? pageState.pwm.M1
                        : -pageState.pwm.M1,

                    m2_pwm: pageState.direction.M2 === "forward"
                        ? pageState.pwm.M2
                        : -pageState.pwm.M2
                }
            ), true);

            break;

        case "apply":
            if (pageState.dualPending !== null) return;

            execute(() => sendMotorPWM(
                id,
                pageState.pwm[id],
                pageState.direction[id]
            ));
            break;

    }

}


// =====================================================
// 7. 页面初始化
// =====================================================

/*
 * @description : 初始化开环电机调试页面
 * @return      : true 表示初始化成功
 */
export function initializeMotorPage() {

    if (pageState.root) return true;

    const container = document.getElementById("page-container");

    if (!container) return false;

    const link = document.createElement("link");

    link.rel = "stylesheet";

    link.href = new URL(
        "../../css/pages/motor.css",
        import.meta.url
    ).href;

    document.head.appendChild(link);

    const wrapper = document.createElement("div");

    wrapper.innerHTML = createPage();

    pageState.root = wrapper.firstElementChild;

    container.appendChild(pageState.root);

    const navigation = document.querySelector('[data-route="motor"]');

    navigation?.removeAttribute("disabled");
    navigation?.removeAttribute("aria-disabled");

    pageState.root.addEventListener("click", handleClick);

    pageState.root.addEventListener("input", handleInput);

    // 清空历史数据，不发送任何电机指令。
    query("#motor-clear-speed-chart")
        .addEventListener("click", () => {

            pageState.speedHistory.length = 0;

            pageState.speedChartBreak = true;

            drawMotorSpeedChart();

        });

    // 离开页面时断开曲线，避免跨页面连接旧数据。
    const chartObserver = new MutationObserver(() => {

        pageState.speedChartBreak = true;

        drawMotorSpeedChart();

    });

    chartObserver.observe(pageState.root, {

        attributes: true,

        attributeFilter: ["hidden"]

    });

    document.addEventListener(
        "visibilitychange",
        () => {

            pageState.speedChartBreak = true;

            drawMotorSpeedChart();

        }
    );

    subscribeMCUEvent(MCU_EVENTS.TELEMETRY, handleTelemetry);

    subscribeMCUEvent(MCU_EVENTS.ACK, handleAck);

    subscribeMCUEvent(MCU_EVENTS.STATUS, handleStatus);

    subscribeMCUEvent(MCU_EVENTS.TRANSPORT_ERROR, error => {

        feedback(error.message ?? "通信异常", "error");

        render();

    });

    subscribe(render);

    setInterval(() => {

        if (!pageState.root.hidden) {

            render();

        }

        drawMotorSpeedChart();

    }, 250);

    render();

    return true;

}