/*
 * @description : Motor PID Lab 双轮增量式 PID 调试页面
 *                支持速度斜坡及死区前馈在线调节
 */

import {
    MCU_STATUS,
    MOTOR_LIST,
    PID_CONFIG,
    PWM_CONFIG,
    FEEDFORWARD_CONFIG,
    TELEMETRY_CONFIG,
    HARDWARE_CONFIG,
    COMMUNICATION_CONFIG
} from "../config.js";

import {
    getState,
    setPIDState,
    subscribe
} from "../core/store.js";

import {
    sendMessage,
    isSocketConnected
} from "../core/socket.js";

import {
    rpmToMmps,
    mmpsToRpm,
    getWheelSpeed,
    formatMetric
} from "../core/speed.js";

import {
    sendMCUCommand,
    stopMotor,
    stopAllMotors,
    subscribeMCUEvent,
    MCU_EVENTS
} from "../services/mcu-service.js";


// =====================================================
// 1. 页面配置
// =====================================================

const MOTOR_IDS = ["M1", "M2"];

const MAX_SPEED_MMPS = Math.floor(
    rpmToMmps(PID_CONFIG.maxTargetRPM)
);

const DEFAULT_SPEED_MMPS =
    PID_CONFIG.defaultTargetMMPS;

const MODE_LABELS = Object.freeze({

    stop: "停止",

    pwm: "开环 PWM",

    pid: "增量式 PID"

});

const CHART_COLORS = Object.freeze({

    target: "#f59e0b",

    actual: "#39c5bb",

    pwm: "#60a5fa",

    grid: "#303b4b",

    text: "#94a3b8"

});


// =====================================================
// 2. 页面运行状态
// =====================================================

const pageState = {

    root: null,

    telemetry: null,

    lastTelemetryAt: 0,

    samples: {

        M1: [],

        M2: []

    },

    gainsInitialized: {

        M1: false,

        M2: false

    },

    feedforward: {

        M1: null,

        M2: null,

        loaded: false,

        autoReadAttempted: false,

        requestId: null

    },

    pending: new Map()

};


// =====================================================
// 3. 页面组件
// =====================================================

/*
 * @description : 创建实时指标组件
 * @return      : HTML 字符串
 */
function metric(id, label, unit) {

    return `

        <div class="pid-metric">

            <span class="pid-metric-label">
                ${label}
            </span>

            <div class="pid-metric-content">

                <strong id="${id}">--</strong>

                <span>${unit}</span>

            </div>

        </div>

    `;

}


/*
 * @description : 创建 PID 参数输入组件
 * @return      : HTML 字符串
 */
function gainInput(id, name, value, maximum) {

    return `

        <label class="pid-input-field">

            <span>${name.toUpperCase()}</span>

            <input
                type="number"
                id="${id}-${name}"
                data-gain="${id}"
                min="0"
                max="${maximum}"
                step="0.0001"
                value="${value}">

        </label>

    `;

}


/*
 * @description : 创建死区前馈输入组件
 * @param id    : 电机编号
 * @param label : 电机名称
 * @return      : HTML 字符串
 */
function feedforwardInput(id, label) {

    return `

        <label class="pid-input-field">

            <span>${id} · ${label} / PWM</span>

            <input
                type="number"
                id="pid-feedforward-${id.toLowerCase()}"
                min="${FEEDFORWARD_CONFIG.min}"
                max="${FEEDFORWARD_CONFIG.max}"
                step="${FEEDFORWARD_CONFIG.step}"
                value="${FEEDFORWARD_CONFIG[id]}">

        </label>

    `;

}


/*
 * @description : 创建死区前馈参数控制台
 * @return      : HTML 字符串
 */
function createFeedforwardPanel() {

    return `

        <section class="pid-toolbar pid-feedforward-panel">

            <div class="pid-toolbar-header">

                <div>

                    <h3>死区前馈参数</h3>

                    <p>
                        Dead-Zone Feedforward
                    </p>

                </div>

                <span
                    id="pid-feedforward-status"
                    class="motor-status-badge">

                    等待 MCU 连接

                </span>

            </div>


            <div class="pid-feedforward-grid">

                ${feedforwardInput("M1", "右轮")}

                ${feedforwardInput("M2", "左轮")}

            </div>


            <div
                id="pid-feedforward-active"
                class="pid-active-gains">

                MCU 当前参数：--

            </div>


            <div class="pid-feedforward-info">

                <div class="pid-feedforward-info-item">

                    <span>目标速度变化率</span>

                    <strong>
                        ${PID_CONFIG.accelerationMMPS2}
                        mm/s²
                    </strong>

                </div>

                <div class="pid-feedforward-info-item">

                    <span>完整前馈投入速度</span>

                    <strong>
                        ${PID_CONFIG.feedforwardRampMMPS}
                        mm/s
                    </strong>

                </div>

                <div class="pid-feedforward-info-item">

                    <span>闭环 PWM 上限</span>

                    <strong>
                        ±${PID_CONFIG.outputLimit}
                    </strong>

                </div>

            </div>


            <div class="pid-card-actions">

                <button
                    class="motor-control-button is-primary"
                    data-action="apply-feedforward">

                    应用前馈参数

                </button>

                <button
                    class="motor-control-button"
                    data-action="load-feedforward">

                    读取 MCU 参数

                </button>

                <button
                    class="motor-control-button"
                    data-action="reset-feedforward">

                    恢复默认值

                </button>

            </div>


            <p class="pid-field-note">

                死区前馈仅作用于速度 PID 闭环，
                不影响开环 PWM 测试。
                前馈根据斜坡目标速度逐渐投入，
                PID 可以抵消前馈输出。

                修改前必须关闭驱动器，
                MCU 重启后恢复 config.h 中的默认参数。

            </p>

        </section>

    `;

}


/*
 * @description : 创建指定电机 PID 调试卡片
 * @param motor : 电机配置
 * @return      : HTML 字符串
 */
function createMotorCard(motor) {

    const id = motor.id;

    return `

        <article class="pid-motor-card">

            <header class="pid-card-header">

                <div>

                    <span class="pid-card-eyebrow">

                        ${motor.side.toUpperCase()} WHEEL

                    </span>

                    <h3>${id} · ${motor.label}</h3>

                </div>

                <span
                    id="${id}-mode"
                    class="pid-mode-badge">

                    --

                </span>

            </header>


            <section class="pid-metrics">

                ${metric(
                    `${id}-target-mmps`,
                    "斜坡目标速度",
                    "mm/s"
                )}

                ${metric(
                    `${id}-actual-mmps`,
                    "实际速度",
                    "mm/s"
                )}

                ${metric(
                    `${id}-error-mmps`,
                    "速度误差",
                    "mm/s"
                )}

                ${metric(
                    `${id}-pwm`,
                    "实际输出 PWM",
                    "/ 255"
                )}

                ${metric(
                    `${id}-target-rpm`,
                    "目标转速",
                    "RPM"
                )}

                ${metric(
                    `${id}-actual-rpm`,
                    "实际转速",
                    "RPM"
                )}

            </section>


            <section class="pid-control-section">

                <div class="pid-section-heading">

                    <h4>目标线速度</h4>

                    <span>Target Speed</span>

                </div>

                <div class="pid-target-row">

                    <label class="pid-input-field">

                        <span>最终目标速度 / mm/s</span>

                        <input
                            type="number"
                            id="${id}-target"
                            data-target="${id}"
                            min="${-MAX_SPEED_MMPS}"
                            max="${MAX_SPEED_MMPS}"
                            step="1"
                            value="${DEFAULT_SPEED_MMPS}">

                    </label>

                    <button
                        class="motor-control-button is-primary"
                        data-action="set-target"
                        data-motor="${id}">

                        应用目标速度

                    </button>

                </div>

                <p class="pid-field-note">

                    对应转速：

                    <strong id="${id}-rpm-preview">

                        ${formatMetric(
                            mmpsToRpm(DEFAULT_SPEED_MMPS)
                        )}

                    </strong>

                    RPM。MCU 通过速度斜坡逐渐达到目标。
                    反向调试前请先停止电机。

                </p>

            </section>


            <section class="pid-control-section">

                <div class="pid-section-heading">

                    <h4>增量式 PID 参数</h4>

                    <span>Controller Gains</span>

                </div>

                <div class="pid-gain-grid">

                    ${gainInput(
                        id,
                        "kp",
                        PID_CONFIG.defaultKp,
                        PID_CONFIG.maxKp
                    )}

                    ${gainInput(
                        id,
                        "ki",
                        PID_CONFIG.defaultKi,
                        PID_CONFIG.maxKi
                    )}

                    ${gainInput(
                        id,
                        "kd",
                        PID_CONFIG.defaultKd,
                        PID_CONFIG.maxKd
                    )}

                </div>

                <div
                    id="${id}-active-gains"
                    class="pid-active-gains">

                    MCU 当前参数：--

                </div>

                <div class="pid-card-actions">

                    <button
                        class="motor-control-button is-primary"
                        data-action="set-gains"
                        data-motor="${id}">

                        应用 PID 参数

                    </button>

                    <button
                        class="motor-control-button"
                        data-action="load-gains"
                        data-motor="${id}">

                        读取当前参数

                    </button>

                    <button
                        class="motor-control-button"
                        data-action="stop"
                        data-motor="${id}">

                        停止电机

                    </button>

                </div>

            </section>


            <section class="pid-chart-section">

                <div class="pid-section-heading">

                    <h4>线速度响应曲线</h4>

                    <span>mm/s</span>

                </div>

                <div class="pid-chart-legend">

                    <span class="pid-legend-target">

                        斜坡目标速度

                    </span>

                    <span class="pid-legend-actual">

                        实际速度

                    </span>

                </div>

                <canvas
                    id="${id}-speed-chart"
                    class="pid-chart">

                </canvas>

            </section>


            <section class="pid-chart-section">

                <div class="pid-section-heading">

                    <h4>PWM 输出曲线</h4>

                    <span>PWM</span>

                </div>

                <div class="pid-chart-legend">

                    <span class="pid-legend-pwm">

                        实际输出 PWM

                    </span>

                </div>

                <canvas
                    id="${id}-pwm-chart"
                    class="pid-chart pid-chart-small">

                </canvas>

            </section>

        </article>

    `;

}


/*
 * @description : 创建双轮 PID 调试页面
 * @return      : HTML 字符串
 */
function createPage() {

    return `

        <section
            id="page-pid"
            class="page-view pid-page"
            data-page="pid"
            hidden
            aria-hidden="true">

            <div class="page-header">

                <div class="page-header-info">

                    <span class="page-eyebrow">

                        CONTROL SYSTEM / INCREMENTAL PID

                    </span>

                    <h2 class="page-title">

                        双轮速度 PID 调试

                    </h2>

                    <p class="page-description">

                        基于编码器线速度反馈、
                        目标速度斜坡及死区前馈的增量式 PID 控制。

                    </p>

                </div>

            </div>


            <div class="page-body pid-page-body">

                <section class="pid-toolbar">

                    <div class="pid-toolbar-header">

                        <div>

                            <h3>速度控制管理</h3>

                            <p>

                                Dual Wheel Speed Controller

                            </p>

                        </div>

                        <div class="pid-status-group">

                            <span
                                id="pid-link"
                                class="motor-status-badge">

                                MCU 未连接

                            </span>

                            <span
                                id="pid-driver"
                                class="motor-status-badge">

                                状态未知

                            </span>

                        </div>

                    </div>


                    <div class="pid-toolbar-actions">

                        <button
                            class="motor-control-button is-primary"
                            data-action="enable">

                            使能驱动器

                        </button>

                        <button
                            class="motor-control-button is-primary"
                            data-action="start-both"
                            disabled>

                            双轮同步启动

                        </button>

                        <button
                            class="motor-control-button"
                            data-action="stop-all">

                            双轮停止

                        </button>

                        <button
                            class="motor-control-button is-danger"
                            data-action="disable">

                            紧急停止

                        </button>

                        <button
                            class="motor-control-button"
                            data-action="clear">

                            清空曲线

                        </button>

                    </div>


                    <div class="pid-system-metrics">

                        <span>

                            轮径

                            <strong>

                                ${HARDWARE_CONFIG.chassis.wheelDiameter} mm

                            </strong>

                        </span>

                        <span>

                            CPR

                            <strong>

                                ${HARDWARE_CONFIG.encoder.cpr}

                            </strong>

                        </span>

                        <span>

                            目标速度范围

                            <strong>

                                ±${MAX_SPEED_MMPS} mm/s

                            </strong>

                        </span>

                        <span>

                            MCU 控制周期

                            <strong id="pid-interval">

                                --

                            </strong>

                        </span>

                        <span>

                            RPC 延迟

                            <strong id="pid-latency">

                                --

                            </strong>

                        </span>

                    </div>

                </section>


                ${createFeedforwardPanel()}


                <section class="pid-wheel-grid">

                    ${MOTOR_LIST.map(createMotorCard).join("")}

                </section>


                <section class="pid-toolbar">

                    <div
                        id="pid-feedback"
                        class="motor-command-status"
                        data-level="info">

                        等待操作

                    </div>

                    <p class="pid-safety-note">

                        首次调试请将机器人架空。
                        反向运行或大幅调整参数前请先停止电机。
                        调整死区前馈前必须关闭驱动器。

                    </p>

                </section>

            </div>

        </section>

    `;

}



/*
 * @description : 构建左侧控制、右侧实时曲线的 PID 工作区
 * @param root  : PID 页面根元素
 * @return      : true 表示布局构建成功
 */
function buildPIDWorkspace(root) {

    const body = root.querySelector(".pid-page-body");

    if (!body) {
        return false;
    }

    // -----------------------------------------
    // 1. 获取四个现有曲线区块
    // -----------------------------------------

    const charts = [
        {
            id: "M1-speed-chart",
            title: "M1 · 右轮速度"
        },
        {
            id: "M2-speed-chart",
            title: "M2 · 左轮速度"
        },
        {
            id: "M1-pwm-chart",
            title: "M1 · 右轮 PWM"
        },
        {
            id: "M2-pwm-chart",
            title: "M2 · 左轮 PWM"
        }
    ].map(item => ({

        ...item,

        element: root
            .querySelector(`#${item.id}`)
            ?.closest(".pid-chart-section")

    }));

    // 确认四个区块全部存在后再修改 DOM
    if (charts.some(item => !item.element)) {

        console.error(
            "[PID] Chart section not found."
        );

        return false;

    }

    // -----------------------------------------
    // 2. 创建左侧控制区域
    // -----------------------------------------

    const controls = document.createElement("div");

    controls.className = "pid-controls-column";

    const originalChildren = Array.from(
        body.children
    );

    for (const child of originalChildren) {

        controls.appendChild(child);

    }

    // -----------------------------------------
    // 3. 创建右侧曲线区域
    // -----------------------------------------

    const sidebar = document.createElement("aside");

    sidebar.className = "pid-chart-sidebar";

    sidebar.innerHTML = `
        <div class="pid-workspace-chart-header">

            <div>
                <h3>双轮实时曲线</h3>

                <p>Dual Wheel Response</p>
            </div>

            <span class="pid-chart-follow-label">
                滚动跟随
            </span>

        </div>
    `;

    const grid = document.createElement("div");

    grid.className = "pid-workspace-chart-grid";

    // -----------------------------------------
    // 4. 移动原有曲线 DOM
    // -----------------------------------------

    for (const item of charts) {

        const section = item.element;

        const heading = section.querySelector("h4");

        if (heading) {

            heading.textContent = item.title;

        }

        section.classList.add(
            "pid-workspace-chart-card"
        );

        // 保留原始 Canvas ID
        // 不重新创建 Canvas，不影响原有绘图逻辑
        grid.appendChild(section);

    }

    sidebar.appendChild(grid);

    // -----------------------------------------
    // 5. 完成左右分栏
    // -----------------------------------------

    body.appendChild(controls);

    body.appendChild(sidebar);

    body.classList.add("pid-workspace");

    return true;

}


// =====================================================
// 4. 页面辅助函数
// =====================================================

/*
 * @description : 查询页面 DOM 元素
 * @return      : DOM 元素
 */
function query(selector) {

    return pageState.root.querySelector(selector);

}


/*
 * @description : 验证单轮原生速度遥测
 * @param data  : 单轮遥测对象
 * @return      : true 表示数据有效
 */
function validateMotorTelemetry(data) {

    if (
        !data ||
        !Object.hasOwn(MODE_LABELS, data.mode)
    ) {

        return false;

    }

    return [

        data.target_mmps,
        data.actual_mmps,
        data.error_mmps,

        data.target_rpm,
        data.actual_rpm,
        data.error_rpm,

        data.kp,
        data.ki,
        data.kd

    ].every(Number.isFinite) &&

        Number.isInteger(data.pwm) &&

        Math.abs(data.pwm) <= PWM_CONFIG.max;

}


/*
 * @description : 验证死区前馈参数
 * @param value : 前馈 PWM
 * @return      : true 表示有效
 */
function validateFeedforward(value) {

    return (

        Number.isInteger(value) &&

        value >= FEEDFORWARD_CONFIG.min &&

        value <= FEEDFORWARD_CONFIG.max

    );

}


/*
 * @description : 检查 MCU 通信及遥测有效性
 * @return      : true 表示控制就绪
 */
function isReady() {

    return (

        isSocketConnected() &&

        getState().connection.mcu.status ===
            MCU_STATUS.CONNECTED &&

        pageState.telemetry !== null &&

        performance.now() -
            pageState.lastTelemetryAt < 1000

    );

}


/*
 * @description : 检查当前 PID 页面是否可见
 * @return      : true 表示页面可见
 */
function isVisible() {

    return Boolean(pageState.root) &&

        !pageState.root.hidden &&

        document.visibilityState === "visible";

}


/*
 * @description : 更新控制台反馈
 */
function feedback(message, level = "info") {

    const element = query("#pid-feedback");

    element.textContent = message;

    element.dataset.level = level;

}


/*
 * @description : 读取并验证数值输入
 * @return      : 有效输入数值
 */
function readNumber(selector, min, max) {

    const value = query(selector).valueAsNumber;

    if (
        !Number.isFinite(value) ||
        value < min ||
        value > max
    ) {

        throw new RangeError(

            `输入值必须位于 ${min} 至 ${max} 之间`

        );

    }

    return value;

}


// =====================================================
// 5. 速度 PID 控制指令
// =====================================================

/*
 * @description : 设置指定电机目标线速度
 * @param id    : 电机编号
 * @return      : 请求 ID
 */

/*
 * @description : 检查双轮是否允许同步启动
 * @return : true 表示允许启动
 */
function canStartBoth() {

    const data = pageState.telemetry;

    return (
        isVisible() &&
        isReady() &&

        data?.driver_enabled === true &&
        data?.driver_fault === false &&

        data?.chassis?.waiting_for_stop === false &&

        data.control_mode !== "chassis" &&

        pageState.pending.size === 0 &&

        MOTOR_IDS.every(id => {

            const motor = data.motors[id];

            return (
                motor.mode === "stop" &&
                motor.pwm === 0 &&
                Number.isFinite(motor.actual_mmps) &&
                Math.abs(motor.actual_mmps) <= 15
            );

        })
    );

}


/*
 * @description : 使用现有目标速度输入同步启动双轮
 * @return : RPC 请求 ID
 */
function setBothTargets() {

    if (!canStartBoth()) {

        throw new Error(
            "请先使能驱动器并确认双轮完全停止。"
        );

    }

    const m1Target = readNumber(
        "#M1-target",
        -MAX_SPEED_MMPS,
        MAX_SPEED_MMPS
    );

    const m2Target = readNumber(
        "#M2-target",
        -MAX_SPEED_MMPS,
        MAX_SPEED_MMPS
    );

    if (
        Math.abs(m1Target) < 0.001 ||
        Math.abs(m2Target) < 0.001
    ) {

        throw new RangeError(
            "双轮目标速度均不能为零。"
        );

    }

    if (m1Target * m2Target < 0) {

        throw new RangeError(
            "落地双轮测试要求两个电机方向一致。"
        );

    }

    return sendMCUCommand(

        "pid.set_targets_mmps",

        {
            m1_target_mmps: m1Target,
            m2_target_mmps: m2Target
        }

    );

}


function setTargetSpeed(id) {

    const targetMmps = readNumber(

        `#${id}-target`,

        -MAX_SPEED_MMPS,

        MAX_SPEED_MMPS

    );

    if (targetMmps === 0) {

        return stopMotor(id);

    }

    return sendMCUCommand(

        "pid.set_target_mmps",

        {

            motor_id: id,

            target_mmps: targetMmps

        }

    );

}


/*
 * @description : 设置指定电机 PID 参数
 * @param id    : 电机编号
 * @return      : 请求 ID
 */
function setGains(id) {

    return sendMCUCommand(

        "pid.set_gains",

        {

            motor_id: id,

            kp: readNumber(

                `#${id}-kp`,

                0,

                PID_CONFIG.maxKp

            ),

            ki: readNumber(

                `#${id}-ki`,

                0,

                PID_CONFIG.maxKi

            ),

            kd: readNumber(

                `#${id}-kd`,

                0,

                PID_CONFIG.maxKd

            )

        }

    );

}


/*
 * @description : 读取 MCU 当前 PID 参数
 * @param id    : 电机编号
 */
function loadGains(id) {

    const data =
        pageState.telemetry?.motors?.[id];

    if (!validateMotorTelemetry(data)) {

        return;

    }

    for (const name of ["kp", "ki", "kd"]) {

        query(`#${id}-${name}`).value =
            data[name];

    }

    pageState.gainsInitialized[id] = true;

}


/*
 * @description : 关闭驱动器
 * @return      : 请求 ID
 */
function disableDriver() {

    const id =

        `pid-disable-${Date.now()}-${Math.random().toString(36).slice(2)}`;

    sendMessage({

        version:
            COMMUNICATION_CONFIG.socketio.protocolVersion,

        type: "command",

        command: "motor.disable",

        request_id: id,

        timestamp: Date.now(),

        payload: {}

    });

    return id;

}


// =====================================================
// 6. 死区前馈控制
// =====================================================

/*
 * @description : 读取 MCU 当前死区前馈参数
 * @return      : 请求 ID
 */
function loadFeedforward() {

    return sendMCUCommand(

        "pid.get_deadzone_feedforward",

        {}

    );

}


/*
 * @description : 应用双轮死区前馈参数
 * @return      : 请求 ID
 */
function applyFeedforward() {

    if (!isReady()) {

        throw new Error("MCU 尚未就绪。");

    }

    if (pageState.telemetry.driver_enabled !== false) {

        throw new Error(

            "请先关闭驱动器，再修改死区前馈。"

        );

    }

    const m1PWM = readNumber(

        "#pid-feedforward-m1",

        FEEDFORWARD_CONFIG.min,

        FEEDFORWARD_CONFIG.max

    );

    const m2PWM = readNumber(

        "#pid-feedforward-m2",

        FEEDFORWARD_CONFIG.min,

        FEEDFORWARD_CONFIG.max

    );

    if (

        !validateFeedforward(m1PWM) ||

        !validateFeedforward(m2PWM)

    ) {

        throw new RangeError(

            `死区前馈必须为 ${FEEDFORWARD_CONFIG.min}～${FEEDFORWARD_CONFIG.max} 的整数 PWM。`

        );

    }

    return sendMCUCommand(

        "pid.set_deadzone_feedforward",

        {

            m1_pwm: m1PWM,

            m2_pwm: m2PWM

        }

    );

}


/*
 * @description : 恢复默认前馈输入值
 */
function resetFeedforward() {

    query("#pid-feedforward-m1").value =
        FEEDFORWARD_CONFIG.M1;

    query("#pid-feedforward-m2").value =
        FEEDFORWARD_CONFIG.M2;

    feedback(

        "已恢复默认输入值，请点击应用前馈参数。",

        "info"

    );

}


/*
 * @description : 同步 MCU 确认的前馈参数
 * @param result : MCU 返回的参数
 * @return      : true 表示同步成功
 */
function synchronizeFeedforward(result) {

    if (

        !validateFeedforward(result?.m1_pwm) ||

        !validateFeedforward(result?.m2_pwm)

    ) {

        pageState.feedforward.loaded = false;

        return false;

    }

    pageState.feedforward.M1 = result.m1_pwm;

    pageState.feedforward.M2 = result.m2_pwm;

    pageState.feedforward.loaded = true;

    query("#pid-feedforward-m1").value =
        result.m1_pwm;

    query("#pid-feedforward-m2").value =
        result.m2_pwm;

    return true;

}


// =====================================================
// 7. 控制指令确认
// =====================================================

/*
 * @description : 执行控制指令并等待 ACK
 * @param action : 控制函数
 * @param feedforwardCommand : 是否为前馈指令
 */
function execute(
    action,
    feedforwardCommand = false,
    dualStartCommand = false
) {

    if (

        feedforwardCommand &&

        pageState.feedforward.requestId !== null

    ) {

        return;

    }

    try {

        const id = action();

        if (feedforwardCommand) {

            pageState.feedforward.requestId = id;

        }

        const timer = setTimeout(() => {

            pageState.pending.delete(id);

            if (dualStartCommand) {

                try {

                    disableDriver();

                } catch (error) {

                    console.error(
                        "Dual-wheel safety stop failed:",
                        error
                    );

                }

                feedback(
                    "双轮启动确认超时，已尝试关闭驱动器，请检查实际状态。",
                    "error"
                );

                render();

                return;

            }

            if (

                pageState.feedforward.requestId === id

            ) {

                pageState.feedforward.requestId = null;

                pageState.feedforward.loaded = false;

            }

            feedback(

                "指令确认超时，MCU 执行结果未确认。",

                "error"

            );

            render();

        }, dualStartCommand
            ? 1500
            : PID_CONFIG.commandTimeout
        );

        pageState.pending.set(id, timer);

        feedback(

            "等待 MCU 确认",

            "pending"

        );

    } catch (error) {

        if (feedforwardCommand) {

            pageState.feedforward.requestId = null;

        }

        feedback(

            error.message,

            "error"

        );

    }

}


/*
 * @description : 处理控制指令 ACK
 */
function handleAck(message) {

    const id = message.request_id;

    if (!pageState.pending.has(id)) {

        return;

    }

    clearTimeout(

        pageState.pending.get(id)

    );

    pageState.pending.delete(id);

    const payload = message.payload ?? {};

    const isFeedforwardCommand =

        pageState.feedforward.requestId === id;

    if (isFeedforwardCommand) {

        pageState.feedforward.requestId = null;

    }

    if (payload.success !== true) {

        if (isFeedforwardCommand) {

            pageState.feedforward.loaded = false;

        }

        feedback(

            payload.message ?? "控制指令执行失败",

            "error"

        );

        render();

        return;

    }

    if (isFeedforwardCommand) {

        if (

            !synchronizeFeedforward(

                payload.result

            )

        ) {

            feedback(

                "MCU 返回的前馈参数无效。",

                "error"

            );

            render();

            return;

        }

    }

    const labels = {

        "motor.enable": "驱动器使能成功",

        "motor.disable": "驱动器已关闭",

        "motor.stop": "电机已停止",

        "motor.stop_all": "双轮已停止",

        "pid.set_target_mmps": "目标速度设置成功",

        "pid.set_targets_mmps": "双轮同步启动指令已确认",

        "pid.set_gains": "PID 参数设置成功",

        "pid.get_deadzone_feedforward":
            "已读取 MCU 死区前馈参数",

        "pid.set_deadzone_feedforward":
            "死区前馈参数应用成功"

    };

    feedback(

        labels[payload.command] ??

        `MCU 已确认：${payload.command}`,

        "success"

    );

    render();

}


// =====================================================
// 8. 实时遥测数据
// =====================================================

/*
 * @description : 记录速度及 PWM 曲线数据
 * @param id    : 电机编号
 * @param data  : 单轮遥测
 * @param now   : 采样接收时间
 */
function recordSample(id, data, now) {

    const speed = getWheelSpeed(data);

    const samples = pageState.samples[id];

    samples.push({

        time: now,

        target: speed.targetMMPS,

        actual: speed.actualMMPS,

        pwm: data.pwm

    });

    while (

        samples.length >
            TELEMETRY_CONFIG.maxDataPoints ||

        samples[0]?.time <
            now - PID_CONFIG.chartWindow

    ) {

        samples.shift();

    }

}


/*
 * @description : 处理 MCU 原生速度遥测
 */
function handleTelemetry(event) {

    const payload = event?.payload ?? event;

    if (

        !payload?.motors ||

        payload.speed_unit !== "mm/s" ||

        typeof payload.driver_enabled !== "boolean" ||

        typeof payload.driver_fault !== "boolean" ||

        !MOTOR_IDS.every(

            id => validateMotorTelemetry(

                payload.motors[id]

            )

        )

    ) {

        pageState.telemetry = null;

        feedback(

            "速度遥测格式异常，请检查 MCU RPC V9。",

            "error"

        );

        render();

        return;

    }

    const now = performance.now();

    pageState.telemetry = payload;

    pageState.lastTelemetryAt = now;

    for (const id of MOTOR_IDS) {

        const data = payload.motors[id];

        const speed = getWheelSpeed(data);

        try {

            setPIDState(id, {

                enabled:

                    data.mode === "pid" &&

                    payload.driver_enabled === true &&

                    !payload.driver_fault,

                mode: data.mode,

                targetRPM: speed.targetRPM,

                actualRPM: speed.actualRPM,

                errorRPM: speed.errorRPM,

                outputPWM: data.pwm,

                kp: data.kp,

                ki: data.ki,

                kd: data.kd

            });

        } catch (error) {

            console.warn(

                "[PID Page] Invalid Store state:",

                error

            );

        }

        if (!pageState.gainsInitialized[id]) {

            loadGains(id);

        }

        if (isVisible()) {

            recordSample(id, data, now);

        }

    }

    render();

}


/*
 * @description : 处理 MCU 通信状态变化
 */
function handleStatus(event) {

    if (event.status !== MCU_STATUS.CONNECTED) {

        pageState.telemetry = null;

        pageState.lastTelemetryAt = 0;

        pageState.feedforward.loaded = false;

        pageState.feedforward.M1 = null;

        pageState.feedforward.M2 = null;

        pageState.feedforward.requestId = null;

        pageState.feedforward.autoReadAttempted = false;

        for (const id of MOTOR_IDS) {

            pageState.gainsInitialized[id] = false;

        }

        for (const timer of pageState.pending.values()) {

            clearTimeout(timer);

        }

        pageState.pending.clear();

        feedback(

            "MCU 未连接，运动状态无法确认。",

            "warning"

        );

    }

    render();

}


// =====================================================
// 9. Canvas 实时曲线
// =====================================================

/*
 * @description : 绘制指定电机速度或 PWM 曲线
 * @param id    : 电机编号
 * @param type  : speed 或 pwm
 */
function drawChart(id, type) {

    const canvas = query(`#${id}-${type}-chart`);

    const width = canvas.clientWidth;

    const height = canvas.clientHeight;

    if (width < 80 || height < 60) {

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

    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);

    ctx.clearRect(0, 0, width, height);

    const now = performance.now();

    const duration = PID_CONFIG.chartWindow;

    const samples = pageState.samples[id].filter(

        sample => sample.time >= now - duration

    );

    const plot = {

        left: 48,

        right: width - 18,

        top: 12,

        bottom: height - 27

    };

    const plotWidth =
        plot.right - plot.left;

    const plotHeight =
        plot.bottom - plot.top;

    if (plotWidth <= 0 || plotHeight <= 0) {

        return;

    }

    // 根据当前速度调整纵轴范围
    let limit = PWM_CONFIG.max;

    if (type === "speed") {

        const maximum = Math.max(

            DEFAULT_SPEED_MMPS,

            ...samples.flatMap(sample => [

                Math.abs(sample.target),

                Math.abs(sample.actual)

            ])

        );

        limit = Math.ceil(maximum / 50) * 50;

    }

    const x = timestamp =>

        plot.left +

        (timestamp - now + duration) /

        duration * plotWidth;

    const y = value =>

        plot.bottom -

        (value + limit) /

        (2 * limit) * plotHeight;


    // -----------------------------------------
    // 9.1 绘制纵轴网格
    // -----------------------------------------

    ctx.font = "11px monospace";

    ctx.lineWidth = 1;

    for (let i = 0; i <= 4; i++) {

        const value =
            limit - i * limit / 2;

        const py = y(value);

        ctx.strokeStyle = CHART_COLORS.grid;

        ctx.beginPath();

        ctx.moveTo(plot.left, py);

        ctx.lineTo(plot.right, py);

        ctx.stroke();

        ctx.fillStyle = CHART_COLORS.text;

        ctx.textAlign = "right";

        ctx.textBaseline = "middle";

        ctx.fillText(

            value.toFixed(0),

            plot.left - 6,

            py

        );

    }


    // -----------------------------------------
    // 9.2 绘制时间轴网格
    // -----------------------------------------

    for (let i = 0; i <= 6; i++) {

        const px =
            plot.left + plotWidth * i / 6;

        const seconds =
            -(duration / 1000) * (1 - i / 6);

        ctx.strokeStyle = CHART_COLORS.grid;

        ctx.beginPath();

        ctx.moveTo(px, plot.top);

        ctx.lineTo(px, plot.bottom);

        ctx.stroke();

        ctx.fillStyle = CHART_COLORS.text;

        ctx.textAlign = "center";

        ctx.textBaseline = "top";

        ctx.fillText(

            `${seconds.toFixed(0)}s`,

            px,

            plot.bottom + 8

        );

    }


    // -----------------------------------------
    // 9.3 限制曲线绘制区域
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

    const series = type === "speed"

        ? ["target", "actual"]

        : ["pwm"];


    // -----------------------------------------
    // 9.4 绘制闭环 PWM 上限
    // -----------------------------------------

    if (type === "pwm") {

        ctx.save();

        ctx.strokeStyle = "#f59e0b";

        ctx.lineWidth = 1;

        ctx.setLineDash([5, 5]);

        for (const value of [

            PID_CONFIG.outputLimit,

            -PID_CONFIG.outputLimit

        ]) {

            ctx.beginPath();

            ctx.moveTo(plot.left, y(value));

            ctx.lineTo(plot.right, y(value));

            ctx.stroke();

        }

        ctx.restore();

    }


    // -----------------------------------------
    // 9.5 绘制实时曲线
    // -----------------------------------------

    for (const key of series) {

        ctx.strokeStyle = CHART_COLORS[key];

        ctx.lineWidth = 1.8;

        ctx.beginPath();

        let previous = null;

        for (const sample of samples) {

            if (!Number.isFinite(sample[key])) {

                previous = null;

                continue;

            }

            const px = x(sample.time);

            const py = y(sample[key]);

            if (

                previous === null ||

                sample.time - previous > 500

            ) {

                ctx.moveTo(px, py);

            } else {

                ctx.lineTo(px, py);

            }

            previous = sample.time;

        }

        ctx.stroke();

    }

    ctx.restore();

}


/*
 * @description : 刷新双轮实时曲线
 */
function renderCharts() {

    if (!isVisible()) {

        return;

    }

    for (const id of MOTOR_IDS) {

        drawChart(id, "speed");

        drawChart(id, "pwm");

    }

}


// =====================================================
// 10. 页面状态渲染
// =====================================================

/*
 * @description : 更新指定电机实时速度指标
 */
function renderMotor(id, ready) {

    const data = ready

        ? pageState.telemetry.motors[id]

        : {};

    const speed = getWheelSpeed(data);

    const values = {

        [`${id}-target-mmps`]:
            speed.targetMMPS,

        [`${id}-actual-mmps`]:
            speed.actualMMPS,

        [`${id}-error-mmps`]:
            speed.errorMMPS,

        [`${id}-target-rpm`]:
            speed.targetRPM,

        [`${id}-actual-rpm`]:
            speed.actualRPM

    };

    for (const [elementId, value] of Object.entries(values)) {

        query(`#${elementId}`).textContent =

            formatMetric(value);

    }

    query(`#${id}-pwm`).textContent =

        formatMetric(data.pwm, 0);

    const mode = query(`#${id}-mode`);

    mode.textContent =

        MODE_LABELS[data.mode] ?? "--";

    mode.dataset.mode =

        data.mode ?? "unknown";

    query(`#${id}-active-gains`).textContent =

        `MCU 当前参数：` +

        `Kp=${formatMetric(data.kp, 4)} / ` +

        `Ki=${formatMetric(data.ki, 4)} / ` +

        `Kd=${formatMetric(data.kd, 4)}`;

}


/*
 * @description : 更新死区前馈参数区块状态
 * @param ready : MCU 是否就绪
 * @param enabled : 驱动器是否使能
 * @param fault : 驱动器是否故障
 */
function renderFeedforward(
    ready,
    enabled,
    fault
) {

    const state = pageState.feedforward;

    const pending = state.requestId !== null;

    const status = query("#pid-feedforward-status");

    const editable =

        ready &&

        !enabled &&

        !fault &&

        state.loaded &&

        !pending;

    if (!ready) {

        status.textContent = "等待 MCU 连接";

        status.className =
            "motor-status-badge is-offline";

    } else if (fault) {

        status.textContent = "驱动器故障";

        status.className =
            "motor-status-badge is-fault";

    } else if (pending) {

        status.textContent = "等待 MCU 确认";

        status.className =
            "motor-status-badge is-idle";

    } else if (enabled) {

        status.textContent = "运行中 · 参数锁定";

        status.className =
            "motor-status-badge is-idle";

    } else if (!state.loaded) {

        status.textContent = "尚未读取 MCU 参数";

        status.className =
            "motor-status-badge is-idle";

    } else {

        status.textContent = "允许修改";

        status.className =
            "motor-status-badge is-online";

    }

    query("#pid-feedforward-m1").disabled =
        !editable;

    query("#pid-feedforward-m2").disabled =
        !editable;

    query('[data-action="apply-feedforward"]').disabled =
        !editable;

    query('[data-action="reset-feedforward"]').disabled =
        !editable;

    query('[data-action="load-feedforward"]').disabled =

        !ready ||

        pending;

    query("#pid-feedforward-active").textContent =

        ready && state.loaded

        ? `MCU 当前参数：M1=${state.M1} PWM / M2=${state.M2} PWM`

        : "MCU 当前参数：未确认";

}


/*
 * @description : 刷新 PID 页面状态
 */
function render() {

    if (!pageState.root) {

        return;

    }

    const ready = isReady();

    const enabled =

        ready &&

        pageState.telemetry.driver_enabled === true;

    const fault =

        ready &&

        pageState.telemetry.driver_fault === true;

    // 首次进入页面时自动读取 MCU 前馈参数
    if (

        ready &&

        isVisible() &&

        !pageState.feedforward.loaded &&

        !pageState.feedforward.autoReadAttempted &&

        pageState.feedforward.requestId === null

    ) {

        pageState.feedforward.autoReadAttempted = true;

        execute(

            loadFeedforward,

            true

        );

    }

    const link = query("#pid-link");

    link.textContent =

        ready ? "MCU 已连接" : "等待遥测";

    link.className =

        `motor-status-badge ${

            ready ? "is-online" : "is-offline"

        }`;

    const driver = query("#pid-driver");

    driver.textContent =

        !ready ? "状态未知" :

        fault ? "驱动器故障" :

        enabled ? "驱动器已使能" :

        "驱动器休眠";

    driver.className =

        `motor-status-badge ${

            fault ? "is-fault" :

            enabled ? "is-online" :

            "is-idle"

        }`;

    query("#pid-interval").textContent =

        `${formatMetric(

            ready

                ? pageState.telemetry.pid_sample_interval_ms

                : null

        )} ms`;

    query("#pid-latency").textContent =

        `${formatMetric(

            ready

                ? pageState.telemetry.pid_rpc_latency_ms

                : null

        )} ms`;

    query('[data-action="enable"]').disabled =

        !ready ||

        enabled ||

        fault ||

        pageState.feedforward.requestId !== null;

    query('[data-action="start-both"]').disabled =
        !canStartBoth();

    pageState.root.querySelectorAll(

        '[data-action="set-target"]'

    ).forEach(button => {

        button.disabled =
            !enabled ||
            fault ||
            pageState.pending.size > 0;

    });

    pageState.root.querySelectorAll(

        '[data-action="set-gains"],' +

        '[data-action="load-gains"]'

    ).forEach(button => {

        button.disabled = !ready || fault;

    });

    pageState.root.querySelectorAll(

        '[data-action="stop"],' +

        '[data-action="stop-all"],' +

        '[data-action="disable"]'

    ).forEach(button => {

        button.disabled = !isSocketConnected();

    });

    renderFeedforward(

        ready,

        enabled,

        fault

    );

    for (const id of MOTOR_IDS) {

        renderMotor(id, ready);

    }

    renderCharts();

}


// =====================================================
// 11. 页面交互事件
// =====================================================

/*
 * @description : 处理 PID 调试按钮操作
 */
function handleClick(event) {

    const button = event.target.closest(

        "[data-action]"

    );

    if (!button || button.disabled) {

        return;

    }

    const id = button.dataset.motor;

    switch (button.dataset.action) {

        case "enable":

            execute(

                () => sendMCUCommand("motor.enable")

            );

            break;

        case "disable":

            execute(disableDriver);

            break;

        case "start-both":

            execute(
                setBothTargets,
                false,
                true
            );

            render();

            break;

        case "stop-all":

            execute(stopAllMotors);

            break;

        case "stop":

            execute(

                () => stopMotor(id)

            );

            break;

        case "set-target":

            execute(

                () => setTargetSpeed(id)

            );

            break;

        case "set-gains":

            execute(

                () => setGains(id)

            );

            break;

        case "load-gains":

            loadGains(id);

            break;

        case "load-feedforward":

            execute(

                loadFeedforward,

                true

            );

            break;

        case "apply-feedforward":

            execute(

                applyFeedforward,

                true

            );

            break;

        case "reset-feedforward":

            resetFeedforward();

            break;

        case "clear":

            for (const motorId of MOTOR_IDS) {

                pageState.samples[motorId] = [];

            }

            renderCharts();

            break;

    }

    render();

}


/*
 * @description : 处理目标速度及 PID 参数输入
 */
function handleInput(event) {

    const input = event.target;

    const targetId = input.dataset.target;

    const gainId = input.dataset.gain;

    if (targetId) {

        query(`#${targetId}-rpm-preview`).textContent =

            formatMetric(

                mmpsToRpm(input.valueAsNumber)

            );

    }

    if (gainId) {

        pageState.gainsInitialized[gainId] = true;

    }

}


// =====================================================
// 12. 页面初始化
// =====================================================

/*
 * @description : 初始化 PID 调试页面
 * @return      : true 表示初始化成功
 */
export function initializePIDPage() {

    if (pageState.root) {

        return true;

    }

    const container =

        document.getElementById("page-container");

    if (!container) {

        return false;

    }

    // 加载页面样式
    const link = document.createElement("link");

    link.rel = "stylesheet";

    link.href = new URL(

        "../../css/pages/pid.css",

        import.meta.url

    ).href;

    document.head.appendChild(link);

    // 创建页面 DOM
    const wrapper = document.createElement("div");

    wrapper.innerHTML = createPage();

    pageState.root = wrapper.firstElementChild;

    buildPIDWorkspace(pageState.root);

    container.appendChild(pageState.root);

    // 启用 PID 页面导航
    const navigation = document.querySelector(

        '[data-route="pid"]'

    );

    navigation?.removeAttribute("disabled");

    navigation?.removeAttribute("aria-disabled");

    // 注册交互事件
    pageState.root.addEventListener(

        "click",

        handleClick

    );

    pageState.root.addEventListener(

        "input",

        handleInput

    );

    // 订阅 MCU 实时事件
    subscribeMCUEvent(

        MCU_EVENTS.TELEMETRY,

        handleTelemetry

    );

    subscribeMCUEvent(

        MCU_EVENTS.ACK,

        handleAck

    );

    subscribeMCUEvent(

        MCU_EVENTS.STATUS,

        handleStatus

    );

    subscribeMCUEvent(

        MCU_EVENTS.TRANSPORT_ERROR,

        error => {

            feedback(

                error.message ?? "通信异常",

                "error"

            );

            render();

        }

    );

    // 页面切换时重新渲染
    subscribe((state, previousState) => {

        if (

            state.app.currentPage !==

            previousState.app.currentPage

        ) {

            requestAnimationFrame(render);

        }

    });

    window.addEventListener(

        "resize",

        renderCharts

    );

    // 定期检查遥测有效性
    setInterval(() => {

        if (isVisible()) {

            render();

        }

    }, 250);

    render();

    return true;

}