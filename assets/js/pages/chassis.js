/*
 * @description : Motor PID Lab 差速底盘遥控页面
 *                虚拟摇杆、键盘控制及底盘实时遥测
 */

import {
    MCU_STATUS,
    ROUTE_CONFIG,
    CHASSIS_CONFIG,
    HARDWARE_CONFIG,
    COMMUNICATION_CONFIG
} from "../config.js";

import {
    createHeadingPage,
    createHeadingCharts,
    resetHeadingHistory,
    recordHeadingSample,
    renderHeadingCharts
} from "./heading.js";

import {
    getState,
    subscribe
} from "../core/store.js";

import {
    sendMessage,
    isSocketConnected
} from "../core/socket.js";

import {
    sendMCUCommand,
    subscribeMCUEvent,
    MCU_EVENTS
} from "../services/mcu-service.js";

import {
    mountROS2Panel,
    ros2BlocksManual
} from "./ros2-motion.js";



// =====================================================
// 1. 页面配置
// =====================================================

const MODE_LABELS = Object.freeze({

    none: "空闲",
    individual: "单轮控制",
    chassis: "底盘控制"

});

const KEY_MAP = Object.freeze({

    w: "forward",
    arrowup: "forward",

    s: "backward",
    arrowdown: "backward",

    a: "left",
    arrowleft: "left",

    d: "right",
    arrowright: "right"

});


// =====================================================
// 2. 页面运行状态
// =====================================================

const pageState = {

    root: null,

    chassisPage: null,

    headingPage: null,

    layoutRoute: ROUTE_CONFIG.CHASSIS,

    linearByRoute: {

        [ROUTE_CONFIG.DASHBOARD]:
            CHASSIS_CONFIG.linear.default,
        [ROUTE_CONFIG.CHASSIS]:
            CHASSIS_CONFIG.linear.default,

        [ROUTE_CONFIG.HEADING]: 150
    },

    telemetry: null,
    lastTelemetryAt: 0,

    // 本页面是否取得运动控制权
    armed: false,

    enableAckAt: 0,
    driverConfirmed: false,

    // 摇杆输入
    pointerId: null,
    joystickX: 0,
    joystickY: 0,

    // 键盘输入
    keys: new Set(),

    // 遥控速度配置
    linearSpeed: CHASSIS_CONFIG.linear.default,
    angularSpeed: CHASSIS_CONFIG.angular.default,

    // 请求跟踪
    enableRequest: null,
    headingGainRequest: null,

    // 航向闭环实验状态
    headingTest: null,
    motionRequest: null,
    stopRequest: null,
    disableRequest: null,

    hadMotion: false,
    stopping: false,
    stopAgain: false,

    lastSentAt: -Infinity,

    sequence: 0

};


// =====================================================
// 3. 页面组件
// =====================================================

/*
 * @description : 创建底盘实时指标
 * @param id    : 元素 ID
 * @param label : 指标名称
 * @param unit  : 指标单位
 * @return      : HTML 字符串
 */
function metric(id, label, unit) {

    return `

        <div class="chassis-metric">

            <span>${label}</span>

            <div>

                <strong id="${id}">--</strong>

                <small>${unit}</small>

            </div>

        </div>

    `;

}


/*
 * @description : 创建车轮实时状态卡片
 * @param id    : 电机编号
 * @param name  : 电机名称
 * @return      : HTML 字符串
 */
function wheelCard(id, name) {

    return `

        <article class="chassis-wheel-card">

            <div class="chassis-section-heading">

                <h3>${id} · ${name}</h3>

                <span id="chassis-${id}-mode">--</span>

            </div>

            <div class="chassis-wheel-metrics">

                ${metric(
                    `chassis-${id}-target`,
                    "最终目标速度",
                    "mm/s"
                )}

                ${metric(
                    `chassis-${id}-ramped`,
                    "斜坡目标速度",
                    "mm/s"
                )}

                ${metric(
                    `chassis-${id}-actual`,
                    "实际速度",
                    "mm/s"
                )}

                ${metric(
                    `chassis-${id}-pwm`,
                    "输出 PWM",
                    "/ 255"
                )}

            </div>

        </article>

    `;

}


/*
 * @description : 创建底盘遥控页面
 * @return      : HTML 字符串
 */
function createPage() {

    return `

        <section
            id="page-chassis"
            class="page-view chassis-page"
            data-page="chassis"
            hidden
            aria-hidden="true">

            <div class="page-header">

                <div class="page-header-info">

                    <span class="page-eyebrow">
                        CHASSIS / MOTION CONTROL
                    </span>

                    <h2 class="page-title">
                        差速底盘遥控
                    </h2>

                    <p class="page-description">
                        双轮差速运动学、虚拟摇杆及车体速度反馈
                    </p>

                </div>

            </div>

            <div class="page-body chassis-page-body">

                <!-- 运动控制管理 -->

                <section class="chassis-panel">

                    <div class="chassis-panel-header">

                        <div>

                            <h3>底盘控制管理</h3>

                            <p>Motion Control Management</p>

                        </div>

                        <div class="chassis-status-group">

                            <span
                                id="chassis-link"
                                class="motor-status-badge">
                                等待连接
                            </span>

                            <span
                                id="chassis-driver"
                                class="motor-status-badge">
                                状态未知
                            </span>

                            <span
                                id="chassis-control-mode"
                                class="motor-status-badge">
                                --
                            </span>

                        </div>

                    </div>

                    <div class="chassis-actions">

                        <button
                            type="button"
                            class="motor-control-button is-primary"
                            data-chassis-action="enable">
                            使能底盘
                        </button>

                        <button
                            type="button"
                            class="motor-control-button"
                            data-chassis-action="stop">
                            停止运动
                        </button>

                        <button
                            type="button"
                            class="motor-control-button is-danger"
                            data-chassis-action="disable">
                            紧急停止
                        </button>

                    </div>

                    <div
                        id="chassis-feedback"
                        class="motor-command-status"
                        data-level="info">
                        等待 MCU 就绪
                    </div>

                </section>


                <!-- 车体速度遥测 -->

                <section class="chassis-panel">

                    <div class="chassis-section-heading">

                        <h3>车体速度</h3>

                        <span>Chassis Velocity</span>

                    </div>

                    <div class="chassis-metric-grid">

                        ${metric(
                            "chassis-target-linear",
                            "目标线速度",
                            "mm/s"
                        )}

                        ${metric(
                            "chassis-actual-linear",
                            "实际线速度",
                            "mm/s"
                        )}

                        ${metric(
                            "chassis-target-angular",
                            "目标角速度",
                            "rad/s"
                        )}

                        ${metric(
                            "chassis-actual-angular",
                            "实际角速度",
                            "rad/s"
                        )}

                    </div>

                    <div class="chassis-system-info">

                        <span>
                            底盘 RPC 延迟：
                            <strong id="chassis-rpc-latency">--</strong>
                            ms
                        </span>

                        <span>
                            速度限幅：
                            <strong id="chassis-limited">--</strong>
                        </span>

                        <span>
                            换向状态：
                            <strong id="chassis-waiting">--</strong>
                        </span>

                    </div>

                </section>




                <!-- 航向闭环实验 -->

                <section
                    class="chassis-panel"
                    data-heading-only
                    hidden>

                    <div class="chassis-section-heading">

                        <h3>航向闭环实验</h3>

                        <span id="heading-test-status">
                            等待启动
                        </span>

                    </div>

                    <div class="chassis-metric-grid">

                        <label>

                            目标线速度（mm/s）

                            <input
                                type="number"
                                id="heading-test-speed"
                                min="100"
                                max="200"
                                step="10"
                                value="150">

                        </label>

                        <label>

                            测试时长（s）

                            <input
                                type="number"
                                id="heading-test-duration"
                                min="1"
                                max="10"
                                step="1"
                                value="5">

                        </label>

                        ${metric(
                            "heading-test-remaining",
                            "剩余时间",
                            "s"
                        )}

                    </div>

                    <div
                        class="chassis-actions"
                        style="margin-top: 16px">

                        <button
                            type="button"
                            class="motor-control-button is-primary"
                            data-chassis-action="heading-start">

                            启动闭环

                        </button>

                        <button
                            type="button"
                            class="motor-control-button"
                            data-chassis-action="heading-stop">

                            停止测试

                        </button>

                        <button
                            type="button"
                            class="motor-control-button is-danger"
                            data-chassis-action="heading-disable">

                            关闭驱动器 / 急停

                        </button>

                    </div>

                    <p class="chassis-safety-note">

                        请先完成 IMU 校准、设置 PID 参数，
                        然后使能底盘并启动闭环。
                        启动时自动捕获当前航向。
                        测试结束后自动停止双轮。
                        SPACE 键可执行紧急停止。

                    </p>

                </section>


                <!-- IMU 航向反馈 -->

                <section class="chassis-panel">

                    <div class="chassis-section-heading">

                        <h3>IMU 航向反馈</h3>

                        <span id="chassis-imu-status">
                            等待 IMU 数据
                        </span>

                    </div>

                    <div class="chassis-metric-grid">

                        ${metric(
                            "chassis-imu-yaw",
                            "相对航向角",
                            "°"
                        )}

                        ${metric(
                            "chassis-imu-rate",
                            "IMU 实际角速度",
                            "rad/s"
                        )}

                        ${metric(
                            "chassis-imu-bias",
                            "Z 轴零偏",
                            "rad/s"
                        )}

                        ${metric(
                            "chassis-imu-interval",
                            "IMU 积分周期",
                            "ms"
                        )}

                    </div>

                    <div class="chassis-system-info">

                        <span>
                            WHO_AM_I：
                            <strong id="chassis-imu-id">
                                --
                            </strong>
                        </span>

                        <span>
                            校准进度：
                            <strong id="chassis-imu-calibration">
                                --
                            </strong>
                        </span>

                        <span>
                            采样次数：
                            <strong id="chassis-imu-samples">
                                --
                            </strong>
                        </span>

                        <span>
                            I²C 错误：
                            <strong id="chassis-imu-errors">
                                --
                            </strong>
                        </span>

                        <span>
                            最大读取耗时：
                            <strong id="chassis-imu-read-time">
                                --
                            </strong>
                            μs
                        </span>

                    </div>

                    <p class="chassis-safety-note">
                        IMU 为航向外环提供实时反馈。
                        IMU 由独立线程持续采集，运动期间保持航向反馈。
                    </p>

                </section>



                <!-- 航向外环 PID -->

                <section class="chassis-panel">

                    <div class="chassis-section-heading">

                        <h3>航向外环 PID</h3>

                        <span id="heading-status">
                            未启用
                        </span>

                    </div>

                    <p class="chassis-safety-note">
                        启动航向实验时自动启用航向外环。
                    </p>

                    <div class="chassis-metric-grid">

                        ${metric(
                            "heading-target",
                            "目标航向",
                            "°"
                        )}

                        ${metric(
                            "heading-actual",
                            "实际航向",
                            "°"
                        )}

                        ${metric(
                            "heading-error",
                            "航向误差",
                            "°"
                        )}

                        ${metric(
                            "heading-correction",
                            "补偿角速度",
                            "rad/s"
                        )}

                        ${metric(
                            "heading-integral",
                            "积分输出",
                            "rad/s"
                        )}

                        ${metric(
                            "heading-interval",
                            "控制周期",
                            "ms"
                        )}

                    </div>

                    <div class="chassis-section-heading">

                        <h3>航向 PID 参数</h3>

                        <span>Heading PID Gains</span>

                    </div>

                    <div class="chassis-metric-grid">

                        <label>
                            Kp
                            <input
                                id="heading-kp"
                                type="number"
                                min="0"
                                max="5"
                                step="0.1"
                                value="1.0">
                        </label>

                        <label>
                            Ki
                            <input
                                id="heading-ki"
                                type="number"
                                min="0"
                                max="2"
                                step="0.01"
                                value="0">
                        </label>

                        <label>
                            Kd
                            <input
                                id="heading-kd"
                                type="number"
                                min="0"
                                max="1"
                                step="0.01"
                                value="0.8">
                        </label>

                    </div>

                    <div class="chassis-actions">

                        <button
                            type="button"
                            class="motor-control-button"
                            data-chassis-action="heading-gains">

                            应用航向 PID 参数

                        </button>

                    </div>

                    <div class="chassis-system-info">

                        <span>
                            MCU 当前参数：
                            <strong id="heading-current-gains">
                                --
                            </strong>
                        </span>

                    </div>

                    <p class="chassis-safety-note">

                        航向实验采用固定直行速度。
                        驱动器关闭时才允许修改 PID 参数。
                        航向反馈失效时自动关闭驱动器。

                    </p>

                </section>


                <!-- 遥控操作区 -->

                <section
                    class="chassis-control-grid"
                    data-remote-only>

                    <article class="chassis-panel">

                        <div class="chassis-section-heading">

                            <h3>虚拟摇杆</h3>

                            <span>Virtual Joystick</span>

                        </div>

                        <div class="chassis-joystick-container">

                            <div
                                id="chassis-joystick"
                                class="chassis-joystick"
                                aria-label="底盘虚拟摇杆">

                                <div class="chassis-joystick-ring"></div>

                                <div class="chassis-axis-x"></div>

                                <div class="chassis-axis-y"></div>

                                <span class="chassis-direction forward">
                                    前
                                </span>

                                <span class="chassis-direction backward">
                                    后
                                </span>

                                <span class="chassis-direction left">
                                    左
                                </span>

                                <span class="chassis-direction right">
                                    右
                                </span>

                                <div
                                    id="chassis-joystick-knob"
                                    class="chassis-joystick-knob">
                                </div>

                            </div>

                        </div>

                        <p class="chassis-help">
                            按住并拖动摇杆，松开立即停止。
                        </p>

                        <div class="chassis-input-preview">

                            <span>
                                线速度输入：
                                <strong id="chassis-input-linear">
                                    0
                                </strong>
                                mm/s
                            </span>

                            <span>
                                角速度输入：
                                <strong id="chassis-input-angular">
                                    0.00
                                </strong>
                                rad/s
                            </span>

                        </div>

                    </article>


                    <article class="chassis-panel">

                        <div class="chassis-section-heading">

                            <h3>键盘控制</h3>

                            <span>Keyboard Control</span>

                        </div>

                        <div class="chassis-keyboard">

                            <div></div>

                            <div
                                class="chassis-key"
                                data-key-display="forward">

                                <strong>W ↑</strong>

                                <small>前进</small>

                            </div>

                            <div></div>

                            <div
                                class="chassis-key"
                                data-key-display="left">

                                <strong>A ←</strong>

                                <small>左转</small>

                            </div>

                            <div
                                class="chassis-key"
                                data-key-display="backward">

                                <strong>S ↓</strong>

                                <small>后退</small>

                            </div>

                            <div
                                class="chassis-key"
                                data-key-display="right">

                                <strong>D →</strong>

                                <small>右转</small>

                            </div>

                            <div class="chassis-space-key">

                                SPACE · 紧急停止

                            </div>

                        </div>

                        <p class="chassis-help">
                            支持 WASD 和方向键组合控制。
                            松开按键停止运动。
                        </p>

                    </article>

                </section>


                <!-- 速度参数配置 -->

                <section
                    class="chassis-panel"
                    data-remote-only>

                    <div class="chassis-section-heading">

                        <h3>遥控速度设置</h3>

                        <span>Motion Parameters</span>

                    </div>

                    <div class="chassis-speed-settings">

                        <label class="chassis-range-field">

                            <span>

                                最大线速度

                                <strong id="chassis-linear-value">
                                    ${pageState.linearSpeed} mm/s
                                </strong>

                            </span>

                            <input
                                type="range"
                                id="chassis-linear-range"
                                min="${CHASSIS_CONFIG.linear.min}"
                                max="${CHASSIS_CONFIG.linear.max}"
                                step="${CHASSIS_CONFIG.linear.step}"
                                value="${pageState.linearSpeed}">

                        </label>

                        <label class="chassis-range-field">

                            <span>

                                最大角速度

                                <strong id="chassis-angular-value">
                                    ${pageState.angularSpeed} rad/s
                                </strong>

                            </span>

                            <input
                                type="range"
                                id="chassis-angular-range"
                                min="${CHASSIS_CONFIG.angular.min}"
                                max="${CHASSIS_CONFIG.angular.max}"
                                step="${CHASSIS_CONFIG.angular.step}"
                                value="${pageState.angularSpeed}">

                        </label>

                    </div>

                </section>


                <!-- 双轮实时状态 -->

                <section class="chassis-wheel-grid">

                    ${wheelCard("M1", "右轮")}

                    ${wheelCard("M2", "左轮")}

                </section>


                <p class="chassis-safety-note">

                    首次测试请架空机器人。
                    反向运动前先停止双轮。
                    网页失焦、通信异常或指令确认超时后，
                    必须重新使能才能继续运动。

                </p>

            </div>

        </section>

    `;

}


// =====================================================
// 4. 页面辅助函数
// =====================================================

/*
 * @description : 查询底盘页面 DOM
 * @param selector : CSS 选择器
 * @return : DOM 元素
 */
function query(selector) {

    return pageState.root.querySelector(selector);

}


/*
 * @description : 格式化遥测数值
 * @param value : 输入数值
 * @param digits : 小数位数
 * @return : 格式化字符串
 */
function format(value, digits = 2) {

    return Number.isFinite(value)
        ? value.toFixed(digits)
        : "--";

}


/*
 * @description : 更新操作反馈
 * @param message : 反馈信息
 * @param level : 信息等级
 */
function feedback(message, level = "info") {

    const element = query("#chassis-feedback");

    element.textContent = message;

    element.dataset.level = level;

}


/*
 * @description : 检查当前底盘页面是否可见
 * @return : true 表示页面可见
 */

/*
 * @description : 检查是否为底盘或航向控制页面
 * @param route : 当前页面路由
 * @return : true 表示共享底盘控制页面
 */
function isSharedMotionRoute(route) {

    return (
        route === ROUTE_CONFIG.DASHBOARD ||
        route === ROUTE_CONFIG.CHASSIS ||
        route === ROUTE_CONFIG.HEADING
    );

}


/*
 * @description : 检查当前是否为航向调试页面
 * @return : true 表示航向调试页面
 */
function isHeadingRoute() {

    return getState().app.currentPage ===
        ROUTE_CONFIG.HEADING;

}


/*
 * @description : 获取航向保持请求状态
 * @return : true 表示明确请求航向保持
 */
function headingRequested() {

    return isHeadingRoute();

}


/*
 * @description : 获取当前页面允许的最大线速度
 * @return : 最大线速度，mm/s
 */
function currentLinearLimit() {

    return isHeadingRoute()

        ? 200

        : CHASSIS_CONFIG.linear.max;

}


/*
 * @description : 切换共享底盘控制区域所在页面
 * @param route : 目标页面路由
 */
function mountMotionLayout(route) {

    if (!isSharedMotionRoute(route)) {
        return;
    }

    const headingMode =
        route === ROUTE_CONFIG.HEADING;

    // 保存离开页面的速度配置
    pageState.linearByRoute[
        pageState.layoutRoute
    ] = pageState.linearSpeed;

    // 恢复目标页面自己的速度配置
    pageState.linearSpeed =
        pageState.linearByRoute[route];

    pageState.layoutRoute = route;

    const target = headingMode

        ? pageState.headingPage

        : route === ROUTE_CONFIG.DASHBOARD

            ? document.getElementById("page-dashboard")

            : pageState.chassisPage;

    if (!target) return;

    // 移动原有 DOM，不复制控制器或事件监听
    if (pageState.root.parentElement !== target) {

        if (route === ROUTE_CONFIG.DASHBOARD) {

            // 放在系统总览顶部状态卡片之后。
            const anchor = target.querySelector(
                ":scope > .dash-status-grid"
            );

            if (anchor) {

                anchor.after(pageState.root);

            } else {

                target.appendChild(pageState.root);

            }

        } else {

            // 原有底盘及航向页面保持不变。
            target.appendChild(pageState.root);

        }

    }

    // 航向实验页面不显示普通遥控组件
    pageState.root
        .querySelectorAll("[data-remote-only]")
        .forEach(element => {

            element.hidden = headingMode;

        });

    // 仅在航向调试页面显示航向模块
    pageState.root
        .querySelectorAll("[data-heading-only]")
        .forEach(element => {

            element.hidden = !headingMode;

        });

    // 切换页面后必须重新启动实验
    pageState.headingTest = null;

    const slider = query("#chassis-linear-range");

    const maximum = headingMode

        ? 200

        : CHASSIS_CONFIG.linear.max;

    pageState.linearSpeed = Math.max(

        CHASSIS_CONFIG.linear.min,

        Math.min(
            maximum,
            pageState.linearSpeed
        )

    );

    slider.max = String(maximum);

    slider.value = String(pageState.linearSpeed);

    if (headingMode) {

        resetHeadingHistory();

    }

}


function isVisible() {

    const route = getState().app.currentPage;

    const shell = pageState.root?.parentElement;

    return Boolean(pageState.root) &&

        isSharedMotionRoute(route) &&

        shell?.dataset.page === route &&

        !shell.hidden &&

        document.visibilityState === "visible";

}


/*
 * @description : 检查 MCU 与遥测状态
 * @return : true 表示遥测有效
 */
function isReady() {

    return isSocketConnected() &&

        getState().connection.mcu.status === MCU_STATUS.CONNECTED &&

        pageState.telemetry !== null &&

        performance.now() - pageState.lastTelemetryAt <
            CHASSIS_CONFIG.telemetryTimeout;

}


/*
 * @description : 检查底盘是否允许接收运动输入
 * @return : true 表示允许运动
 */
function canMove() {

    if (ros2BlocksManual()) return false;

    const data = pageState.telemetry;

    return isVisible() &&

        isReady() &&

        pageState.armed &&

        pageState.driverConfirmed &&

        !pageState.stopping &&

        !pageState.enableRequest &&

        !pageState.disableRequest &&

        data.driver_enabled === true &&

        data.driver_fault === false &&

        data.chassis.control_mode !== "individual" &&

        data.chassis.waiting_for_stop === false;

}


/*
 * @description : 检查底盘页面是否允许维持运动控制心跳
 * @return : true 表示允许发送心跳
 */
export function isChassisHeartbeatAllowed() {

    if (ros2BlocksManual()) return false;

    return isVisible() &&

        Boolean(
            pageState.armed ||
            pageState.enableRequest
        );

}


// =====================================================
// 5. 遥控输入计算
// =====================================================

/*
 * @description : 根据摇杆及键盘输入计算车体速度
 * @return : 线速度及角速度
 */
function getInputVelocity() {

    if (isHeadingRoute()) {

        return {

            linear_mmps:
                pageState.headingTest?.speed ?? 0,

            angular_radps: 0

        };

    }

    let x = pageState.joystickX;

    let y = pageState.joystickY;

    if (pageState.pointerId === null) {

        const directions = new Set(

            Array.from(pageState.keys).map(
                key => KEY_MAP[key]
            )

        );

        x = Number(directions.has("right")) -
            Number(directions.has("left"));

        y = Number(directions.has("forward")) -
            Number(directions.has("backward"));

    }

    // 限制组合输入的总幅度
    const magnitude = Math.hypot(x, y);

    if (magnitude > 1) {

        x /= magnitude;

        y /= magnitude;

    }

    // KEYBOARD_ARC_TURN_V1

    const linear = Math.round(
        y * pageState.linearSpeed
    );

    let angular =
        -x * pageState.angularSpeed;

    // 仅限制键盘组合按键的转向幅度。
    // 直行时保持双轮同向，避免触发MCU换向保护。
    if (
        pageState.pointerId === null &&
        linear !== 0 &&
        angular !== 0
    ) {

        const wheelBase =
            HARDWARE_CONFIG.chassis.wheelBase;

        // 弧线转向系数，范围0至1。
        const turnRatio = 0.5;

        const maxAngular =
            turnRatio *
            2 * Math.abs(linear) / wheelBase;

        angular = Math.sign(angular) *
            Math.min(
                Math.abs(angular),
                maxAngular
            );

    }

    return {

        linear_mmps: linear,

        angular_radps: Number(
            angular.toFixed(3)
        )

    };

}


/*
 * @description : 检查当前运动输入是否为零
 * @return : true 表示无运动输入
 */
function isZeroInput() {

    const velocity = getInputVelocity();

    return velocity.linear_mmps === 0 &&
           velocity.angular_radps === 0;

}


/*
 * @description : 清除摇杆及键盘输入
 */
function clearInput() {

    // 所有停止路径同时清除实验输入
    pageState.headingTest = null;

    const pointerId = pageState.pointerId;

    pageState.pointerId = null;

    pageState.joystickX = 0;

    pageState.joystickY = 0;

    pageState.keys.clear();

    const joystick = query("#chassis-joystick");

    if (
        pointerId !== null &&
        joystick.hasPointerCapture(pointerId)
    ) {

        joystick.releasePointerCapture(pointerId);

    }

}


// =====================================================
// 6. 安全指令发送
// =====================================================

/*
 * @description : 发送不受 MCU 就绪状态限制的停止指令
 * @param command : 停止或关闭驱动器指令
 * @return : 请求记录
 */
function sendSafetyCommand(command) {

    if (!isSocketConnected()) {

        throw new Error("Socket.IO 未连接。");

    }

    const id =
        `chassis-safe-${Date.now()}-${++pageState.sequence}`;

    sendMessage({

        version:
            COMMUNICATION_CONFIG.socketio.protocolVersion,

        type: "command",

        request_id: id,

        command,

        timestamp: Date.now(),

        payload: {}

    });

    return {

        id,

        at: performance.now()

    };

}


// =====================================================
// 7. 驱动器使能与紧急停止
// =====================================================

/*
 * @description : 请求底盘控制权并使能驱动器
 */
function enableChassis() {

    if (ros2BlocksManual()) {

        feedback(
            "请先撤销 ROS2 控制权或解除安全故障。",
            "warning"
        );

        return;

    }

    if (
        !isVisible() ||
        !isReady() ||
        pageState.armed ||
        pageState.enableRequest ||
        pageState.disableRequest ||
        pageState.headingGainRequest ||
        (
            headingRequested() &&
            pageState.telemetry?.chassis?.imu?.valid !== true
        ) ||
        pageState.telemetry.driver_enabled ||
        pageState.telemetry.driver_fault ||
        pageState.telemetry.chassis.control_mode !== "none" ||
        pageState.telemetry.chassis.waiting_for_stop
    ) {

        return;

    }

    clearInput();

    pageState.driverConfirmed = false;

    try {

        const id = sendMCUCommand("motor.enable", {});

        pageState.enableRequest = {

            id,

            at: performance.now()

        };

        feedback("等待 MCU 使能确认。", "pending");

    } catch (error) {

        feedback(error.message, "error");

    }

    render();

}


/*
 * @description : 撤销本地控制权并请求关闭驱动器
 * @param reason : 停止原因
 * @param force : 是否强制发送急停
 */
function emergencyStop(reason, force = false) {

    const shouldSend = force ||

        pageState.armed ||

        pageState.enableRequest !== null ||

        pageState.motionRequest !== null ||

        pageState.stopping;

    clearInput();

    pageState.headingGainRequest = null;

    // 先撤销本地控制权，立即停止发送运动指令及心跳
    pageState.armed = false;

    pageState.driverConfirmed = false;

    pageState.enableRequest = null;

    pageState.motionRequest = null;

    pageState.stopRequest = null;

    pageState.hadMotion = false;

    pageState.stopping = false;

    pageState.stopAgain = false;

    if (shouldSend && isSocketConnected()) {

        try {

            pageState.disableRequest =
                sendSafetyCommand("motor.disable");

            feedback(
                `${reason}，正在请求关闭驱动器。`,
                "warning"
            );

        } catch (error) {

            pageState.disableRequest = null;

            feedback(
                `${reason}，急停结果未确认。`,
                "error"
            );

        }

    } else {

        if (!isSocketConnected()) {

            pageState.disableRequest = null;

        }

        feedback(reason, "warning");

    }

    render();

}


// =====================================================
// 8. 普通停止与指令协调
// =====================================================

/*
 * @description : 发送底盘停止请求
 */
function sendStopRequest() {

    try {

        pageState.stopRequest =
            sendSafetyCommand("chassis.stop");

    } catch (error) {

        emergencyStop(
            `停止指令发送失败：${error.message}`,
            true
        );

    }

}


/*
 * @description : 完成停止过程并处理可能的在途速度指令
 */
function advanceStop() {

    if (
        !pageState.stopping ||
        pageState.motionRequest ||
        pageState.stopRequest
    ) {

        return;

    }

    // 如果第一次停止时仍有在途速度指令，
    // 在该速度指令确认后补发一次停止
    if (pageState.stopAgain) {

        pageState.stopAgain = false;

        sendStopRequest();

        return;

    }

    pageState.stopping = false;

    feedback(
        "底盘停止指令已确认。",
        "success"
    );

}


/*
 * @description : 请求普通停止，保留当前驱动器使能状态
 * @param force : 是否强制发送停止指令
 */
function requestStop(force = false) {

    const shouldStop = force ||

        pageState.hadMotion ||

        pageState.motionRequest !== null;

    clearInput();

    if (!shouldStop || pageState.stopping) {

        return;

    }

    pageState.hadMotion = false;

    pageState.stopping = true;

    pageState.stopAgain =
        pageState.motionRequest !== null;

    sendStopRequest();

    if (pageState.stopping) {

        feedback(
            "正在停止底盘。",
            "pending"
        );

    }

    render();

}


// =====================================================
// 9. 运动指令发送
// =====================================================

/*
 * @description : 发送当前底盘速度指令
 * @param velocity : 车体目标速度
 */
function sendVelocity(velocity) {

    if (!canMove() || pageState.motionRequest) {

        return;

    }

    try {

        const id = sendMCUCommand(

            "chassis.set_velocity",

            {
                ...velocity,
                heading_hold: headingRequested()
            }

        );

        const now = performance.now();

        pageState.motionRequest = {

            id,

            at: now

        };

        pageState.lastSentAt = now;

        pageState.hadMotion = true;

    } catch (error) {

        emergencyStop(
            `速度指令发送失败：${error.message}`
        );

    }

}


// =====================================================
// 10. 指令确认处理
// =====================================================

/*
 * @description : 处理 MCU 指令执行确认
 * @param message : ACK 消息
 */
function handleAck(message) {

    const id = message.request_id;

    const payload = message.payload ?? {};

    const success = payload.success === true;

    if (id === pageState.headingGainRequest?.id) {

        pageState.headingGainRequest = null;

        feedback(
            success
                ? "航向 PID 参数设置成功。"
                : payload.message ?? "航向 PID 参数设置失败。",
            success ? "success" : "error"
        );

        render();

        return;

    }

    // 驱动器使能确认
    if (id === pageState.enableRequest?.id) {

        pageState.enableRequest = null;

        if (!success) {

            emergencyStop(
                payload.message ?? "驱动器使能失败。",
                true
            );

            return;

        }

        if (!isVisible() || !isReady()) {

            emergencyStop(
                "使能期间页面或通信状态发生变化。",
                true
            );

            return;

        }

        pageState.armed = true;

        pageState.driverConfirmed = false;

        pageState.enableAckAt = performance.now();

        feedback(
            "使能指令成功，等待驱动器状态确认。",
            "pending"
        );

    }

    // 速度指令确认
    else if (id === pageState.motionRequest?.id) {

        pageState.motionRequest = null;

        if (pageState.stopping) {

            advanceStop();

        } else if (!success) {

            // 包括 MCU 换向保护拒绝
            requestStop(true);

            feedback(
                payload.message ??
                "运动指令被拒绝，请停止后重新操作。",
                "warning"
            );

        }

    }

    // 普通停止确认
    else if (id === pageState.stopRequest?.id) {

        pageState.stopRequest = null;

        if (!success) {

            emergencyStop(
                payload.message ?? "底盘停止失败。",
                true
            );

            return;

        }

        advanceStop();

    }

    // 紧急停止确认
    else if (id === pageState.disableRequest?.id) {

        pageState.disableRequest = null;

        feedback(

            success
                ? "驱动器关闭指令已确认，请重新使能。"
                : "驱动器关闭结果未确认，请检查硬件。",

            success ? "success" : "error"

        );

    } else {

        return;

    }

    render();

}


// =====================================================
// 11. 实时遥测
// =====================================================

/*
 * @description : 验证底盘实时遥测格式
 * @param data : 遥测负载
 * @return : true 表示遥测有效
 */
function validateTelemetry(data) {

    if (
        !data?.chassis ||
        !data?.motors?.M1 ||
        !data?.motors?.M2 ||
        typeof data.driver_enabled !== "boolean" ||
        typeof data.driver_fault !== "boolean"
    ) {

        return false;

    }

    const chassis = data.chassis;

    if (

        !Object.hasOwn(
            MODE_LABELS,
            chassis.control_mode
        ) ||

        typeof chassis.active !== "boolean" ||

        typeof chassis.limited !== "boolean" ||

        typeof chassis.waiting_for_stop !== "boolean"

    ) {

        return false;

    }

    return [

        chassis.target_linear_mmps,
        chassis.target_angular_radps,

        chassis.actual_linear_mmps,
        chassis.actual_angular_radps,

        chassis.target_right_mmps,
        chassis.target_left_mmps,

        chassis.ramped_right_mmps,
        chassis.ramped_left_mmps,

        chassis.actual_right_mmps,
        chassis.actual_left_mmps,

        data.motors.M1.pwm,
        data.motors.M2.pwm

    ].every(Number.isFinite);

}


/*
 * @description : 接收并更新底盘实时遥测
 * @param event : MCU 遥测事件
 */
function handleTelemetry(event) {

    const data = event?.payload ?? event;

    if (!validateTelemetry(data)) {

        pageState.telemetry = null;

        if (pageState.armed || pageState.enableRequest) {

            emergencyStop("底盘遥测格式异常。");

        }

        render();

        return;

    }

    pageState.telemetry = data;

    pageState.lastTelemetryAt = performance.now();

    if (
        isHeadingRoute() &&
        pageState.headingTest
    ) {

        const test = pageState.headingTest;

        if (data.chassis.imu?.valid !== true) {

            emergencyStop(
                "IMU 反馈异常，航向实验终止。",
                true
            );

            return;

        }

        if (data.chassis.heading?.active === true) {

            test.seenActive = true;

        } else if (test.seenActive) {

            emergencyStop(
                "航向闭环意外退出，实验终止。",
                true
            );

            return;

        }

    }

    if (isHeadingRoute() && isVisible()) {

        recordHeadingSample(data.chassis);

    }

    if (pageState.armed) {

        if (
            data.driver_fault ||
            data.chassis.control_mode === "individual"
        ) {

            emergencyStop("驱动器或控制模式异常。");

            return;

        }

        // 收到使能 ACK 后，还需要遥测确认
        if (data.driver_enabled) {

            if (!pageState.driverConfirmed) {

                pageState.driverConfirmed = true;

                feedback(
                    isHeadingRoute()
                        ? "底盘已就绪，可以启动航向实验。"
                        : "底盘已就绪，可以开始遥控。",
                    "success"
                );

            }

        } else if (

            pageState.driverConfirmed ||

            performance.now() - pageState.enableAckAt >
                CHASSIS_CONFIG.enableGracePeriod

        ) {

            emergencyStop("驱动器未保持使能状态。");

            return;

        }

    }

    if (isVisible()) {

        render();

    }

}


/*
 * @description : 处理 MCU 连接状态变化
 * @param event : MCU 状态事件
 */
function handleStatus(event) {

    if (event.status !== MCU_STATUS.CONNECTED) {

        pageState.telemetry = null;

        pageState.lastTelemetryAt = 0;

        emergencyStop("MCU 连接中断。");

    }

    render();

}


// =====================================================
// 12. 周期性遥控及安全检查
// =====================================================

/*
 * @description : 检查请求是否已经超时
 * @param request : 请求记录
 * @param now : 当前时间
 * @return : true 表示超时
 */
function isRequestExpired(request, now) {

    return request !== null &&

        now - request.at >=
            CHASSIS_CONFIG.commandTimeout;

}


/*
 * @description : 执行底盘遥控周期及安全检查
 */
function controlLoop() {

    const now = performance.now();

    // 急停确认超时
    if (isRequestExpired(pageState.disableRequest, now)) {

        pageState.disableRequest = null;

        feedback(
            "急停确认超时，请检查驱动器实际状态。",
            "error"
        );

    }

    // 任一运动相关请求超时，撤销控制权
    if (

        isRequestExpired(pageState.enableRequest, now) ||

        isRequestExpired(pageState.motionRequest, now) ||

        isRequestExpired(pageState.stopRequest, now)

    ) {

        emergencyStop(
            "运动指令确认超时。",
            true
        );

        return;

    }

    if (!isVisible()) {

        return;

    }

    if (

        (pageState.armed || pageState.enableRequest) &&

        !isReady()

    ) {

        emergencyStop("MCU 遥测超时。");

        return;

    }

    // 检查使能后的驱动器确认超时
    if (

        pageState.armed &&

        !pageState.driverConfirmed &&

        now - pageState.enableAckAt >
            CHASSIS_CONFIG.enableGracePeriod

    ) {

        emergencyStop(
            "驱动器状态确认超时。",
            true
        );

        return;

    }

    if (isHeadingRoute() && pageState.headingTest) {

        if (
            pageState.telemetry?.chassis?.imu?.valid
                !== true
        ) {

            emergencyStop(
                "航向数据失效，实验终止。",
                true
            );

            return;

        }

        if (now >= pageState.headingTest.endsAt) {

            requestStop(true);

            return;

        }

    }

    if (pageState.stopping) {

        render();

        return;

    }

    if (!canMove()) {

        if (pageState.hadMotion || pageState.motionRequest) {

            requestStop();

        } else if (

            pageState.telemetry?.chassis.waiting_for_stop

        ) {

            clearInput();

        }

        render();

        return;

    }

    const velocity = getInputVelocity();

    if (isZeroInput()) {

        if (pageState.hadMotion || pageState.motionRequest) {

            requestStop();

        }

    } else if (

        !pageState.motionRequest &&

        now - pageState.lastSentAt >=
            CHASSIS_CONFIG.commandInterval

    ) {

        sendVelocity(velocity);

    }

    render();

}


// =====================================================
// 13. 虚拟摇杆
// =====================================================

/*
 * @description : 根据指针位置更新归一化摇杆输入
 * @param event : PointerEvent
 */
function updateJoystick(event) {

    const joystick = query("#chassis-joystick");

    const rect = joystick.getBoundingClientRect();

    const radius = Math.min(rect.width, rect.height) / 2;

    if (radius <= 0) {

        return;

    }

    let x = (
        event.clientX - rect.left - rect.width / 2
    ) / radius;

    let y = (
        rect.top + rect.height / 2 - event.clientY
    ) / radius;

    const magnitude = Math.hypot(x, y);

    if (magnitude <= CHASSIS_CONFIG.joystickDeadzone) {

        x = 0;

        y = 0;

    } else {

        const normalized = Math.min(
            1,

            (magnitude - CHASSIS_CONFIG.joystickDeadzone) /

            (1 - CHASSIS_CONFIG.joystickDeadzone)
        );

        x = x / magnitude * normalized;

        y = y / magnitude * normalized;

    }

    pageState.joystickX = x;

    pageState.joystickY = y;

    controlLoop();

}


/*
 * @description : 开始虚拟摇杆操作
 * @param event : PointerEvent
 */
function handlePointerDown(event) {

    if (isHeadingRoute()) {
        return;
    }

    if (

        !canMove() ||

        pageState.pointerId !== null ||

        pageState.keys.size > 0 ||

        (event.pointerType === "mouse" && event.button !== 0)

    ) {

        return;

    }

    event.preventDefault();

    pageState.pointerId = event.pointerId;

    try {

        query("#chassis-joystick")
            .setPointerCapture(event.pointerId);

    } catch (error) {

        emergencyStop("摇杆指针捕获失败。");

        return;

    }

    updateJoystick(event);

}


/*
 * @description : 处理摇杆拖动
 * @param event : PointerEvent
 */
function handlePointerMove(event) {

    if (event.pointerId !== pageState.pointerId) {

        return;

    }

    if (!canMove()) {

        requestStop();

        return;

    }

    updateJoystick(event);

}


/*
 * @description : 正常结束摇杆操作
 * @param event : PointerEvent
 */
function handlePointerUp(event) {

    if (event.pointerId !== pageState.pointerId) {

        return;

    }

    requestStop();

}


/*
 * @description : 处理摇杆指针异常取消
 * @param event : PointerEvent
 */
function handlePointerCancel(event) {

    if (event.pointerId === pageState.pointerId) {

        emergencyStop("摇杆操作异常中断。");

    }

}


// =====================================================
// 14. 键盘控制
// =====================================================

/*
 * @description : 检查键盘事件是否来自输入控件
 * @param target : 事件目标
 * @return : true 表示正在操作输入控件
 */
function isEditable(target) {

    return target instanceof HTMLElement &&

        (

            ["INPUT", "TEXTAREA", "SELECT"]
                .includes(target.tagName) ||

            target.isContentEditable

        );

}


/*
 * @description : 处理键盘按下事件
 * @param event : KeyboardEvent
 */
function handleKeyDown(event) {

    if (!isVisible()) {

        return;

    }

    if (event.code === "Space") {

        event.preventDefault();

        if (!event.repeat) {

            emergencyStop(
                "键盘紧急停止。",
                true
            );

        }

        return;

    }

    if (isHeadingRoute()) {
        return;
    }

    if (isEditable(event.target)) {

        return;

    }

    const key = event.key.toLowerCase();

    if (!Object.hasOwn(KEY_MAP, key)) {

        return;

    }

    event.preventDefault();

    if (

        event.repeat ||

        !canMove() ||

        pageState.pointerId !== null

    ) {

        return;

    }

    pageState.keys.add(key);

    controlLoop();

}


/*
 * @description : 处理键盘释放事件
 * @param event : KeyboardEvent
 */
function handleKeyUp(event) {

    const key = event.key.toLowerCase();

    if (!pageState.keys.has(key)) {

        return;

    }

    event.preventDefault();

    pageState.keys.delete(key);

    if (isZeroInput()) {

        requestStop();

    } else {

        controlLoop();

    }

}


// =====================================================
// 15. 页面状态渲染
// =====================================================

/*
 * @description : 渲染指定车轮状态
 * @param id : 电机编号
 * @param ready : 遥测是否有效
 */
function renderWheel(id, ready) {

    const data = ready
        ? pageState.telemetry.motors[id]
        : {};

    const chassis = ready
        ? pageState.telemetry.chassis
        : {};

    const side = id === "M1"
        ? "right"
        : "left";

    query(`#chassis-${id}-target`).textContent = format(
        chassis[`target_${side}_mmps`]
    );

    query(`#chassis-${id}-ramped`).textContent = format(
        chassis[`ramped_${side}_mmps`]
    );

    query(`#chassis-${id}-actual`).textContent = format(
        chassis[`actual_${side}_mmps`]
    );

    query(`#chassis-${id}-pwm`).textContent = format(
        data.pwm,
        0
    );

    query(`#chassis-${id}-mode`).textContent =

        {

            stop: "停止",

            pwm: "开环 PWM",

            pid: "速度闭环"

        }[data.mode] ?? "--";

}


/*
 * @description : 更新底盘页面及交互状态
 */

/*
 * @description : 渲染 IMU 航向反馈
 * @param imu   : IMU 快照
 */
function renderIMUFeedback(imu) {

    const data = imu ?? {};

    const valid = data.valid === true;

    const labels = {

        calibrating: "正在校准",

        ready: "航向解算正常",

        error: "IMU 航向异常",

        paused: "等待静止校准",

        unavailable: "IMU 不可用"

    };

    query("#chassis-imu-status").textContent =

        data.status === "ready" && !valid

            ? "航向数据无效"

            : labels[data.status] ?? "等待 IMU 数据";

    query("#chassis-imu-yaw").textContent =

        format(valid ? data.yaw_deg : null, 3);

    query("#chassis-imu-rate").textContent =

        format(valid ? data.yaw_rate_radps : null, 6);

    query("#chassis-imu-bias").textContent =

        format(data.gyro_bias_z_radps, 6);

    query("#chassis-imu-interval").textContent =

        format(valid ? data.sample_interval_ms : null, 3);

    query("#chassis-imu-id").textContent =

        data.who_am_i ?? "--";

    query("#chassis-imu-calibration").textContent =

        `${data.calibration_count ?? "--"} / ` +

        `${data.calibration_samples ?? 300}`;

    query("#chassis-imu-samples").textContent =

        format(data.sample_count, 0);

    query("#chassis-imu-errors").textContent =

        format(data.error_count, 0);

    query("#chassis-imu-read-time").textContent =

        format(data.max_read_us, 0);

}



/*
 * @description : 检查是否允许修改航向控制配置
 * @return : true 表示允许修改
 */
function canConfigureHeading() {

    return (
        isHeadingRoute() &&
        isVisible() &&
        isReady() &&
        pageState.telemetry?.driver_enabled === false &&
        pageState.telemetry?.driver_fault === false &&
        pageState.telemetry?.chassis?.control_mode === "none" &&
        !pageState.armed &&
        !pageState.enableRequest &&
        !pageState.disableRequest &&
        !pageState.motionRequest &&
        !pageState.headingGainRequest &&
        !pageState.stopping &&
        isZeroInput()
    );

}


/*
 * @description : 向 MCU 下发航向 PID 参数
 */
function applyHeadingGains() {

    if (!canConfigureHeading()) {
        return;
    }

    const kp = query("#heading-kp").valueAsNumber;
    const ki = query("#heading-ki").valueAsNumber;
    const kd = query("#heading-kd").valueAsNumber;

    if (
        !Number.isFinite(kp) ||
        !Number.isFinite(ki) ||
        !Number.isFinite(kd) ||
        kp < 0 || kp > 5 ||
        ki < 0 || ki > 2 ||
        kd < 0 || kd > 1
    ) {

        feedback("航向 PID 参数超出允许范围。", "error");

        return;

    }

    try {

        const id = sendMCUCommand(
            "chassis.set_heading_pid",
            { kp, ki, kd }
        );

        pageState.headingGainRequest = {
            id,
            at: performance.now()
        };

        feedback("等待 MCU 航向 PID 参数确认。", "pending");

    } catch (error) {

        feedback(error.message, "error");

    }

    render();

}


/*
 * @description : 渲染航向 PID 状态
 * @param heading : 航向 PID 快照
 * @param imu : IMU 快照
 */
function renderHeadingFeedback(heading, imu) {

    const data = heading ?? {};

    const active = data.active === true;



    if (
        pageState.headingGainRequest &&
        performance.now() -
            pageState.headingGainRequest.at > 1500
    ) {

        pageState.headingGainRequest = null;

        feedback(
            "航向 PID 设置确认超时，请核对 MCU 当前参数。",
            "warning"
        );

    }

    const configurable = canConfigureHeading();



    const labels = [
        "#heading-kp",
        "#heading-ki",
        "#heading-kd",
        '[data-chassis-action="heading-gains"]'
    ];

    labels.forEach(selector => {

        query(selector).disabled = !configurable;

    });

    query("#heading-status").textContent =

        active && imu?.valid !== true
            ? "航向反馈异常"
            : active
                ? "航向保持中"
                : pageState.headingTest
                    ? "等待闭环启动"
                    : "等待实验启动";

    query("#heading-target").textContent =
        format(data.target_yaw_deg, 3);

    query("#heading-actual").textContent =
        format(data.actual_yaw_deg, 3);

    query("#heading-error").textContent =
        format(data.error_deg, 3);

    query("#heading-correction").textContent =
        format(active ? data.correction_radps : null, 4);

    query("#heading-integral").textContent =
        format(active ? data.integral_radps : null, 4);

    query("#heading-interval").textContent =
        format(active ? data.sample_interval_ms : null, 3);

    query("#heading-current-gains").textContent =
        Number.isFinite(data.kp)
            ? `Kp=${data.kp.toFixed(3)}, ` +
              `Ki=${data.ki.toFixed(3)}, ` +
              `Kd=${data.kd.toFixed(3)}`
            : "--";

}



/*
 * @description : 检查是否满足航向实验启动条件
 * @return : true 表示允许启动实验
 */
function canStartHeadingTest() {

    const data = pageState.telemetry;

    return (
        isHeadingRoute() &&
        canMove() &&
        data?.chassis?.imu?.valid === true &&
        data?.chassis?.heading?.active === false &&
        data.chassis.active === false &&
        data.chassis.control_mode === "none" &&
        Number.isFinite(data.chassis.actual_right_mmps) &&
        Number.isFinite(data.chassis.actual_left_mmps) &&
        Math.abs(data.chassis.actual_right_mmps) <= 15 &&
        Math.abs(data.chassis.actual_left_mmps) <= 15 &&
        !pageState.headingTest &&
        !pageState.motionRequest &&
        !pageState.hadMotion
    );

}


/*
 * @description : 启动固定速度航向保持实验
 */
function startHeadingTest() {

    if (!canStartHeadingTest()) {

        feedback(
            "请确认驱动器已使能、双轮已停止且 IMU 数据有效。",
            "warning"
        );

        return;

    }

    const speed =
        query("#heading-test-speed").valueAsNumber;

    const duration =
        query("#heading-test-duration").valueAsNumber;

    if (
        !Number.isFinite(speed) ||
        speed < 100 ||
        speed > 200 ||
        !Number.isFinite(duration) ||
        duration < 1 ||
        duration > 10
    ) {

        feedback(
            "目标速度须为 100～200 mm/s，测试时长须为 1～10 秒。",
            "error"
        );

        return;

    }

    clearInput();

    const now = performance.now();

    pageState.headingTest = {

        speed,

        startedAt: now,

        endsAt: now + duration * 1000,

        seenActive: false

    };

    // 允许立即发送第一次速度指令
    pageState.lastSentAt = -Infinity;

    feedback(
        `启动航向闭环实验：${speed} mm/s，${duration} 秒。`,
        "pending"
    );

    controlLoop();

}


/*
 * @description : 渲染航向实验操作状态
 */
function renderHeadingTest() {

    if (!isHeadingRoute()) {
        return;
    }

    const test = pageState.headingTest;

    const running = test !== null;

    const busy =
        running ||
        pageState.stopping ||
        Boolean(pageState.motionRequest) ||
        pageState.hadMotion;

    const remaining = running

        ? Math.max(
            0,
            (test.endsAt - performance.now()) / 1000
        )

        : 0;

    query("#heading-test-remaining").textContent =
        remaining.toFixed(1);

    query("#heading-test-status").textContent =

        pageState.stopping
            ? "正在停止"
            : running
                ? "实验运行中"
                : canStartHeadingTest()
                    ? "可以启动"
                    : "等待底盘就绪";

    query("#heading-test-speed").disabled = busy;

    query("#heading-test-duration").disabled = busy;

    query(
        '[data-chassis-action="heading-start"]'
    ).disabled = !canStartHeadingTest();

    query(
        '[data-chassis-action="heading-stop"]'
    ).disabled = !running || !isSocketConnected();

    query(
        '[data-chassis-action="heading-disable"]'
    ).disabled = !isSocketConnected();

}


function render() {

    if (!pageState.root || !isVisible()) {

        return;

    }

    const ready = isReady();

    const data = ready
        ? pageState.telemetry
        : {};

    const chassis = data.chassis ?? {};

    const enabled =
        data.driver_enabled === true;

    const fault =
        data.driver_fault === true;

    const movable = canMove();

    const link = query("#chassis-link");

    link.textContent = ready
        ? "MCU 已连接"
        : "等待遥测";

    link.className =

        `motor-status-badge ${
            ready ? "is-online" : "is-offline"
        }`;

    const driver = query("#chassis-driver");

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

    query("#chassis-control-mode").textContent =
        MODE_LABELS[chassis.control_mode] ?? "--";

    query("#chassis-target-linear").textContent =
        format(chassis.target_linear_mmps);

    query("#chassis-actual-linear").textContent =
        format(chassis.actual_linear_mmps);

    query("#chassis-target-angular").textContent =
        format(chassis.target_angular_radps, 3);

    query("#chassis-actual-angular").textContent =
        format(chassis.actual_angular_radps, 3);

    if (isHeadingRoute()) {

        renderIMUFeedback(
            ready ? chassis.imu : null
        );

        renderHeadingFeedback(
            ready ? chassis.heading : null,
            ready ? chassis.imu : null
        );

        renderHeadingCharts(
            pageState.root,
            ready ? chassis : null
        );

        renderHeadingTest();

    }

    query("#chassis-rpc-latency").textContent =
        format(chassis.latency_ms);

    query("#chassis-limited").textContent =

        !ready ? "--" :

        chassis.limited ? "已限幅" : "正常";

    query("#chassis-waiting").textContent =

        !ready ? "--" :

        chassis.waiting_for_stop
            ? "等待停止"
            : "正常";

    query('[data-chassis-action="enable"]').disabled =

        ros2BlocksManual() ||

        !ready ||

        enabled ||

        fault ||

        pageState.armed ||

        Boolean(pageState.enableRequest) ||

        Boolean(pageState.disableRequest) ||

        Boolean(pageState.headingGainRequest) ||

        (
            headingRequested() &&
            chassis.imu?.valid !== true
        ) ||

        pageState.stopping ||

        chassis.control_mode !== "none" ||

        chassis.waiting_for_stop;

    query('[data-chassis-action="stop"]').disabled =
        !isSocketConnected();

    query('[data-chassis-action="disable"]').disabled =
        !isSocketConnected();

    const joystick = query("#chassis-joystick");

    joystick.classList.toggle(
        "is-disabled",
        !movable
    );

    joystick.setAttribute(
        "aria-disabled",
        String(!movable)
    );

    // 摇杆位置
    const radius = joystick.clientWidth * 0.32;

    query("#chassis-joystick-knob").style.transform =

        `translate(
            ${pageState.joystickX * radius}px,
            ${-pageState.joystickY * radius}px
        )`;

    // 键盘按键状态
    const directions = new Set(

        Array.from(pageState.keys).map(
            key => KEY_MAP[key]
        )

    );

    pageState.root.querySelectorAll("[data-key-display]")
        .forEach(element => {

            element.classList.toggle(

                "is-active",

                directions.has(element.dataset.keyDisplay)

            );

        });

    const velocity = movable

        ? getInputVelocity()

        : {
            linear_mmps: 0,
            angular_radps: 0
        };

    query("#chassis-input-linear").textContent =
        format(velocity.linear_mmps, 0);

    query("#chassis-input-angular").textContent =
        format(velocity.angular_radps, 2);

    query("#chassis-linear-value").textContent =
        `${pageState.linearSpeed} mm/s`;

    query("#chassis-angular-value").textContent =
        `${pageState.angularSpeed.toFixed(1)} rad/s`;

    // 避免运动中调整最大速度导致目标突然变化
    const moving = pageState.hadMotion ||

        pageState.motionRequest !== null ||

        pageState.stopping ||

        !isZeroInput();

    query("#chassis-linear-range").disabled = moving;

    query("#chassis-angular-range").disabled = moving;

    renderWheel("M1", ready);

    renderWheel("M2", ready);

}


// =====================================================
// 16. 页面交互
// =====================================================

/*
 * @description : 处理底盘控制按钮
 * @param event : 浏览器事件
 */
function handleClick(event) {

    const button = event.target.closest(
        "[data-chassis-action]"
    );

    if (!button || button.disabled) {

        return;

    }

    switch (button.dataset.chassisAction) {

        case "heading-start":

            startHeadingTest();

            break;

        case "heading-stop":

            requestStop(true);

            break;

        case "heading-disable":

            emergencyStop(
                "手动关闭驱动器。",
                true
            );

            break;

        case "heading-gains":

            applyHeadingGains();

            break;

        case "enable":

            enableChassis();

            break;

        case "stop":

            requestStop(true);

            break;

        case "disable":

            emergencyStop(
                "手动紧急停止。",
                true
            );

            break;

    }

}


/*
 * @description : 更新遥控速度设置
 * @param event : 输入事件
 */
function handleInput(event) {



    if (
        pageState.hadMotion ||
        pageState.motionRequest ||
        pageState.stopping ||
        !isZeroInput()
    ) {

        return;

    }

    const value = event.target.valueAsNumber;

    if (!Number.isFinite(value)) {

        return;

    }

    if (event.target.id === "chassis-linear-range") {

        pageState.linearSpeed = Math.min(

            currentLinearLimit(),

            Math.max(
                CHASSIS_CONFIG.linear.min,
                value
            )

        );

    }

    if (event.target.id === "chassis-angular-range") {

        pageState.angularSpeed = Math.min(

            CHASSIS_CONFIG.angular.max,

            Math.max(
                CHASSIS_CONFIG.angular.min,
                value
            )

        );

    }

    render();

}


// =====================================================
// 17. 导航入口
// =====================================================

/*
 * @description : 创建底盘遥控导航入口
 * @return : true 表示创建成功
 */
function createNavigation() {

    if (document.querySelector('[data-route="chassis"]')) {

        return true;

    }

    const pidItem = document.querySelector(
        '[data-route="pid"]'
    )?.closest("li");

    if (!pidItem) {

        return false;

    }

    const item = document.createElement("li");

    item.innerHTML = `

        <button
            type="button"
            class="sidebar-nav-item"
            data-route="chassis">

            <span class="sidebar-nav-icon">

                <svg
                    width="20"
                    height="20"
                    viewBox="0 0 24 24"
                    fill="none"
                    stroke="currentColor"
                    stroke-width="1.8">

                    <rect x="6" y="3" width="12" height="18" rx="3"/>

                    <path d="M3 7V17M21 7V17"/>

                    <path d="M12 7V13M9 10L12 7L15 10"/>

                </svg>

            </span>

            <span class="sidebar-nav-label">
                底盘遥控
            </span>

        </button>

    `;

    pidItem.after(item);

    return true;

}


// =====================================================
// 18. 页面初始化
// =====================================================

/*
 * @description : 初始化差速底盘遥控页面
 * @return : true 表示初始化成功
 */
export function initializeChassisPage() {

    if (pageState.root) {

        return true;

    }

    const container =
        document.getElementById("page-container");

    if (!container || !createNavigation()) {

        return false;

    }

    // 加载页面样式
    const link = document.createElement("link");

    link.rel = "stylesheet";

    link.href = new URL(

        "../../css/pages/chassis.css",

        import.meta.url

    ).href;

    document.head.appendChild(link);

    // 创建页面
    const wrapper = document.createElement("div");

    wrapper.innerHTML = createPage();

    pageState.chassisPage = wrapper.firstElementChild;

    container.appendChild(pageState.chassisPage);

    pageState.root = pageState.chassisPage.querySelector(
        ".chassis-page-body"
    );

    if (!pageState.root) {
        return false;
    }

    if (!mountROS2Panel(pageState.root)) {

        console.error("ROS2 panel initialization failed.");

    }

    pageState.headingPage = createHeadingPage(container);

    if (!pageState.headingPage) {
        return false;
    }

    const imuPanel = query(
        "#chassis-imu-status"
    ).closest(".chassis-panel");

    const headingPanel = query(
        "#heading-status"
    ).closest(".chassis-panel");

    imuPanel.dataset.headingOnly = "";

    headingPanel.dataset.headingOnly = "";

    // 创建独立航向曲线区域。
    const headingCharts = createHeadingCharts();

    // 原有控制DOM统一放入左侧区域。
    // 保留全部控制器及已有事件监听。
    const headingControls =
        document.createElement("div");

    headingControls.className =
        "heading-controls-column";

    for (const element of Array.from(
        pageState.root.children
    )) {

        headingControls.appendChild(element);

    }

    pageState.root.appendChild(
        headingControls
    );

    pageState.root.appendChild(
        headingCharts
    );

    // 默认挂载到普通底盘页面
    mountMotionLayout(
        ROUTE_CONFIG.CHASSIS
    );

    const joystick = query("#chassis-joystick");

    // 摇杆事件
    joystick.addEventListener(
        "pointerdown",
        handlePointerDown
    );

    joystick.addEventListener(
        "pointermove",
        handlePointerMove
    );

    joystick.addEventListener(
        "pointerup",
        handlePointerUp
    );

    joystick.addEventListener(
        "pointercancel",
        handlePointerCancel
    );

    joystick.addEventListener(
        "lostpointercapture",
        handlePointerCancel
    );

    // 键盘事件
    window.addEventListener(
        "keydown",
        handleKeyDown
    );

    window.addEventListener(
        "keyup",
        handleKeyUp
    );

    // 页面交互
    pageState.root.addEventListener(
        "click",
        handleClick
    );

    pageState.root.addEventListener(
        "input",
        handleInput
    );

    // MCU 业务事件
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
        () => emergencyStop("网络通信异常。")
    );

    // 页面离开保护
    let lastRoute = getState().app.currentPage;

    subscribe(state => {

        const route = state.app.currentPage;

        if (route === lastRoute) {

            return;

        }

        const previous = lastRoute;

        lastRoute = route;

        // 即使在底盘和航向页面之间切换，
        // 也必须撤销旧页面的运动控制权
        if (isSharedMotionRoute(previous)) {

            emergencyStop("已切换运动控制页面。");

        }

        if (isSharedMotionRoute(route)) {

            mountMotionLayout(route);

            requestAnimationFrame(render);

        }

    });

    // 浏览器失去焦点
    window.addEventListener("blur", () => {

        if (

            isVisible() &&

            (pageState.armed || pageState.enableRequest)

        ) {

            emergencyStop("浏览器失去焦点。");

        }

    });

    // 网页进入后台
    document.addEventListener("visibilitychange", () => {

        if (

            document.visibilityState !== "visible" &&

            (pageState.armed || pageState.enableRequest)

        ) {

            emergencyStop("网页进入后台。");

        }

    });

    // 网页关闭
    window.addEventListener("pagehide", () => {

        if (pageState.armed || pageState.enableRequest) {

            emergencyStop("底盘控制页面关闭。");

        }

    });

    // 周期性发送运动指令
    window.setInterval(

        controlLoop,

        CHASSIS_CONFIG.commandInterval

    );

    render();

    return true;

}

/*
 * DASHBOARD_REMOTE_CONTROL_V1
 * @description : 初始化系统总览共享运动控制区域
 *                不创建新的运动控制器
 * @return : true表示控制区可用
 */
export function initializeDashboardMotion() {

    if (
        !pageState.root ||
        !document.getElementById("page-dashboard")
    ) {

        return false;

    }

    if (
        getState().app.currentPage ===
        ROUTE_CONFIG.DASHBOARD
    ) {

        mountMotionLayout(
            ROUTE_CONFIG.DASHBOARD
        );

        requestAnimationFrame(render);

    }

    return true;

}
