/*
 * UNO Q ROS2 运动控制台
 *
 * 负责：
 * 1. ROS2 通信与控制权状态监控
 * 2. cmd_vel 接收及下发速度显示
 * 3. 显式授权与安全停车
 */

import { get, post } from "../core/api.js";


const POLL_INTERVAL = 500;

const REQUEST_TIMEOUT = 3000;


const state = {

    root: null,

    snapshot: null,

    available: false,

    polling: false,

    arming: false,

    stopping: false,

    revision: 0

};


const MODE_LABELS = {

    disabled: "未授权",

    webui: "WebUI 手动控制",

    ros2: "ROS2 控制",

    fault: "安全故障"

};


function query(selector) {

    return state.root?.querySelector(selector);

}


function text(id, value) {

    const element = query(`#${id}`);

    if (element) {

        element.textContent = value;

    }

}


function number(value, digits = 2) {

    return Number.isFinite(value)
        ? value.toFixed(digits)
        : "--";

}


function feedback(message, level = "info") {

    const element = query("#ros2-feedback");

    if (!element) return;

    element.textContent = message;

    element.dataset.level = level;

}


function metric(id, label, unit = "") {

    return `
        <div class="ros2-metric">

            <span>${label}</span>

            <div class="ros2-metric-value">

                <strong id="${id}">--</strong>

                <small>${unit}</small>

            </div>

        </div>
    `;

}


function createPanel() {

    return `
        <section
            class="chassis-panel ros2-panel"
            data-remote-only>

            <div class="chassis-panel-header">

                <div>

                    <h3>ROS2 控制管理</h3>

                    <p>ROS 2 Motion Control</p>

                </div>

                <span
                    id="ros2-link"
                    class="motor-status-badge">

                    等待连接

                </span>

            </div>

            <div class="chassis-section-heading">

                <h3>遥控方式</h3>

                <span id="control-source-label">
                    等待连接
                </span>

            </div>

            <div class="chassis-actions">

                <button type="button"
                    id="control-source-joystick"
                    class="motor-control-button">
                    无线手柄控制
                </button>

                <button type="button"
                    id="control-source-keyboard"
                    class="motor-control-button">
                    键盘 / 网页控制
                </button>

            </div>

            <p id="control-source-hint"
                class="chassis-safety-note">
                默认无线手柄模式
            </p>

            <div class="ros2-source-grid">

                <div
                    id="ros2-source-webui"
                    class="ros2-source">

                    <span>MANUAL CONTROL</span>

                    <strong>WebUI 手动控制</strong>

                    <small id="ros2-webui-state">--</small>

                </div>

                <div
                    id="ros2-source-ros"
                    class="ros2-source">

                    <span>ROS2 CONTROL</span>

                    <strong>ROS2 运动控制</strong>

                    <small id="ros2-control-state">--</small>

                </div>

            </div>

            <div class="ros2-metrics">

                ${metric(
                    "ros2-received-linear",
                    "接收线速度",
                    "mm/s"
                )}

                ${metric(
                    "ros2-received-angular",
                    "接收角速度",
                    "rad/s"
                )}

                ${metric(
                    "ros2-applied-linear",
                    "已下发线速度",
                    "mm/s"
                )}

                ${metric(
                    "ros2-applied-angular",
                    "已下发角速度",
                    "rad/s"
                )}

                ${metric(
                    "ros2-command-age",
                    "指令年龄",
                    "ms"
                )}

                ${metric(
                    "ros2-rx-count",
                    "接收消息数",
                    "frames"
                )}

                ${metric(
                    "ros2-max-linear",
                    "线速度限制",
                    "mm/s"
                )}

                ${metric(
                    "ros2-max-angular",
                    "角速度限制",
                    "rad/s"
                )}

            </div>

            <div class="ros2-status-list">

                <div>
                    <span>当前控制源</span>
                    <strong id="ros2-owner">--</strong>
                </div>

                <div>
                    <span>运动控制线程</span>
                    <strong id="ros2-worker">--</strong>
                </div>

                <div>
                    <span>零速度指令</span>
                    <strong id="ros2-zero">--</strong>
                </div>

                <div>
                    <span>授权后零速度确认</span>
                    <strong id="ros2-fresh-zero">--</strong>
                </div>

                <div>
                    <span>驱动器状态</span>
                    <strong id="ros2-driver">--</strong>
                </div>

                <div>
                    <span>通信连接代次</span>
                    <strong id="ros2-generation">--</strong>
                </div>

                <div>
                    <span>重连次数</span>
                    <strong id="ros2-reconnect">--</strong>
                </div>

                <div>
                    <span>最后状态原因</span>
                    <strong id="ros2-reason">--</strong>
                </div>

                <div>
                    <span>通信或控制故障</span>
                    <strong id="ros2-error">--</strong>
                </div>

            </div>

            <div class="ros2-auth">

                <p>

                    授权前请释放 WebUI 控制权，
                    并持续发布零速度 cmd_vel。
                    点击授权按钮即允许 ROS2 控制机器人。

                </p>

                <div
                    id="ros2-arm-readiness"
                    class="motor-command-status"
                    data-level="info"
                    aria-live="polite">

                    正在检查授权条件...

                </div>

            </div>

            <div class="chassis-actions">

                <button
                    type="button"
                    id="ros2-arm"
                    class="motor-control-button is-primary"
                    disabled>

                    授权 ROS2 控制

                </button>

                <button
                    type="button"
                    id="ros2-disarm"
                    class="motor-control-button is-danger">

                    停止并撤销授权

                </button>

            </div>

            <div
                id="ros2-feedback"
                class="motor-command-status"
                data-level="info"
                aria-live="polite">

                等待 ROS2 状态

            </div>

            <p class="ros2-notice">

                ROS2 控制独立于浏览器运行。
                切换页面或关闭浏览器不会自动撤销 ROS2 授权。
                停车请使用停止按钮或物理断电措施。

            </p>

        </section>
    `;

}


// =====================================================
// 2. 状态判断
// =====================================================

function isZeroCommand(cmd) {

    return Boolean(

        cmd &&

        Number.isFinite(cmd.linear_mmps) &&

        Number.isFinite(cmd.angular_radps) &&

        Number.isFinite(cmd.age_ms) &&

        cmd.age_ms >= 0 &&

        cmd.age_ms < 300 &&

        Math.abs(cmd.linear_mmps) <= 1e-6 &&

        Math.abs(cmd.angular_radps) <= 1e-6

    );

}


function getArmBlockedReasons() {

    const data = state.snapshot;

    if (!state.available || !data) {

        return ["无法获取机器人实时状态"];

    }

    const reasons = [];

    if (data.control_source === "joystick") {

        reasons.push("手柄模式请长按实体使能键授权");

    }

    if (state.arming) {

        reasons.push("正在申请 ROS2 控制权");

    }

    if (state.stopping) {

        reasons.push("正在撤销运动控制权");

    }

    if (data.motion?.mode === "webui") {

        reasons.push("请先释放 WebUI 手动控制权");

    } else if (data.motion?.mode === "ros2") {

        reasons.push("ROS2 已经取得控制权");

    } else if (data.motion?.mode !== "disabled") {

        reasons.push("运动控制系统尚未就绪");

    }

    if (data.motion?.fault != null) {

        reasons.push("运动控制存在安全故障");

    }

    if (data.ros2?.connected !== true) {

        reasons.push("ROS2 Bridge 未连接");

    }

    if (data.ros2_motion?.worker_running !== true) {

        reasons.push("ROS2 运动线程未运行");

    }

    if (data.driver?.ready_for_arm !== true) {

        const blocked = data.driver?.blocked_reasons;

        if (Array.isArray(blocked) && blocked.length) {

            reasons.push(...blocked);

        } else {

            reasons.push("电机驱动器未满足授权条件");

        }

    }

    if (!Number.isInteger(data.arm_epoch)) {

        reasons.push("授权代次无效，请刷新网页");

    }

    if (!isZeroCommand(data.ros2?.cmd_vel)) {

        reasons.push("请持续发布有效的零速度 cmd_vel");

    }

    return [...new Set(reasons)];

}


function canArm() {

    return getArmBlockedReasons().length === 0;

}


export function ros2BlocksManual() {

    return (

        !state.available ||

        state.snapshot?.control_source !== "keyboard" ||


        state.arming ||

        state.stopping ||

        state.snapshot?.motion?.source === "ros2" ||

        state.snapshot?.motion?.mode === "fault"

    );

}


// =====================================================
// 3. 状态渲染
// =====================================================

function render() {

    if (!state.root) return;

    const data = state.available
        ? state.snapshot
        : null;

    const source = data?.control_source;

    const joyButton = query("#control-source-joystick");
    const keyboardButton = query("#control-source-keyboard");

    const busy =
        !data || state.stopping || state.arming;

    joyButton.disabled =
        busy || source === "joystick";

    keyboardButton.disabled =
        busy || source === "keyboard";

    joyButton.classList.toggle(
        "is-primary",
        source === "joystick"
    );

    keyboardButton.classList.toggle(
        "is-primary",
        source === "keyboard"
    );

    text(
        "control-source-label",
        source === "joystick"
            ? "无线手柄"
            : source === "keyboard"
                ? "键盘 / 网页"
                : "状态未知"
    );

    text(
        "control-source-hint",
        source === "joystick"
            ? (
                data?.ros2_motion?.fresh_zero_seen
                && data?.ros2_motion?.armed
            )
                ? "手柄已授权，可以控制小车。"
                : "摇杆回中，长按使能键。"
                    + (data?.controller_arm_feedback ?? "")
            : source === "keyboard"
                ? "开启底盘使能后使用WASD或虚拟摇杆。"
                : "等待机器人状态。"
    );

    const motion = data?.motion ?? {};

    const ros = data?.ros2 ?? {};

    const executor = data?.ros2_motion ?? {};

    const driver = data?.driver ?? {};

    const cmd = ros.cmd_vel;

    const applied = executor.last_command;

    const connected = ros.connected === true;

    const link = query("#ros2-link");

    link.textContent = !data
        ? "状态未知"
        : connected
            ? "Bridge 已连接"
            : "Bridge 已断开";

    link.className =
        `motor-status-badge ${
            connected ? "is-online" : "is-offline"
        }`;

    query("#ros2-source-webui")
        .classList.toggle(
            "is-active",
            motion.source === "webui"
        );

    query("#ros2-source-ros")
        .classList.toggle(
            "is-active",
            motion.source === "ros2"
        );

    text(
        "ros2-webui-state",
        !data ? "状态未知" :
        motion.source === "webui"
            ? "当前控制源"
            : "未取得控制权"
    );

    text(
        "ros2-control-state",
        !data ? "状态未知" :
        executor.armed !== true
            ? "未授权"
            : executor.fresh_zero_seen
                ? "已授权"
                : "等待零速度确认"
    );

    text(
        "ros2-owner",
        MODE_LABELS[motion.mode] ?? "--"
    );

    text(
        "ros2-received-linear",
        number(cmd?.linear_mmps)
    );

    text(
        "ros2-received-angular",
        number(cmd?.angular_radps, 3)
    );

    text(
        "ros2-applied-linear",
        number(applied?.linear_mmps)
    );

    text(
        "ros2-applied-angular",
        number(applied?.angular_radps, 3)
    );

    text(
        "ros2-command-age",
        number(cmd?.age_ms, 1)
    );

    text(
        "ros2-rx-count",
        ros.rx_count ?? "--"
    );

    text(
        "ros2-max-linear",
        number(executor.max_linear_mmps, 0)
    );

    text(
        "ros2-max-angular",
        number(executor.max_angular_radps)
    );

    text(
        "ros2-worker",
        !data ? "--" :
        executor.worker_running ? "正常" : "未运行"
    );

    text(
        "ros2-zero",
        !data ? "--" :
        isZeroCommand(cmd)
            ? "有效零速度"
            : cmd
                ? "非零速度"
                : "无有效指令"
    );

    text(
        "ros2-fresh-zero",
        !data ? "--" :
        executor.fresh_zero_seen
            ? "已确认"
            : "未确认"
    );

    text(
        "ros2-driver",
        !driver.telemetry_fresh
            ? "状态未知"
            : driver.fault === true
                ? "驱动器故障"
                : driver.enabled === true
                    ? "已使能"
                    : driver.enabled === false
                        ? "已关闭"
                        : "状态未知"
    );

    text(
        "ros2-generation",
        ros.generation ?? "--"
    );

    text(
        "ros2-reconnect",
        ros.reconnect_count ?? "--"
    );

    text(
        "ros2-reason",
        executor.last_reason ?? "--"
    );

    text(
        "ros2-error",
        !data ? "--" :
        motion.fault ??
        ros.last_error ??
        "无"
    );

    const reasons = getArmBlockedReasons();

    const readiness = query("#ros2-arm-readiness");

    readiness.textContent = reasons.length

        ? "授权不可用：" + reasons.join("；")

        : "授权条件已满足，可以授权 ROS2 控制。";

    readiness.dataset.level = reasons.length

        ? "warning"

        : "success";

    query("#ros2-arm").disabled = reasons.length > 0;

    query("#ros2-disarm").disabled = state.stopping;

    query("#ros2-arm").textContent = state.arming
        ? "正在授权..."
        : "授权 ROS2 控制";

    query("#ros2-disarm").textContent = state.stopping
        ? "正在停止..."
        : "停止并撤销授权";

}


// =====================================================
// 4. HTTP 状态监控
// =====================================================

async function refresh() {

    if (state.polling) return;

    state.polling = true;

    const revision = state.revision;

    try {

        const response = await get(
            "/api/motion/status",
            { t: Date.now() },
            { timeout: REQUEST_TIMEOUT }
        );

        if (revision !== state.revision) return;

        if (

            response?.success !== true ||

            !response.motion ||

            !response.ros2_motion ||

            !response.ros2

        ) {

            throw new Error("无效的 ROS2 状态");

        }

        const recovering = !state.available;

        state.snapshot = response;

        state.available = true;

        if (

            recovering &&

            !state.arming &&

            !state.stopping

        ) {

            feedback(
                "ROS2 状态监控正常。",
                "success"
            );

        }

    } catch (error) {

        if (revision !== state.revision) return;

        state.available = false;

        feedback(
            "状态获取失败，机器人实际状态未知。",
            "error"
        );

    } finally {

        state.polling = false;

        render();

    }

}


// =====================================================
// 5. ROS2 授权
// =====================================================

async function arm() {

    if (!canArm()) return;

    const epoch = state.snapshot.arm_epoch;

    const revision = ++state.revision;

    state.arming = true;
    state.available = false;

    feedback("正在申请 ROS2 控制权。", "pending");

    render();

    try {

        const response = await post(

            "/api/motion/ros2/arm",

            {
                confirm: true,
                arm_epoch: epoch
            },

            { timeout: REQUEST_TIMEOUT }

        );

        if (revision !== state.revision) return;

        if (response?.success !== true) {

            feedback(
                response?.message ?? "ROS2 授权失败。",
                "error"
            );

            return;

        }

        feedback(
            "ROS2 授权成功，等待控制状态确认。",
            "success"
        );

    } catch (error) {

        if (revision === state.revision) {

            feedback(
                "授权结果未知，正在请求安全撤销。",
                "error"
            );

            // HTTP 超时不代表后端未执行授权。
            // 主动请求撤销，避免未知使能状态。

            await disarm();

        }

    } finally {

        state.arming = false;

        render();

        void refresh();

    }

}


// =====================================================
// 6. 安全停止与撤销控制权
// =====================================================

async function disarm() {

    if (state.stopping) return;

    ++state.revision;

    state.stopping = true;
    state.available = false;

    feedback(
        "正在请求停止 ROS2 并撤销控制权。",
        "pending"
    );

    render();

    try {

        const response = await post(

            "/api/motion/ros2/disarm",

            {},

            { timeout: REQUEST_TIMEOUT }

        );

        if (response?.success !== true) {

            throw new Error(
                response?.message ?? "撤销失败"
            );

        }

        feedback(
            "撤销请求已完成，请确认驱动器实际状态。",
            "success"
        );

    } catch (error) {

        feedback(
            "停车结果未确认，请检查机器人并准备断电。",
            "error"
        );

    } finally {

        state.stopping = false;

        render();

        void refresh();

    }

}


// =====================================================
// 7. 页面初始化
// =====================================================

/*
 * @description : 安全切换底盘控制源
 * @param source : joystick或keyboard
 */
async function switchControlSource(source) {

    if (state.stopping || state.arming || !state.available) {
        return;
    }

    const epoch = state.snapshot.arm_epoch;

    ++state.revision;

    state.stopping = true;
    state.available = false;

    feedback("正在停车并切换控制源。", "pending");

    render();

    try {

        const result = await post(
            "/api/motion/source",
            {
                source,
                arm_epoch: epoch
            },
            { timeout: REQUEST_TIMEOUT }
        );

        if (result?.success !== true) {

            throw new Error(
                result?.message ?? "切换失败"
            );

        }

        feedback(
            "控制源切换成功，请重新授权。",
            "success"
        );

    } catch (error) {

        feedback(
            "切换未确认：" + error.message,
            "error"
        );

    } finally {

        state.stopping = false;

        await refresh();

        render();

    }

}


export function mountROS2Panel(container) {

    if (state.root) return true;

    if (!container) return false;

    const wrapper = document.createElement("div");

    wrapper.innerHTML = createPanel();

    state.root = wrapper.firstElementChild;

    container.prepend(state.root);

    query("#control-source-joystick")
        .addEventListener(
            "click",
            () => switchControlSource("joystick")
        );

    query("#control-source-keyboard")
        .addEventListener(
            "click",
            () => switchControlSource("keyboard")
        );

    query("#ros2-arm")
        .addEventListener("click", arm);

    query("#ros2-disarm")
        .addEventListener("click", disarm);

    window.setInterval(refresh, POLL_INTERVAL);

    void refresh();

    return true;

}
