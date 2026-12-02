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

                <label for="ros2-token">

                    ROS2 授权令牌

                </label>

                <input
                    id="ros2-token"
                    type="password"
                    autocomplete="off"
                    spellcheck="false"
                    placeholder="请输入终端获取的授权令牌">

                <p>

                    授权前请释放 WebUI 控制权，
                    并持续发布零速度 cmd_vel。

                </p>

                <label class="ros2-confirm">

                    <input
                        id="ros2-confirm"
                        type="checkbox">

                    已确认机器人周围安全，
                    允许 ROS2 节点控制机器人运动。

                </label>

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


function canArm() {

    const data = state.snapshot;

    return Boolean(

        state.available &&

        !state.arming &&

        !state.stopping &&

        data?.motion?.mode === "disabled" &&

        data?.motion?.fault == null &&

        data?.ros2?.connected === true &&

        data?.ros2_motion?.worker_running === true &&

        data?.driver?.ready_for_arm === true &&

        Number.isInteger(data?.arm_epoch) &&

        isZeroCommand(data?.ros2?.cmd_vel) &&

        query("#ros2-token")?.value.trim() &&

        query("#ros2-confirm")?.checked

    );

}


export function ros2BlocksManual() {

    return (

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

    query("#ros2-arm").disabled = !canArm();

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

    const token = query("#ros2-token").value.trim();

    const epoch = state.snapshot.arm_epoch;

    const revision = ++state.revision;

    state.arming = true;

    query("#ros2-token").value = "";

    query("#ros2-confirm").checked = false;

    feedback("正在申请 ROS2 控制权。", "pending");

    render();

    try {

        const response = await post(

            "/api/motion/ros2/arm",

            {
                confirm: true,
                token,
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

    query("#ros2-token").value = "";

    query("#ros2-confirm").checked = false;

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

export function mountROS2Panel(container) {

    if (state.root) return true;

    if (!container) return false;

    const wrapper = document.createElement("div");

    wrapper.innerHTML = createPanel();

    state.root = wrapper.firstElementChild;

    container.prepend(state.root);

    query("#ros2-arm")
        .addEventListener("click", arm);

    query("#ros2-disarm")
        .addEventListener("click", disarm);

    query("#ros2-token")
        .addEventListener("input", render);

    query("#ros2-confirm")
        .addEventListener("change", render);

    window.setInterval(refresh, POLL_INTERVAL);

    void refresh();

    return true;

}
