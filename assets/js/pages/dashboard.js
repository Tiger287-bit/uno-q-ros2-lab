/*
 * @description : UNO Q机器人系统总览
 *                汇总底盘、传感器及各功能模块状态
 *                仅监控数据，不参与运动控制
 */

import { get } from "../core/api.js";

const state = {
    root: null,
    fastBusy: false,
    slowBusy: false,
    generation: 0,
    data: {},
    history: []
};

const ENDPOINTS = {
    health: "/api/health",
    chassis: "/api/chassis",
    motion: "/api/motion/status",
    lidar: "/api/lidar/status",
    slam: "/api/slam/status",
    navigation: "/api/navigation/status",
    vision: "/api/vision/status"
};

const FEATURES = [
    ["chassis", "底盘遥控", "CHASSIS CONTROL", "差速底盘与手柄控制"],
    ["motor", "电机控制", "MOTOR CONTROL", "电机运行及编码器反馈"],
    ["pid", "PID 调试", "PID CONTROL", "双轮速度闭环调试"],
    ["heading", "航向调试", "HEADING CONTROL", "IMU与航向外环"],
    ["odom", "里程计", "ODOMETRY", "轮式里程计及EKF融合"],
    ["slam", "SLAM 建图", "MAPPING", "激光雷达实时建图"],
    ["navigation", "自主导航", "NAVIGATION", "地图定位与路径规划"],
    ["vision", "物体识别", "VISION AI", "实时摄像头与AI推理"],
    ["connection", "通信测试", "COMMUNICATION", "WebUI与MCU通信诊断"]
];


/*
 * @description : 判断系统总览是否处于可见状态
 * @return : true表示当前允许刷新总览数据
 */
function visible() {
    return (
        state.root &&
        !state.root.hidden &&
        document.visibilityState === "visible"
    );
}


/*
 * @description : 安全更新文本和运行状态
 * @param id : 元素ID
 * @param value : 显示内容
 * @param tone : 状态颜色类别
 */
function show(id, value, tone = "") {
    const el = state.root.querySelector(`#dash-${id}`);

    if (!el) return;

    el.textContent = value ?? "--";
    el.dataset.tone = tone;
}


/*
 * @description : 格式化有限数值
 * @param value : 原始数值
 * @param digits : 小数位数
 * @return : 格式化字符串
 */
function format(value, digits = 1) {
    return Number.isFinite(value)
        ? value.toFixed(digits)
        : "--";
}


/*
 * @description : 获取尚未过期的接口缓存
 * @param key : 接口名称
 * @param maxAge : 最大缓存时间，单位ms
 * @return : 接口数据或null
 */
function read(key, maxAge = 15000) {
    const entry = state.data[key];

    if (!entry || Date.now() - entry.at > maxAge) {
        return null;
    }

    return entry.value;
}


/*
 * @description : 读取现有只读HTTP接口
 * @param key : 接口名称
 * @param generation : 页面可见性代次
 */
async function fetchStatus(key, generation) {
    let value = null;

    try {
        const result = await get(
            ENDPOINTS[key],
            null,
            { timeout: 2000 }
        );

        if (result && typeof result === "object") {
            value = result;
        }
    } catch (error) {
        console.debug(
            `[Dashboard] ${key}:`,
            error.message
        );
    }

    if (
        generation !== state.generation ||
        !visible()
    ) return;

    state.data[key] = {
        value,
        at: Date.now()
    };
}


/*
 * @description : 渲染系统各模块实时状态
 */
function render() {
    if (!visible()) return;

    const health = read("health");
    const motion = read("motion");
    const lidar = read("lidar")?.lidar;
    const slam = read("slam");
    const navigation = read("navigation");
    const vision = read("vision");

    const chassisResponse = read("chassis", 2500);

    const chassis = chassisResponse?.success === true
        ? chassisResponse.chassis
        : null;

    const driver = motion?.driver;

    const mcuReady = health?.mcu_ready;

    const rosConnected = motion?.ros2?.connected;

    show(
        "server",
        health?.success === true
            ? "服务在线"
            : "等待服务",
        health?.success === true ? "good" : "warn"
    );

    show(
        "version",
        health?.version
            ? `v${health.version}`
            : "--"
    );

    show(
        "mcu",
        mcuReady === true
            ? "已连接"
            : mcuReady === false
                ? "未就绪"
                : "等待数据",
        mcuReady === true ? "good" : "warn"
    );

    show(
        "ros",
        rosConnected === true
            ? "已连接"
            : rosConnected === false
                ? "未连接"
                : "等待数据",
        rosConnected === true ? "good" : "warn"
    );

    // 雷达状态必须同时考虑故障及数据新鲜度。
    const lidarStreaming = (
        lidar?.status === "streaming" &&
        !lidar?.fault &&
        Number.isFinite(lidar?.last_enqueue_age_ms) &&
        lidar.last_enqueue_age_ms < 1500
    );

    show(
        "lidar",
        lidar?.fault
            ? "故障"
            : lidarStreaming
                ? "采集中"
                : lidar?.status ?? "等待数据",
        lidar?.fault
            ? "bad"
            : lidarStreaming ? "good" : "warn"
    );

    show(
        "driver",
        !driver?.telemetry_fresh
            ? "状态未知"
            : driver.fault
                ? "驱动故障"
                : driver.enabled === true
                    ? "已使能"
                    : "未使能",
        driver?.fault
            ? "bad"
            : driver?.telemetry_fresh
                ? driver.enabled ? "good" : ""
                : "warn"
    );

    show(
        "authority",
        motion?.motion?.fault
            ? "故障锁定"
            : motion?.motion?.control_acquired === true
                ? "已授权"
                : motion?.motion?.control_acquired === false
                    ? "未授权"
                    : "--",
        motion?.motion?.fault
            ? "bad"
            : motion?.motion?.control_acquired
                ? "good"
                : ""
    );

    const sourceNames = {
        joystick: "无线手柄",
        keyboard: "键盘",
        webui: "WebUI",
        ros2: "ROS 2"
    };

    const source = motion?.control_source;

    show(
        "source",
        sourceNames[source] ?? source ?? "--"
    );

    show(
        "imu",
        chassis?.imu?.valid === true
            ? "有效"
            : chassis ? "无效" : "--",
        chassis?.imu?.valid === true
            ? "good"
            : "warn"
    );

    const fused = chassis?.fused_odom;

    show(
        "ekf",
        fused?.valid === true
            ? "有效"
            : chassis ? "无效" : "--",
        fused?.valid === true ? "good" : "warn"
    );

    show(
        "slam",
        slam?.last_error
            ? "异常"
            : slam?.running
                ? "建图中"
                : slam?.manual_ready
                    ? "手动定位有效"
                    : slam?.success
                        ? "待机"
                        : "--",
        slam?.last_error
            ? "bad"
            : slam?.running || slam?.manual_ready
                ? "good"
                : ""
    );

    show(
        "navigation",
        navigation?.active === true
            ? "执行中"
            : navigation?.phase === "fault"
                ? "执行异常"
                : navigation?.success
                    ? "未执行"
                    : "--",
        navigation?.phase === "fault"
            ? "bad"
            : navigation?.active ? "good" : ""
    );

    show(
        "vision",
        vision?.error
            ? "初始化异常"
            : vision?.fresh && vision?.count > 0
                ? "已检测目标"
                : vision?.initialized
                    ? "已初始化"
                    : "--",
        vision?.error
            ? "bad"
            : vision?.initialized ? "good" : ""
    );

    // 底盘速度直接使用MCU缓存遥测。
    show(
        "linear",
        format(chassis?.actual_linear_mmps)
    );

    show(
        "angular",
        format(chassis?.actual_angular_radps, 3)
    );

    show(
        "right",
        format(chassis?.actual_right_mmps)
    );

    show(
        "left",
        format(chassis?.actual_left_mmps)
    );

    show(
        "right-target",
        format(chassis?.target_right_mmps)
    );

    show(
        "left-target",
        format(chassis?.target_left_mmps)
    );

    const odom = fused?.valid ? fused : null;

    show("x", format(odom?.x_m, 3));
    show("y", format(odom?.y_m, 3));

    show(
        "yaw",
        Number.isFinite(odom?.yaw_rad)
            ? format(odom.yaw_rad * 180 / Math.PI)
            : "--"
    );

    show(
        "lidar-bins",
        lidarStreaming
            ? lidar.latest?.valid_bins
            : "--"
    );

    show(
        "vision-count",
        vision?.initialized
            ? vision.count
            : "--"
    );

    show(
        "vision-camera",
        vision?.camera_device_node ?? "--"
    );

    show(
        "wheel-diameter",
        format(health?.wheel_diameter_mm)
    );

    show(
        "wheel-base",
        format(health?.wheel_base_mm)
    );

    show(
        "encoder",
        health?.encoder_cpr ?? "--"
    );

    const fault =
        motion?.motion?.fault ||
        lidar?.fault ||
        vision?.error ||
        slam?.last_error ||
        (
            navigation?.phase === "fault"
                ? navigation.reason
                : null
        );

    show(
        "notice",
        fault
            ? String(fault)
            : !health || !motion
                ? "部分系统状态尚未获取"
                : "当前未报告模块故障",
        fault ? "bad" : ""
    );
}


/*
 * @description : 绘制最近30秒双轮速度曲线
 *                无效数据保留断点，不伪造零速度
 */
function renderChart() {
    const now = Date.now();

    state.history = state.history.filter(
        p => now - p.at <= 30000
    );

    const values = state.history.flatMap(
        p => [p.right, p.left]
    ).filter(Number.isFinite);

    const limit = Math.max(
        100,
        Math.ceil(
            Math.max(0, ...values.map(Math.abs)) / 50
        ) * 50
    );

    function makePath(key) {
        let path = "";
        let connected = false;
        let previousAt = null;

        for (const point of state.history) {
            const value = point[key];

            if (!Number.isFinite(value)) {
                connected = false;
                previousAt = null;
                continue;
            }

            if (
                previousAt !== null &&
                point.at - previousAt > 2500
            ) {
                connected = false;
            }

            const x = 40 + (
                1 - (now - point.at) / 30000
            ) * 940;

            const y = 85 - value / limit * 65;

            path += `${connected ? "L" : "M"}`
                + `${x.toFixed(1)} ${y.toFixed(1)} `;

            connected = true;
            previousAt = point.at;
        }

        return path;
    }

    state.root.querySelector(
        "#dash-chart-right"
    ).setAttribute("d", makePath("right"));

    state.root.querySelector(
        "#dash-chart-left"
    ).setAttribute("d", makePath("left"));

    show("chart-max", `+${limit}`);
    show("chart-min", `-${limit}`);
}


/*
 * @description : 低频刷新底盘速度及融合里程计
 */
async function refreshFast() {
    if (!visible() || state.fastBusy) return;

    state.fastBusy = true;
    const generation = state.generation;

    try {
        await fetchStatus("chassis", generation);

        if (
            generation !== state.generation ||
            !visible()
        ) return;

        const result = read("chassis", 2500);

        const c = result?.success
            ? result.chassis
            : null;

        state.history.push({
            at: Date.now(),
            right: c?.actual_right_mmps ?? null,
            left: c?.actual_left_mmps ?? null
        });

        render();
        renderChart();

    } finally {
        state.fastBusy = false;
    }
}


/*
 * @description : 分批刷新各功能模块状态
 *                避免同时发起大量诊断请求
 */
async function refreshSlow() {
    if (!visible() || state.slowBusy) return;

    state.slowBusy = true;
    const generation = state.generation;

    try {
        for (const key of [
            "health",
            "motion",
            "lidar",
            "slam",
            "navigation",
            "vision"
        ]) {
            if (
                generation !== state.generation ||
                !visible()
            ) break;

            await fetchStatus(key, generation);

            if (generation === state.generation) {
                render();
            }
        }
    } finally {
        state.slowBusy = false;
    }
}


/*
 * @description : 生成系统功能快捷入口
 * @return : 静态功能入口HTML
 */
function featureLinks() {
    return FEATURES.map(([route, title, en, description]) => `
        <a class="dash-feature"
           href="#${route}"
           data-route="${route}">
            <small>${en}</small>
            <strong>${title}</strong>
            <p>${description}</p>
        </a>
    `).join("");
}


/*
 * @description : 初始化机器人系统总览
 * @return : true表示页面初始化成功
 */
export function initializeDashboardPage() {
    if (state.root) return true;

    const root = document.getElementById(
        "page-dashboard"
    );

    if (!root) return false;

    root.classList.add("dashboard-page");

    root.innerHTML = `
        <header class="page-header">
            <div class="page-header-info">
                <span class="page-eyebrow">
                    UNO Q / ROBOT CONTROL CENTER
                </span>
                <h2 class="page-title">机器人系统总览</h2>
                <p class="page-description">
                    双轮差速 · ROS 2 · SLAM · Edge AI
                </p>
            </div>

            <div class="dash-version">
                <strong id="dash-server">等待连接</strong>
                <small id="dash-version">--</small>
            </div>
        </header>

        <div class="dash-status-grid">
            <article class="dash-card dash-status">
                <small>MCU 通信</small>
                <strong id="dash-mcu">--</strong>
                <span>STM32U585</span>
            </article>

            <article class="dash-card dash-status">
                <small>ROS 2 Bridge</small>
                <strong id="dash-ros">--</strong>
                <span>ROS 2 Jazzy</span>
            </article>

            <article class="dash-card dash-status">
                <small>激光雷达</small>
                <strong id="dash-lidar">--</strong>
                <span>RPLIDAR C1</span>
            </article>

            <article class="dash-card dash-status">
                <small>电机驱动器</small>
                <strong id="dash-driver">--</strong>
                <span>AT8833CQ</span>
            </article>
        </div>

        <div class="dash-main-grid">

            <article class="dash-card">
                <div class="dash-heading">
                    <h3>底盘实时状态</h3>
                    <small>LIVE MOTION</small>
                </div>

                <div class="dash-robot-layout">
                    <div class="dash-wheel dash-left">
                        <small>M2 · 左轮</small>
                        <strong id="dash-left">--</strong>
                        <span>mm/s</span>
                        <p>目标 <b id="dash-left-target">--</b></p>
                    </div>

                    <svg class="dash-robot"
                         viewBox="0 0 210 250"
                         aria-label="双轮差速底盘示意图">

                        <rect x="46" y="35"
                              width="118" height="185"
                              rx="16"
                              fill="#263647"
                              stroke="#52677b"/>

                        <rect x="24" y="100"
                              width="30" height="76"
                              rx="7"
                              fill="#101620"
                              stroke="#39c5bb"/>

                        <rect x="156" y="100"
                              width="30" height="76"
                              rx="7"
                              fill="#101620"
                              stroke="#60a5fa"/>

                        <rect x="66" y="142"
                              width="78" height="58"
                              rx="5"
                              fill="#126d71"
                              stroke="#39c5bb"/>

                        <rect x="92" y="160"
                              width="26" height="26"
                              rx="2"
                              fill="#101620"/>

                        <circle cx="105" cy="94"
                                r="35"
                                fill="#111923"
                                stroke="#64748b"/>

                        <circle cx="105" cy="94"
                                r="24"
                                fill="#334155"/>

                        <circle cx="105" cy="94"
                                r="6"
                                fill="#39c5bb"/>

                        <rect x="90" y="29"
                              width="30" height="14"
                              rx="3"
                              fill="#0d1117"
                              stroke="#64748b"/>

                        <circle cx="105" cy="36"
                                r="5"
                                fill="#60a5fa"/>

                        <path d="M105 24V5M98 12L105 5L112 12"
                              fill="none"
                              stroke="#39c5bb"
                              stroke-width="2"/>

                        <text x="105" y="154"
                              text-anchor="middle"
                              fill="#b6ebe7"
                              font-size="9">
                            UNO Q
                        </text>

                        <text x="105" y="240"
                              text-anchor="middle"
                              fill="#94a3b8"
                              font-size="10">
                            ROBOT BASE
                        </text>
                    </svg>

                    <div class="dash-wheel dash-right">
                        <small>M1 · 右轮</small>
                        <strong id="dash-right">--</strong>
                        <span>mm/s</span>
                        <p>目标 <b id="dash-right-target">--</b></p>
                    </div>
                </div>

                <div class="dash-values">
                    <div>
                        <small>实时线速度</small>
                        <strong id="dash-linear">--</strong>
                        <span>mm/s</span>
                    </div>

                    <div>
                        <small>实时角速度</small>
                        <strong id="dash-angular">--</strong>
                        <span>rad/s</span>
                    </div>
                </div>
            </article>

            <article class="dash-card">
                <div class="dash-heading">
                    <h3>系统运行状态</h3>
                    <small>SYSTEM STATUS</small>
                </div>

                <div class="dash-info">
                    <span>运动授权</span>
                    <strong id="dash-authority">--</strong>
                </div>

                <div class="dash-info">
                    <span>ROS2控制来源</span>
                    <strong id="dash-source">--</strong>
                </div>

                <div class="dash-info">
                    <span>IMU</span>
                    <strong id="dash-imu">--</strong>
                </div>

                <div class="dash-info">
                    <span>EKF 融合里程计</span>
                    <strong id="dash-ekf">--</strong>
                </div>

                <div class="dash-info">
                    <span>SLAM 建图</span>
                    <strong id="dash-slam">--</strong>
                </div>

                <div class="dash-info">
                    <span>自主导航</span>
                    <strong id="dash-navigation">--</strong>
                </div>

                <div class="dash-info">
                    <span>视觉识别</span>
                    <strong id="dash-vision">--</strong>
                </div>
            </article>

        </div>

        <article class="dash-card">
            <div class="dash-heading">
                <h3>实时轮速曲线</h3>
                <small>30 SEC / mm/s</small>
            </div>

            <div class="dash-legend">
                <span class="dash-left">● M2 左轮</span>
                <span class="dash-right">● M1 右轮</span>
            </div>

            <svg class="dash-chart"
                 viewBox="0 0 1000 190"
                 aria-label="最近30秒双轮速度曲线">

                <g stroke="#303b4b"
                   stroke-width="1"
                   fill="none">

                    <path d="M40 20H980 M40 52.5H980
                             M40 85H980 M40 117.5H980
                             M40 150H980"/>

                    <path d="M40 20V150 M196.7 20V150
                             M353.3 20V150 M510 20V150
                             M666.7 20V150 M823.3 20V150
                             M980 20V150"/>
                </g>

                <g fill="#94a3b8" font-size="11">
                    <text x="2" y="24"
                          id="dash-chart-max">+100</text>
                    <text x="20" y="89">0</text>
                    <text x="2" y="154"
                          id="dash-chart-min">-100</text>
                    <text x="40" y="174">-30s</text>
                    <text x="496" y="174">-15s</text>
                    <text x="965" y="174">0s</text>
                </g>

                <path id="dash-chart-left"
                      stroke="#39c5bb"
                      stroke-width="2.5"
                      stroke-linejoin="round"
                      fill="none"/>

                <path id="dash-chart-right"
                      stroke="#60a5fa"
                      stroke-width="2.5"
                      stroke-linejoin="round"
                      fill="none"/>
            </svg>

            <p class="dash-muted">
                总览采样周期约1秒，精细调参请使用PID调试页面。
            </p>
        </article>

        <div class="dash-detail-grid">

            <article class="dash-card">
                <h3>融合里程计</h3>

                <div class="dash-info">
                    <span>X / m</span>
                    <strong id="dash-x">--</strong>
                </div>

                <div class="dash-info">
                    <span>Y / m</span>
                    <strong id="dash-y">--</strong>
                </div>

                <div class="dash-info">
                    <span>Yaw / °</span>
                    <strong id="dash-yaw">--</strong>
                </div>
            </article>

            <article class="dash-card">
                <h3>感知系统</h3>

                <div class="dash-info">
                    <span>雷达有效分箱</span>
                    <strong id="dash-lidar-bins">--</strong>
                </div>

                <div class="dash-info">
                    <span>视觉目标数量</span>
                    <strong id="dash-vision-count">--</strong>
                </div>

                <div class="dash-info">
                    <span>摄像头</span>
                    <strong id="dash-vision-camera">--</strong>
                </div>
            </article>

            <article class="dash-card">
                <h3>底盘硬件参数</h3>

                <div class="dash-info">
                    <span>车轮直径 / mm</span>
                    <strong id="dash-wheel-diameter">--</strong>
                </div>

                <div class="dash-info">
                    <span>轮距 / mm</span>
                    <strong id="dash-wheel-base">--</strong>
                </div>

                <div class="dash-info">
                    <span>编码器 CPR</span>
                    <strong id="dash-encoder">--</strong>
                </div>
            </article>

        </div>

        <article class="dash-card">
            <div class="dash-heading">
                <h3>功能入口</h3>
                <small>WORKSPACE</small>
            </div>

            <div class="dash-features">
                ${featureLinks()}
            </div>
        </article>

        <article class="dash-card">
            <div class="dash-heading">
                <h3>系统诊断</h3>
                <small>DIAGNOSTICS</small>
            </div>
            <p id="dash-notice"
               class="dash-muted"
               aria-live="polite">
                等待系统状态
            </p>
        </article>
    `;

    state.root = root;

    const css = document.createElement("link");

    css.rel = "stylesheet";

    css.href = new URL(
        "../../css/pages/dashboard.css",
        import.meta.url
    ).href;

    document.head.append(css);

    function onVisibilityChange() {
        state.generation += 1;

        if (!visible()) {
            state.data = {};
            state.history = [];
            return;
        }

        render();
        renderChart();

        refreshFast();
        refreshSlow();
    }

    const observer = new MutationObserver(
        onVisibilityChange
    );

    observer.observe(root, {
        attributes: true,
        attributeFilter: ["hidden"]
    });

    document.addEventListener(
        "visibilitychange",
        onVisibilityChange
    );

    window.setInterval(refreshFast, 1000);
    window.setInterval(refreshSlow, 5000);

    onVisibilityChange();

    return true;
}
