/**
 * @description : 航向调试页面及实时曲线
 */

const HISTORY_DURATION_MS = 30000;

const MAX_HISTORY_POINTS = 600;

const MAX_SAMPLE_GAP_MS = 500;

const history = [];

let previousSampleCount = null;


// =====================================================
// 1. 页面创建
// =====================================================

/**
 * @description : 创建独立航向调试页面
 * @param container : 页面容器
 * @return : 航向调试页面 DOM
 */
export function createHeadingPage(container) {

    const existing = document.getElementById("page-heading");

    if (existing) {
        return existing;
    }

    const chassisNav = document.querySelector(
        '[data-route="chassis"]'
    )?.closest("li");

    if (!chassisNav) {
        return null;
    }

    const nav = document.createElement("li");

    nav.innerHTML = `
        <button
            type="button"
            class="sidebar-nav-item"
            data-route="heading">

            <span class="sidebar-nav-icon">
                <svg
                    width="20"
                    height="20"
                    viewBox="0 0 24 24"
                    fill="none"
                    stroke="currentColor"
                    stroke-width="1.8">

                    <circle cx="12" cy="12" r="9"/>

                    <path d="M16 8L14 14L8 16L10 10Z"/>

                    <path d="M12 1V4M12 20V23"/>

                </svg>
            </span>

            <span class="sidebar-nav-label">
                航向调试
            </span>

        </button>
    `;

    chassisNav.after(nav);

    const page = document.createElement("section");

    page.id = "page-heading";

    page.className = "page-view chassis-page heading-page";

    page.dataset.page = "heading";

    page.hidden = true;

    page.setAttribute("aria-hidden", "true");

    page.innerHTML = `
        <div class="page-header">

            <div class="page-header-info">

                <span class="page-eyebrow">
                    HEADING / PID CONTROL
                </span>

                <h2 class="page-title">
                    航向调试
                </h2>

                <p class="page-description">
                    IMU 航向反馈、外环 PID 调参及双环控制测试
                </p>

            </div>

        </div>
    `;

    container.appendChild(page);

    const stylesheet = document.createElement("link");

    stylesheet.rel = "stylesheet";

    stylesheet.href = new URL(
        "../../css/pages/heading.css",
        import.meta.url
    ).href;

    document.head.appendChild(stylesheet);

    return page;

}


// =====================================================
// 2. 曲线区块
// =====================================================

/**
 * @description : 创建航向实时曲线面板
 * @return : 曲线面板 DOM
 */
export function createHeadingCharts() {

    const panel = document.createElement("section");

    panel.className = "chassis-panel heading-chart-panel";

    panel.dataset.headingOnly = "";

    panel.hidden = true;

    panel.innerHTML = `
        <div class="chassis-section-heading">

            <h3>航向实时曲线</h3>

            <span id="heading-chart-status">
                等待有效数据
            </span>

        </div>

        <div class="heading-summary">

            <div>
                <span>累计航向</span>
                <strong id="heading-continuous-yaw">--</strong>
                <small>°</small>
            </div>

            <div>
                <span>IMU 数据年龄</span>
                <strong id="heading-data-age">--</strong>
                <small>ms</small>
            </div>

            <div>
                <span>航向误差</span>
                <strong id="heading-chart-error">--</strong>
                <small>°</small>
            </div>

        </div>

        <div class="heading-chart">

            <h4>航向跟踪</h4>

            <div class="heading-chart-legend">

                <span class="legend-actual">
                    实际航向
                </span>

                <span class="legend-target">
                    目标航向
                </span>

            </div>

            <svg
                id="heading-yaw-chart"
                viewBox="0 0 720 220"
                role="img"
                aria-label="最近30秒航向跟踪曲线">
            </svg>

        </div>

        <div class="heading-chart">

            <h4>航向补偿角速度</h4>

            <div class="heading-chart-legend">

                <span class="legend-correction">
                    PID 输出
                </span>

            </div>

            <svg
                id="heading-correction-chart"
                viewBox="0 0 720 220"
                role="img"
                aria-label="最近30秒航向PID补偿曲线">
            </svg>

        </div>

        <p class="chassis-safety-note">
            显示最近 30 秒网页遥测数据。
            曲线采用连续航向角，
            避免跨越 ±180° 时产生显示跳变。
        </p>
    `;

    return panel;

}


// =====================================================
// 3. 历史数据管理
// =====================================================

/**
 * @description : 清除航向曲线历史数据
 */
export function resetHeadingHistory() {

    history.length = 0;

    previousSampleCount = null;

}


/**
 * @description : 将角度归一化到 [-180, 180)
 * @param degrees : 输入角度
 * @return : 归一化角度
 */
function normalizeDegrees(degrees) {

    return (
        ((degrees + 180) % 360 + 360) % 360
    ) - 180;

}


/**
 * @description : 保存最新航向遥测
 * @param chassis : 底盘遥测快照
 */
export function recordHeadingSample(chassis) {

    const imu = chassis?.imu;

    const heading = chassis?.heading;

    const now = performance.now();

    const valid = (
        imu?.valid === true &&
        Number.isFinite(imu.continuous_yaw_deg) &&
        Number.isFinite(imu.yaw_deg)
    );

    if (
        valid &&
        Number.isFinite(imu.sample_count)
    ) {

        if (
            previousSampleCount !== null &&
            imu.sample_count < previousSampleCount
        ) {
            resetHeadingHistory();
        }

        previousSampleCount = imu.sample_count;

    }

    const actual = valid
        ? imu.continuous_yaw_deg
        : null;

    const active = (
        valid &&
        heading?.active === true &&
        Number.isFinite(heading.target_yaw_deg)
    );

    // 将归一化目标航向投影到当前连续角度附近
    const target = active

        ? actual + normalizeDegrees(
            heading.target_yaw_deg - imu.yaw_deg
        )

        : null;

    const correction = (
        active &&
        Number.isFinite(heading.correction_radps)
    )

        ? heading.correction_radps

        : null;

    history.push({

        time: now,

        actual,

        target,

        correction

    });

    while (
        history.length > MAX_HISTORY_POINTS ||
        (
            history.length > 0 &&
            now - history[0].time > HISTORY_DURATION_MS
        )
    ) {
        history.shift();
    }

}


// =====================================================
// 4. SVG 曲线绘制
// =====================================================

/**
 * @description : 绘制实时数据曲线
 * @param svg : SVG 容器
 * @param series : 曲线配置
 * @param unit : 纵轴单位
 * @param fixedRange : 可选固定纵轴范围
 */
function drawChart(
    svg,
    series,
    unit,
    fixedRange = null
) {

    const now = performance.now();

    const points = history.filter(
        item => now - item.time <= HISTORY_DURATION_MS
    );

    const width = 720;
    const height = 220;

    const left = 72;
    const right = 20;
    const top = 16;
    const bottom = 34;

    const plotWidth = width - left - right;

    const plotHeight = height - top - bottom;

    const values = points.flatMap(
        point => series
            .map(item => point[item.key])
            .filter(Number.isFinite)
    );

    let minimum = -1;

    let maximum = 1;

    if (fixedRange) {

        [minimum, maximum] = fixedRange;

    } else if (values.length > 0) {

        const low = Math.min(...values);

        const high = Math.max(...values);

        const padding = Math.max(
            (high - low) * 0.12,
            0.5
        );

        minimum = low - padding;

        maximum = high + padding;

    }

    const x = timestamp =>

        left + (
            1 - (now - timestamp) / HISTORY_DURATION_MS
        ) * plotWidth;

    const y = value =>

        top + (
            (maximum - value) /
            (maximum - minimum)
        ) * plotHeight;

    const digits = fixedRange ? 2 : 1;

    let markup = "";

    // -----------------------------------------
    // 4.1 纵轴网格
    // -----------------------------------------

    for (let i = 0; i <= 4; i++) {

        const row = top + plotHeight * i / 4;

        const value = maximum -
            (maximum - minimum) * i / 4;

        markup += `
            <line
                x1="${left}"
                y1="${row}"
                x2="${width-right}"
                y2="${row}"
                class="heading-grid-line"/>

            <text
                x="${left-10}"
                y="${row+4}"
                text-anchor="end"
                class="heading-axis-label">

                ${value.toFixed(digits)}

            </text>
        `;

    }

    // -----------------------------------------
    // 4.2 横轴时间
    // -----------------------------------------

    for (let i = 0; i <= 3; i++) {

        const position = left + plotWidth * i / 3;

        const seconds = -30 + i * 10;

        markup += `
            <line
                x1="${position}"
                y1="${top}"
                x2="${position}"
                y2="${height-bottom}"
                class="heading-grid-line"/>

            <text
                x="${position}"
                y="${height-10}"
                text-anchor="middle"
                class="heading-axis-label">

                ${seconds}s

            </text>
        `;

    }

    markup += `
        <text
            x="5"
            y="12"
            class="heading-axis-label">
            ${unit}
        </text>
    `;

    // -----------------------------------------
    // 4.3 实时数据曲线
    // -----------------------------------------

    for (const item of series) {

        let path = "";

        let previous = null;

        for (const point of points) {

            const value = point[item.key];

            if (!Number.isFinite(value)) {

                previous = null;

                continue;

            }

            const px = x(point.time).toFixed(2);

            const py = y(value).toFixed(2);

            const connected = (
                previous !== null &&
                point.time - previous <= MAX_SAMPLE_GAP_MS
            );

            path += `${connected ? "L" : "M"}${px},${py} `;

            previous = point.time;

        }

        markup += `
            <path
                d="${path}"
                class="${item.className}"
                fill="none"
                stroke-width="2"
                vector-effect="non-scaling-stroke"
                stroke-linejoin="round"
                stroke-linecap="round"/>
        `;

    }

    if (values.length === 0) {

        markup += `
            <text
                x="${width/2}"
                y="${height/2}"
                text-anchor="middle"
                class="heading-axis-label">

                等待有效航向数据

            </text>
        `;

    }

    svg.innerHTML = markup;

}


// =====================================================
// 5. 曲线面板渲染
// =====================================================

/**
 * @description : 刷新航向实时曲线
 * @param root : 共享控制区域
 * @param chassis : 当前底盘遥测
 */
export function renderHeadingCharts(root, chassis) {

    const query = selector => root.querySelector(selector);

    const imu = chassis?.imu;

    const heading = chassis?.heading;

    const valid = imu?.valid === true;

    const format = (value, digits = 2) =>

        Number.isFinite(value)
            ? value.toFixed(digits)
            : "--";

    query("#heading-chart-status").textContent = valid

        ? "实时采集 · 最近 30 秒"

        : "等待有效 IMU 数据";

    query("#heading-continuous-yaw").textContent =

        format(
            valid ? imu.continuous_yaw_deg : null,
            3
        );

    query("#heading-data-age").textContent =

        format(
            valid ? imu.age_ms : null,
            0
        );

    query("#heading-chart-error").textContent =

        format(
            valid && heading?.active
                ? heading.error_deg
                : null,
            3
        );

    drawChart(
        query("#heading-yaw-chart"),
        [
            {
                key: "actual",
                className: "heading-line-actual"
            },
            {
                key: "target",
                className: "heading-line-target"
            }
        ],
        "°"
    );

    drawChart(
        query("#heading-correction-chart"),
        [
            {
                key: "correction",
                className: "heading-line-correction"
            }
        ],
        "rad/s",
        [-0.5, 0.5]
    );

}