/**
 * @description : 航向调试页面及实时曲线
 */

const HISTORY_DURATION_MS = 30000;

const MAX_HISTORY_POINTS = 600;

const MAX_SAMPLE_GAP_MS = 500;

const history = [];

let previousSampleCount = null;

let lastRenderedChassis = null;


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

            <div>
                <h3>航向实时曲线</h3>

                <span class="heading-follow-label">
                    滚动跟随 · 最近30秒
                </span>
            </div>

            <button
                type="button"
                class="motor-control-button"
                id="heading-clear-chart">
                清空曲线
            </button>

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

            <canvas
                id="heading-yaw-chart"
                class="pid-chart heading-canvas"
                role="img"
                aria-label="最近30秒航向曲线">
            </canvas>

        </div>

        <div class="heading-chart">

            <h4>航向补偿角速度</h4>

            <div class="heading-chart-legend">

                <span class="legend-correction">
                    PID 输出
                </span>

            </div>

            <canvas
                id="heading-correction-chart"
                class="pid-chart heading-canvas"
                role="img"
                aria-label="最近30秒航向曲线">
            </canvas>

        </div>

        <p class="chassis-safety-note">
            显示最近 30 秒网页遥测数据。
            曲线采用连续航向角，
            避免跨越 ±180° 时产生显示跳变。
        </p>
    `;

    // 清空曲线仅影响网页历史数据。
    panel.querySelector(
        "#heading-clear-chart"
    ).addEventListener("click", () => {

        resetHeadingHistory();

        renderHeadingCharts(
            panel,
            lastRenderedChassis
        );

    });

    // 浏览器尺寸变化时重新绘制Canvas。
    const observer = new ResizeObserver(() => {

        if (panel.getBoundingClientRect().width > 0) {

            renderHeadingCharts(
                panel,
                lastRenderedChassis
            );

        }

    });

    panel.querySelectorAll("canvas").forEach(
        canvas => observer.observe(canvas)
    );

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
    canvas,
    series,
    unit,
    fixedRange = null
) {

    const width = canvas.clientWidth;
    const height = canvas.clientHeight;

    if (width < 80 || height < 60) {

        return;

    }

    // 根据设备像素比适配高清屏幕。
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

    const duration = HISTORY_DURATION_MS;

    const samples = history.filter(
        sample => sample.time >= now - duration
    );

    const plot = {
        left: 58,
        right: width - 18,
        top: 16,
        bottom: height - 27
    };

    const plotWidth = plot.right - plot.left;
    const plotHeight = plot.bottom - plot.top;

    if (plotWidth <= 0 || plotHeight <= 0) {

        return;

    }

    const colors = {

        target: "#f59e0b",
        actual: "#39c5bb",
        correction: "#60a5fa",

        grid: "#303b4b",
        text: "#94a3b8"

    };

    const values = samples.flatMap(
        sample => series.map(
            item => sample[item.key]
        ).filter(Number.isFinite)
    );

    let minimum = -1;
    let maximum = 1;

    // -----------------------------------------
    // 3.1 根据实际数据调整纵轴范围
    // -----------------------------------------

    if (fixedRange) {

        // PID输出至少显示±0.5rad/s，
        // 超出该范围时自动扩大纵轴。
        const limit = Math.max(
            Math.abs(fixedRange[0]),
            Math.abs(fixedRange[1]),
            ...values.map(Math.abs)
        );

        const rounded = Math.ceil(
            limit * 10
        ) / 10;

        minimum = -rounded;
        maximum = rounded;

    } else if (values.length) {

        // 航向角使用连续角度范围，
        // 不强制将零度放在纵轴中心。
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

        plot.left +
        (timestamp - now + duration) /
        duration * plotWidth;

    const y = value =>

        plot.bottom -
        (value - minimum) /
        (maximum - minimum) * plotHeight;

    // -----------------------------------------
    // 3.2 绘制纵轴及水平网格
    // -----------------------------------------

    ctx.font = "11px monospace";
    ctx.lineWidth = 1;

    for (let i = 0; i <= 4; i++) {

        const value =
            maximum -
            (maximum - minimum) * i / 4;

        const py = y(value);

        ctx.strokeStyle = colors.grid;

        ctx.beginPath();
        ctx.moveTo(plot.left, py);
        ctx.lineTo(plot.right, py);
        ctx.stroke();

        ctx.fillStyle = colors.text;
        ctx.textAlign = "right";
        ctx.textBaseline = "middle";

        ctx.fillText(
            value.toFixed(fixedRange ? 2 : 1),
            plot.left - 6,
            py
        );

    }

    // -----------------------------------------
    // 3.3 绘制30秒时间轴
    // -----------------------------------------

    for (let i = 0; i <= 6; i++) {

        const px =
            plot.left + plotWidth * i / 6;

        const seconds =
            -(duration / 1000) * (1 - i / 6);

        ctx.strokeStyle = colors.grid;

        ctx.beginPath();
        ctx.moveTo(px, plot.top);
        ctx.lineTo(px, plot.bottom);
        ctx.stroke();

        ctx.fillStyle = colors.text;
        ctx.textAlign = "center";
        ctx.textBaseline = "top";

        ctx.fillText(
            `${seconds.toFixed(0)}s`,
            px,
            plot.bottom + 8
        );

    }

    // 限制曲线绘制区域。
    ctx.save();

    ctx.beginPath();

    ctx.rect(
        plot.left,
        plot.top,
        plotWidth,
        plotHeight
    );

    ctx.clip();

    // -----------------------------------------
    // 3.4 绘制实际航向、目标航向及PID输出
    // -----------------------------------------

    for (const item of series) {

        const key = item.key;

        ctx.strokeStyle = colors[key];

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
                sample.time - previous >
                    MAX_SAMPLE_GAP_MS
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

    if (!values.length) {

        ctx.fillStyle = colors.text;

        ctx.font = "12px sans-serif";

        ctx.textAlign = "center";

        ctx.textBaseline = "middle";

        ctx.fillText(
            "等待有效航向数据",
            (plot.left + plot.right) / 2,
            (plot.top + plot.bottom) / 2
        );

    }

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

    lastRenderedChassis = chassis;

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