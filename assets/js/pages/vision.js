/*
 * @description : UNO Q实时物体识别页面
 *                视频预览、检测结果及置信度控制
 */

import { get, post } from "../core/api.js";

const state = {

    root: null,

    polling: false,

    updating: false,

    previewLoaded: false,

    thresholdInitialized: false

};

const LABELS = {

    person: "人",
    bottle: "瓶子",
    cup: "杯子",
    chair: "椅子",
    laptop: "笔记本电脑",
    "cell phone": "手机",
    keyboard: "键盘",
    mouse: "鼠标",
    book: "书本",
    backpack: "背包",
    cat: "猫",
    dog: "狗",
    car: "汽车",
    bicycle: "自行车",
    "dining table": "桌子"

};


/*
 * @description : 查询视觉页面元素
 * @param selector : CSS选择器
 * @return : 页面DOM元素
 */
function query(selector) {

    return state.root.querySelector(selector);

}


/*
 * @description : 构建官方Runner视频预览地址
 */
function previewURL() {

    const url = new URL(window.location.href);

    url.protocol = "http:";

    url.port = "4912";

    url.pathname = "/embed";

    url.search = "";

    url.hash = "";

    return url.href;

}


/*
 * @description : 根据页面可见性加载或释放视频预览
 */
function updatePreview(force = false) {

    const frame = query("#vision-preview");

    const visible =
        !state.root.hidden &&
        document.visibilityState === "visible";

    if (!visible) {

        if (state.previewLoaded) {

            frame.src = "about:blank";

            state.previewLoaded = false;

        }

        return;

    }

    if (!state.previewLoaded || force) {

        frame.src = previewURL();

        query("#vision-preview-link").href =
            previewURL();

        state.previewLoaded = true;

    }

}


/*
 * @description : 绘制实时识别目标列表
 * @param detections : 最近有效检测结果
 */
function renderDetections(detections) {

    const container = query("#vision-results");

    container.replaceChildren();

    if (!detections.length) {

        const empty = document.createElement("p");

        empty.className = "vision-muted";

        empty.textContent =
            "暂无近期有效检测结果，请将物体放入画面。";

        container.append(empty);

        return;

    }

    for (const item of detections) {

        const percent = Math.round(
            item.confidence * 100
        );

        const row = document.createElement("div");

        row.className = "vision-result";

        const heading = document.createElement("div");

        heading.className = "vision-result-heading";

        const name = document.createElement("strong");

        const translated = LABELS[item.label];

        name.textContent = translated
            ? `${translated} · ${item.label}`
            : item.label;

        const score = document.createElement("span");

        score.textContent = `${percent}%`;

        heading.append(name, score);

        const bar = document.createElement("div");

        bar.className = "vision-progress";

        const fill = document.createElement("div");

        fill.style.width =
            `${Math.max(0, Math.min(100, percent))}%`;

        bar.append(fill);

        row.append(heading, bar);

        container.append(row);

    }

}


/*
 * @description : 更新视觉模块实时状态
 */
async function refreshVision() {

    if (
        !state.root ||
        state.root.hidden ||
        document.visibilityState !== "visible" ||
        state.polling
    ) return;

    state.polling = true;

    try {

        const data = await get(
            "/api/vision/status",
            { t: Date.now() },
            { timeout: 2500 }
        );

        if (!data?.success) {

            throw new Error(
                data?.message ?? "视觉接口不可用"
            );

        }

        query("#vision-device").textContent =
            data.camera_device_node ?? "--";

        query("#vision-resolution").textContent =
            data.resolution.join(" × ");

        query("#vision-count").textContent =
            String(data.count);

        query("#vision-sequence").textContent =
            String(data.sequence);

        const badge = query("#vision-state");

        badge.dataset.phase = data.phase;

        badge.textContent = data.error
            ? "初始化异常"
            : data.phase === "detected"
                ? "已检测到物体"
                : "等待检测结果";

        query("#vision-status-text").textContent =
            data.error
            ?? (
                data.fresh
                    ? "已收到近期检测结果"
                    : "暂无近期识别回调，请检查视频预览"
            );

        if (!state.thresholdInitialized) {

            query("#vision-confidence").value =
                String(Math.round(data.confidence * 100));

            state.thresholdInitialized = true;

            updateConfidenceLabel();

        }

        renderDetections(
            data.detections ?? []
        );

    } catch (error) {

        query("#vision-state").dataset.phase =
            "error";

        query("#vision-state").textContent =
            "通信异常";

        query("#vision-status-text").textContent =
            error.message;

        query("#vision-count").textContent = "0";

        renderDetections([]);

    } finally {

        state.polling = false;

    }

}


/*
 * @description : 更新置信度滑块显示值
 */
function updateConfidenceLabel() {

    query("#vision-confidence-value").textContent =
        `${query("#vision-confidence").value}%`;

}


/*
 * @description : 请求更新模型置信度
 */
async function applyConfidence() {

    if (state.updating) return;

    const value =
        Number(query("#vision-confidence").value)
        / 100;

    state.updating = true;

    const button = query("#vision-apply");

    button.disabled = true;

    try {

        const result = await post(
            "/api/vision/confidence",
            { confidence: value },
            { timeout: 8000 }
        );

        if (!result?.success) {

            throw new Error(
                result?.message ?? "更新失败"
            );

        }

        query("#vision-feedback").textContent =
            result.message;

        await refreshVision();

    } catch (error) {

        query("#vision-feedback").textContent =
            error.message;

    } finally {

        state.updating = false;

        button.disabled = false;

    }

}


/*
 * @description : 初始化独立视觉识别页面
 * @return : true表示页面初始化成功
 */
export function initializeVisionPage() {

    if (state.root) return true;

    const container =
        document.getElementById("page-container");

    const previousNav =
        document.querySelector(
            '[data-route="navigation"]'
        )?.closest("li");

    if (!container || !previousNav) return false;

    // 创建独立侧边栏入口。
    const nav = document.createElement("li");

    nav.innerHTML = `
        <button class="sidebar-nav-item"
                type="button"
                data-route="vision">

            <span class="sidebar-nav-icon">
                <svg width="20" height="20"
                     viewBox="0 0 24 24"
                     fill="none"
                     stroke="currentColor"
                     stroke-width="1.8">
                    <rect x="3" y="5" width="18"
                          height="14" rx="3"/>
                    <circle cx="12" cy="12" r="4"/>
                    <path d="M8 5L9 3H15L16 5"/>
                </svg>
            </span>

            <span class="sidebar-nav-label">
                物体识别
            </span>

        </button>
    `;

    previousNav.after(nav);

    // 创建视觉页面。
    const section = document.createElement("section");

    section.id = "page-vision";

    section.className = "page-view vision-page";

    section.dataset.page = "vision";

    section.hidden = true;

    section.innerHTML = `
        <div class="page-header">

            <div class="page-header-info">

                <span class="page-eyebrow">
                    VISION AI
                </span>

                <h2 class="page-title">
                    物体识别
                </h2>

                <p class="page-description">
                    Real-time Video Object Detection
                </p>

            </div>

            <strong id="vision-state">
                等待检测
            </strong>

        </div>

        <div class="vision-metrics">

            <div class="vision-panel">
                <span>摄像头</span>
                <strong id="vision-device">--</strong>
            </div>

            <div class="vision-panel">
                <span>请求分辨率</span>
                <strong id="vision-resolution">--</strong>
            </div>

            <div class="vision-panel">
                <span>当前目标</span>
                <strong id="vision-count">0</strong>
            </div>

            <div class="vision-panel">
                <span>检测回调次数</span>
                <strong id="vision-sequence">0</strong>
            </div>

        </div>

        <div class="vision-layout">

            <div class="vision-panel">

                <div class="vision-heading">

                    <h3>实时物体检测</h3>

                    <button id="vision-reload">
                        刷新视频
                    </button>

                </div>

                <iframe id="vision-preview"
                        title="实时物体识别"
                        src="about:blank"
                        allow="fullscreen"
                        allowfullscreen>
                </iframe>

                <div class="vision-preview-footer">

                    <span>Arduino Edge AI Runner</span>

                    <a id="vision-preview-link"
                       target="_blank"
                       rel="noopener noreferrer">
                        独立视频窗口
                    </a>

                </div>

                <p class="vision-muted"
                   id="vision-status-text">
                    等待视觉服务
                </p>

            </div>

            <div class="vision-panel">

                <h3>实时检测结果</h3>

                <div id="vision-results">

                    <p class="vision-muted">
                        等待物体识别
                    </p>

                </div>

                <hr>

                <div class="vision-heading">

                    <h3>置信度阈值</h3>

                    <strong id="vision-confidence-value">
                        50%
                    </strong>

                </div>

                <input id="vision-confidence"
                       type="range"
                       min="10"
                       max="95"
                       step="5"
                       value="50">

                <button id="vision-apply">
                    应用置信度
                </button>

                <p id="vision-feedback"
                   class="vision-muted">
                    默认阈值50%
                </p>

                <hr>

                <h3>模型信息</h3>

                <p>Video Object Detection</p>

                <p class="vision-muted">
                    Arduino 官方默认检测模型
                </p>

            </div>

        </div>
    `;

    // VISION_LAYOUT_V2
    // 将设备信息集中放置到右侧面板。
    const metrics = section.querySelector(
        ".vision-metrics"
    );

    const rightPanel = section.querySelector(
        ".vision-layout > .vision-panel:last-child"
    );

    if (metrics && rightPanel) {

        const heading = document.createElement("h3");

        heading.textContent = "设备信息";

        rightPanel.prepend(metrics);

        rightPanel.prepend(heading);

        // 增加旋转后的实际图像尺寸。
        const output = document.createElement("div");

        output.className = "vision-panel";

        output.innerHTML = `
            <span>旋转后请求分辨率</span>
            <strong>720 × 1280</strong>
        `;

        metrics.children[1].after(output);

        const divider = document.createElement("hr");

        metrics.after(divider);

    }

    container.append(section);

    state.root = section;

    const css = document.createElement("link");

    css.rel = "stylesheet";

    css.href = new URL(
        "../../css/pages/vision.css",
        import.meta.url
    ).href;

    document.head.append(css);

    query("#vision-reload").onclick =
        () => updatePreview(true);

    query("#vision-confidence").oninput =
        updateConfidenceLabel;

    query("#vision-apply").onclick =
        applyConfidence;

    const observer = new MutationObserver(() => {

        updatePreview();

        refreshVision();

    });

    observer.observe(section, {
        attributes: true,
        attributeFilter: ["hidden"]
    });

    document.addEventListener(
        "visibilitychange",
        () => {

            updatePreview();

            refreshVision();

        }
    );

    window.setInterval(
        refreshVision,
        500
    );

    return true;

}
