/*
 * @description : UNO Q系统日志与事件诊断页面
 */

import { post } from "../core/api.js";

const state = {
    root: null,
    session: null,
    cursor: 0,
    entries: [],
    polling: false,
    follow: true,
    selected: null,
    status: null
};

const MODULES = [
    "SYSTEM", "MCU", "MOTION", "CONTROL_SOURCE",
    "ROS2", "LIDAR", "IMU", "ODOMETRY",
    "SLAM", "NAVIGATION", "VISION", "WEBUI"
];


function q(selector) {
    return state.root.querySelector(selector);
}


function visible() {
    return state.root &&
        !state.root.hidden &&
        document.visibilityState === "visible";
}


function timestamp(value) {
    return new Date(value * 1000)
        .toLocaleString("zh-CN", {
            hour12: false
        });
}


/*
 * @description : 根据等级、模块和关键字筛选
 */
function filtered() {

    const level = q("#logs-level").value;
    const module = q("#logs-module").value;
    const keyword = q("#logs-search")
        .value.trim().toLowerCase();

    return state.entries.filter(entry =>

        (level === "ALL" || entry.level === level) &&

        (module === "ALL" || entry.module === module) &&

        JSON.stringify(entry)
            .toLowerCase().includes(keyword)

    );

}


function setText(selector, value) {
    q(selector).textContent = String(value);
}


/*
 * @description : 绘制选中日志的详细信息
 */
function renderDetail() {

    const entry = state.entries.find(
        e => e.id === state.selected
    );

    setText(
        "#logs-detail",
        entry
            ? JSON.stringify(entry, null, 2)
            : "点击日志查看完整信息"
    );

}


/*
 * @description : 更新日志列表和统计
 */
function render() {

    const rows = filtered();
    const container = q("#logs-list");

    const top = container.scrollTop;

    const fragment = document.createDocumentFragment();

    // 限制DOM数量，导出仍可使用全部缓存数据。
    for (const entry of rows.slice(-400)) {

        const row = document.createElement("button");

        row.type = "button";

        row.className = "logs-row";

        row.dataset.level = entry.level;

        row.classList.toggle(
            "is-selected",
            state.selected === entry.id
        );

        const fields = [
            timestamp(entry.timestamp),
            entry.level,
            entry.module,
            entry.message
        ];

        fields.forEach((value, index) => {

            const cell = document.createElement("span");

            cell.className = `logs-cell logs-cell-${index}`;

            cell.textContent = value;

            row.appendChild(cell);

        });

        row.onclick = () => {

            state.selected = entry.id;

            container.querySelectorAll(".is-selected")
                .forEach(el =>
                    el.classList.remove("is-selected")
                );

            row.classList.add("is-selected");

            renderDetail();

        };

        fragment.appendChild(row);

    }

    if (!rows.length) {

        const empty = document.createElement("p");

        empty.className = "logs-empty";
        empty.textContent = "暂无符合条件的日志";

        fragment.appendChild(empty);

    }

    container.replaceChildren(fragment);

    container.scrollTop = state.follow
        ? container.scrollHeight
        : top;

    setText("#logs-total", state.entries.length);

    setText(
        "#logs-info",
        state.entries.filter(
            e => e.level === "INFO"
        ).length
    );

    setText(
        "#logs-warning",
        state.entries.filter(
            e => e.level === "WARNING"
        ).length
    );

    setText(
        "#logs-error",
        state.entries.filter(
            e => ["ERROR", "CRITICAL"].includes(e.level)
        ).length
    );

    setText(
        "#logs-count",
        `显示 ${Math.min(rows.length, 400)} / ${rows.length} 条`
    );

    renderDetail();

}


/*
 * @description : 增量读取后端日志
 */
async function refresh() {

    if (!visible() || state.polling) return;

    state.polling = true;

    try {

        const result = await post(
            "/api/logs/query",
            {
                session: state.session,
                after: state.cursor
            },
            { timeout: 3000 }
        );

        if (!result?.success) {

            throw new Error("日志接口不可用");

        }

        if (result.session !== state.session) {

            state.session = result.session;
            state.cursor = 0;
            state.entries = [];
            state.selected = null;

        }

        for (const entry of result.entries) {

            if (entry.id > state.cursor) {

                state.entries.push(entry);

                state.cursor = entry.id;

            }

        }

        state.entries = state.entries.slice(-2000);

        state.status = result;

        setText("#logs-connection", "日志服务在线");

        setText(
            "#logs-storage",
            result.storage === "ready"
                ? "文件记录已启用"
                : "存储状态：" + result.storage
        );

        setText(
            "#logs-dropped",
            `队列丢弃 ${result.dropped} · `
            + `重复抑制 ${result.suppressed}`
        );

        if (visible()) render();

    } catch (error) {

        setText(
            "#logs-connection",
            "日志获取失败：" + error.message
        );

    } finally {

        state.polling = false;

    }

}


/*
 * @description : 导出当前筛选后的日志
 * @param format : txt或jsonl
 */
function exportLogs(format) {

    const rows = filtered();

    const content = rows.map(entry =>

        format === "jsonl"
            ? JSON.stringify(entry)
            : `${timestamp(entry.timestamp)} `
              + `[${entry.level}] [${entry.module}] `
              + entry.message + " "
              + JSON.stringify(entry.context)

    ).join("\n");

    const url = URL.createObjectURL(
        new Blob([content + "\n"], {
            type: "text/plain;charset=utf-8"
        })
    );

    const link = document.createElement("a");

    link.href = url;

    link.download =
        `uno-q-system-${Date.now()}.${format}`;

    document.body.appendChild(link);

    link.click();
    link.remove();

    setTimeout(() => URL.revokeObjectURL(url), 1000);

}


/*
 * @description : 初始化系统日志标签页
 */
export function initializeLogsPage() {

    if (state.root) return true;

    const nav = document.querySelector(
        '.sidebar-nav [data-route="logs"]'
    );

    const container = document.getElementById(
        "page-container"
    );

    if (!nav || !container) return false;

    let root = document.getElementById("page-logs");

    if (!root) {

        root = document.createElement("section");

        root.id = "page-logs";

        root.dataset.page = "logs";

        container.appendChild(root);

    }

    root.classList.add("page-view", "logs-page");

    root.hidden = true;

    root.innerHTML = `
        <div class="page-header">
            <div class="page-header-info">
                <span class="page-eyebrow">
                    SYSTEM / EVENT LOGGER
                </span>
                <h2 class="page-title">系统日志</h2>
                <p class="page-description">
                    机器人运行监控与故障诊断
                </p>
            </div>
            <span id="logs-connection">等待连接</span>
        </div>

        <div class="logs-metrics">
            <article class="logs-panel">
                <small>全部日志</small>
                <strong id="logs-total">0</strong>
            </article>
            <article class="logs-panel">
                <small>正常信息</small>
                <strong id="logs-info">0</strong>
            </article>
            <article class="logs-panel">
                <small>警告</small>
                <strong id="logs-warning">0</strong>
            </article>
            <article class="logs-panel">
                <small>错误</small>
                <strong id="logs-error">0</strong>
            </article>
        </div>

        <article class="logs-panel">

            <div class="logs-heading">
                <h3>实时运行日志</h3>
                <div class="logs-actions">
                    <button id="logs-follow">暂停跟随</button>
                    <button id="logs-clear">清空显示</button>
                    <button id="logs-export-txt">导出 TXT</button>
                    <button id="logs-export-jsonl">导出 JSONL</button>
                </div>
            </div>

            <div class="logs-toolbar">
                <select id="logs-level">
                    <option value="ALL">全部等级</option>
                    <option value="INFO">INFO</option>
                    <option value="WARNING">WARNING</option>
                    <option value="ERROR">ERROR</option>
                    <option value="CRITICAL">CRITICAL</option>
                </select>

                <select id="logs-module">
                    <option value="ALL">全部模块</option>
                    ${MODULES.map(module =>
                        `<option value="${module}">
                            ${module}
                        </option>`
                    ).join("")}
                </select>

                <input id="logs-search"
                       type="search"
                       placeholder="搜索日志内容...">
            </div>

            <div class="logs-table-header">
                <span>时间</span>
                <span>等级</span>
                <span>模块</span>
                <span>事件内容</span>
            </div>

            <div id="logs-list"
                 class="logs-list"></div>

            <div class="logs-footer">
                <span id="logs-count">0 条日志</span>
                <span id="logs-storage">--</span>
                <span id="logs-dropped">--</span>
            </div>

        </article>

        <article class="logs-panel">
            <h3>事件详情</h3>
            <pre id="logs-detail">
                点击日志查看完整信息
            </pre>
        </article>
    `;

    state.root = root;

    const stylesheet = document.createElement("link");

    stylesheet.rel = "stylesheet";

    stylesheet.href = new URL(
        "../../css/pages/logs.css",
        import.meta.url
    ).href;

    document.head.appendChild(stylesheet);

    for (const id of [
        "#logs-level",
        "#logs-module",
        "#logs-search"
    ]) {

        q(id).addEventListener("input", render);

    }

    q("#logs-follow").onclick = () => {

        state.follow = !state.follow;

        setText(
            "#logs-follow",
            state.follow ? "暂停跟随" : "恢复跟随"
        );

        render();

    };

    q("#logs-clear").onclick = () => {

        // 仅清空当前浏览器缓存，不删除后端历史。
        state.entries = [];

        state.selected = null;

        render();

    };

    q("#logs-export-txt").onclick =
        () => exportLogs("txt");

    q("#logs-export-jsonl").onclick =
        () => exportLogs("jsonl");

    const observer = new MutationObserver(refresh);

    observer.observe(root, {
        attributes: true,
        attributeFilter: ["hidden"]
    });

    window.setInterval(refresh, 1000);

    document.addEventListener(
        "visibilitychange",
        refresh
    );

    // 页面准备完成后，才激活原有日志入口。
    nav.removeAttribute("disabled");
    nav.removeAttribute("aria-disabled");

    return true;

}
