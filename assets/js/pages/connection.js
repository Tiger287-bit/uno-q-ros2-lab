
/*
 * @description         : Motor PID Lab 通信测试页面
 *                      : 基于 Socket.IO 实现连接管理、状态监控、
 *                      : JSON 消息收发及通信日志展示
 */


// =========================================
// 1. 导入基础模块
// =========================================

import {
    COMMUNICATION_CONFIG,
    MCU_STATUS
} from "../config.js";

import {
    getState,
    subscribe,
    SOCKET_STATUS
} from "../core/store.js";

import {
    SOCKET_EVENTS,
    subscribeSocketEvent,
    sendMessage,
    isSocketConnected,
    getSocketInfo
} from "../core/socket.js";

import {
    connectMCUService,
    disconnectMCUService,
    subscribeMCUEvent,
    MCU_EVENTS
} from "../services/mcu-service.js";


// =========================================
// 2. 页面配置
// =========================================

const PAGE_CONFIG = Object.freeze({

    // 最大日志记录数量
    maxLogEntries: 200,

    // 默认测试报文
    defaultMessage: JSON.stringify({

        version: COMMUNICATION_CONFIG.socketio.protocolVersion,

        type: "test",

        payload: {

            message: "Hello from Motor PID Lab",

            value: 100

        }

    }, null, 4)

});


// 兼容 socket.js 对外提供的连接状态
const READY_STATE = Object.freeze({

    CONNECTING: 0,

    OPEN: 1,

    CLOSING: 2,

    CLOSED: 3

});


// =========================================
// 3. 页面运行状态
// =========================================

const pageState = {

    // 页面是否初始化完成
    initialized: false,

    // 页面 DOM 元素集合
    elements: null,

    // 事件订阅记录
    subscriptions: [],

    // 是否正在执行连接操作
    connectPending: false,

    // 连接操作序列号
    // 用于忽略已经取消的异步连接任务
    operationId: 0

};


// =========================================
// 4. 获取页面 DOM 元素
// =========================================

/*
 * @description         : 获取通信测试页面所需的 DOM 元素
 * @return              : object，页面元素集合
 */

function getPageElements() {

    return {

        root:
            document.getElementById("page-connection"),

        urlInput:
            document.getElementById("connection-url"),

        connectButton:
            document.getElementById("connection-connect"),

        disconnectButton:
            document.getElementById("connection-disconnect"),

        socketIOStatus:
            document.getElementById("connection-socketio-status"),

        mcuStatus:
            document.getElementById("connection-mcu-status"),

        reconnectCount:
            document.getElementById("connection-reconnect-count"),

        lastReceived:
            document.getElementById("connection-last-received"),

        messageInput:
            document.getElementById("connection-json-input"),

        sendButton:
            document.getElementById("connection-send-json"),

        clearLogButton:
            document.getElementById("connection-clear-log"),

        messageLog:
            document.getElementById("connection-message-log")

    };

}


// =========================================
// 5. 检查页面 DOM
// =========================================

/*
 * @description         : 检查通信页面 DOM 是否完整
 * @param - elements    : 页面元素集合
 * @return              : bool，页面元素是否完整
 */

function validatePageElements(elements) {

    const missing = Object.entries(elements)

        .filter(([, element]) => !element)

        .map(([name]) => name);

    if (missing.length > 0) {

        console.error(
            "[Connection Page] Missing DOM elements:",
            missing
        );

        return false;

    }

    return true;

}


// =========================================
// 6. 更新状态徽标
// =========================================

/*
 * @description         : 更新状态徽标的文字及显示样式
 * @param - element     : 徽标 DOM 元素
 * @param - text        : 状态文字
 * @param - variant     : 样式类型
 * @return              : void，无返回值
 */

function setBadge(
    element,
    text,
    variant
) {

    if (!element) {

        return;

    }

    element.textContent = text;

    element.className =
        `badge badge-${variant}`;

}


// =========================================
// 7. 格式化时间
// =========================================

/*
 * @description         : 将时间戳转换为本地时间字符串
 * @param - timestamp   : 毫秒级时间戳
 * @return              : string，格式化后的时间
 */

function formatTime(timestamp) {

    if (!Number.isFinite(timestamp)) {

        return "--";

    }

    const date = new Date(timestamp);

    if (Number.isNaN(date.getTime())) {

        return "--";

    }

    return date.toLocaleTimeString(
        "zh-CN",
        {

            hour12: false,

            hour: "2-digit",

            minute: "2-digit",

            second: "2-digit"

        }
    );

}


// =========================================
// 8. 格式化通信消息
// =========================================

/*
 * @description         : 将消息转换为可读的日志字符串
 * @param - message     : 原始消息
 * @return              : string，格式化后的消息
 */

function formatMessage(message) {

    if (message instanceof Error) {

        return message.message;

    }

    if (typeof message === "string") {

        return message;

    }

    try {

        return JSON.stringify(
            message,
            null,
            4
        ) ?? String(message);

    } catch {

        return String(message);

    }

}


// =========================================
// 9. 添加通信日志
// =========================================

/*
 * @description         : 向通信日志区域添加记录
 * @param - direction   : 日志方向或事件类型
 * @param - message     : 日志说明
 * @param - payload     : 可选消息详情
 * @return              : void，无返回值
 */

function appendLog(
    direction,
    message,
    payload = null
) {

    const container =
        pageState.elements?.messageLog;

    if (!container) {

        return;

    }

    // 创建日志记录容器
    const entry =
        document.createElement("article");

    entry.className =
        "connection-log-item";

    entry.dataset.direction =
        direction;


    // 创建日志头部
    const header =
        document.createElement("div");

    header.className =
        "connection-log-header";


    // 创建日志方向标识
    const type =
        document.createElement("span");

    type.className =
        "connection-log-direction";

    const directionMap = {

        system: "SYSTEM",

        sent: "TX",

        received: "RX",

        device: "MCU",

        error: "ERROR"

    };

    type.textContent =
        directionMap[direction] ??
        direction.toUpperCase();


    // 创建日志时间
    const time =
        document.createElement("time");

    time.className =
        "connection-log-time";

    const timestamp = Date.now();

    time.dateTime =
        new Date(timestamp).toISOString();

    time.textContent =
        formatTime(timestamp);


    // 创建日志正文
    const content =
        document.createElement("div");

    content.className =
        "connection-log-message";

    content.textContent = message;


    // 组合日志头部
    header.append(
        type,
        time
    );

    entry.append(
        header,
        content
    );


    // 添加 JSON 消息详情
    if (
        payload !== null &&
        payload !== undefined
    ) {

        const details =
            document.createElement("pre");

        details.className =
            "connection-log-payload";

        details.textContent =
            formatMessage(payload);

        entry.append(details);

    }


    // 添加日志至页面
    container.append(entry);


    // 限制日志记录数量
    while (
        container.children.length >
        PAGE_CONFIG.maxLogEntries
    ) {

        container.firstElementChild.remove();

    }


    // 自动滚动至最新日志
    container.scrollTop =
        container.scrollHeight;

}


// =========================================
// 10. 更新 Socket.IO 连接状态
// =========================================

/*
 * @description         : 根据通信层和 Store 更新网络连接状态
 * @return              : void，无返回值
 */

function updateSocketStatus() {

    const elements = pageState.elements;

    if (!elements) {

        return;

    }

    const socketInfo =
        getSocketInfo();

    const connection =
        getState().connection.socketio;


    // -------------------------------------
    // 10.1 已连接
    // -------------------------------------

    if (socketInfo.connected) {

        setBadge(
            elements.socketIOStatus,
            "CONNECTED",
            "success"
        );

    }


    // -------------------------------------
    // 10.2 正在连接或自动重连
    // -------------------------------------

    else if (
        socketInfo.readyState ===
            READY_STATE.CONNECTING ||
        pageState.connectPending
    ) {

        if (
            socketInfo.reconnectAttempts > 0 ||
            connection.status === SOCKET_STATUS.ERROR
        ) {

            setBadge(
                elements.socketIOStatus,
                "RECONNECTING",
                "warning"
            );

        } else {

            setBadge(
                elements.socketIOStatus,
                "CONNECTING",
                "warning"
            );

        }

    }


    // -------------------------------------
    // 10.3 正在关闭
    // -------------------------------------

    else if (
        socketInfo.readyState ===
            READY_STATE.CLOSING
    ) {

        setBadge(
            elements.socketIOStatus,
            "DISCONNECTING",
            "warning"
        );

    }


    // -------------------------------------
    // 10.4 连接异常
    // -------------------------------------

    else if (
        connection.status === SOCKET_STATUS.ERROR &&
        !socketInfo.manuallyClosed
    ) {

        setBadge(
            elements.socketIOStatus,
            "ERROR",
            "danger"
        );

    }


    // -------------------------------------
    // 10.5 未连接
    // -------------------------------------

    else {

        setBadge(
            elements.socketIOStatus,
            "DISCONNECTED",
            "neutral"
        );

    }


    // 更新自动重连次数
    elements.reconnectCount.textContent =
        String(socketInfo.reconnectAttempts ?? 0);


    // 更新最后接收消息时间
    elements.lastReceived.textContent =
        formatTime(connection.lastMessageAt);

}


// =========================================
// 11. 更新 MCU 连接状态
// =========================================

/*
 * @description         : 根据 Store 更新 MCU 业务连接状态
 * @return              : void，无返回值
 */

function updateMCUStatus() {

    const elements = pageState.elements;

    if (!elements) {

        return;

    }

    const status =
        getState().connection.mcu.status;

    const statusMap = {

        [MCU_STATUS.CONNECTED]: [

            "MCU READY",

            "success"

        ],

        [MCU_STATUS.CONNECTING]: [

            "MCU CONNECTING",

            "warning"

        ],

        [MCU_STATUS.DISCONNECTED]: [

            "MCU DISCONNECTED",

            "neutral"

        ],

        [MCU_STATUS.ERROR]: [

            "MCU ERROR",

            "danger"

        ]

    };

    const [text, variant] =
        statusMap[status] ??
        ["MCU UNKNOWN", "neutral"];

    setBadge(
        elements.mcuStatus,
        text,
        variant
    );

}


// =========================================
// 12. 更新按钮状态
// =========================================

/*
 * @description         : 根据通信状态控制操作按钮可用性
 * @return              : void，无返回值
 */

function updateControlState() {

    const elements = pageState.elements;

    if (!elements) {

        return;

    }

    const socketInfo =
        getSocketInfo();

    const connected =
        socketInfo.connected;

    const connecting =

        pageState.connectPending ||

        socketInfo.readyState ===
            READY_STATE.CONNECTING;

    const closing =
        socketInfo.readyState ===
            READY_STATE.CLOSING;


    // 已连接、连接中或关闭中禁止重复连接
    elements.connectButton.disabled =

        connected ||

        connecting ||

        closing;


    // 连接中及自动重连期间仍允许主动断开
    elements.disconnectButton.disabled =

        !connected &&

        !connecting &&

        !closing;


    // 未连接时禁止发送 JSON
    elements.sendButton.disabled =
        !connected;


    // 连接期间禁止修改服务器地址
    elements.urlInput.disabled =

        connected ||

        connecting ||

        closing;

}


// =========================================
// 13. 刷新页面状态
// =========================================

/*
 * @description         : 统一刷新通信状态和页面操作状态
 * @return              : void，无返回值
 */

function refreshPageState() {

    updateSocketStatus();

    updateMCUStatus();

    updateControlState();

}


// =========================================
// 14. 处理 Store 状态变化
// =========================================

/*
 * @description         : 监听全局通信状态变化
 * @param - state       : 当前全局状态
 * @param - previous    : 上一次全局状态
 * @return              : void，无返回值
 */

function handleStoreChange(
    state,
    previous
) {

    // 仅在通信状态变化时刷新页面
    if (
        state.connection !==
        previous.connection
    ) {

        refreshPageState();

    }

}


// =========================================
// 15. 处理 Socket.IO 连接成功
// =========================================

/*
 * @description         : 处理网络连接建立事件
 * @param - event       : 连接事件数据
 * @return              : void，无返回值
 */

function handleSocketOpen(event) {

    pageState.connectPending = false;

    const socketInfo =
        getSocketInfo();

    // 显示实际连接地址
    pageState.elements.urlInput.value =
        socketInfo.url;

    refreshPageState();

    appendLog(
        "system",
        "Socket.IO connection established.",
        {

            url: socketInfo.url,

            sid: socketInfo.sid,

            transport: "socket.io"

        }
    );

}


// =========================================
// 16. 处理 Socket.IO 连接断开
// =========================================

/*
 * @description         : 处理网络断开事件
 * @param - event       : 连接关闭事件数据
 * @return              : void，无返回值
 */

function handleSocketClose(event) {

    pageState.connectPending = false;

    refreshPageState();

    appendLog(
        "system",
        "Socket.IO connection closed.",
        event
    );

}


// =========================================
// 17. 处理 Socket.IO 通信异常
// =========================================

/*
 * @description         : 处理网络传输异常
 * @param - error       : 网络错误对象
 * @return              : void，无返回值
 */

function handleSocketError(error) {

    refreshPageState();

    appendLog(
        "error",
        "Socket.IO transport error.",
        error?.message ?? error
    );

}


// =========================================
// 18. 处理 Socket.IO 自动重连
// =========================================

/*
 * @description         : 处理网络自动重连事件
 * @param - event       : 自动重连事件数据
 * @return              : void，无返回值
 */

function handleSocketReconnect(event) {

    refreshPageState();

    appendLog(
        "system",
        `Socket.IO reconnecting. Attempt ${event.attempt}.`,
        event
    );

}


// =========================================
// 19. 处理服务器返回消息
// =========================================

/*
 * @description         : 显示接收到的业务消息
 * @param - message     : Socket.IO 返回的消息
 * @return              : void，无返回值
 */

function handleSocketMessage(message) {

    updateSocketStatus();

    const messageType =
        message?.type ?? "unknown";

    appendLog(
        "received",
        `Received message: ${messageType}`,
        message
    );

}


// =========================================
// 20. 处理 MCU 状态变化
// =========================================

/*
 * @description         : 处理 MCU 业务连接状态变化
 * @param - event       : MCU 状态事件
 * @return              : void，无返回值
 */

function handleMCUStatus(event) {

    updateMCUStatus();

    appendLog(
        "device",
        `MCU status: ${event.status}`,
        event.details
    );

}


// =========================================
// 21. 处理 MCU 业务异常
// =========================================

/*
 * @description         : 显示 MCU 或 Python 返回的业务异常
 * @param - error       : 业务异常消息
 * @return              : void，无返回值
 */

function handleMCUError(error) {

    const message =

        error?.payload?.message ??

        error?.message ??

        "Unknown MCU service error.";

    appendLog(
        "error",
        message,
        error
    );

}


// =========================================
// 22. 处理 MCU 通信异常
// =========================================

/*
 * @description         : 处理握手超时等 MCU 服务传输异常
 * @param - error       : 通信异常对象
 * @return              : void，无返回值
 */

function handleMCUTransportError(error) {

    refreshPageState();

    // 网络层错误已经由 handleSocketError 记录
    // 此处只记录网络正常时发生的握手等业务通信异常
    if (isSocketConnected()) {

        appendLog(
            "error",
            "MCU communication error.",
            error?.message ?? error
        );

    }

}


// =========================================
// 23. 建立 Socket.IO 连接
// =========================================

/*
 * @description         : 根据用户输入地址连接 UNO Q
 * @return              : Promise，异步连接任务
 */

async function handleConnect() {

    const elements =
        pageState.elements;

    const socketInfo =
        getSocketInfo();


    // 防止重复发起连接
    if (

        socketInfo.connected ||

        pageState.connectPending ||

        socketInfo.readyState ===
            READY_STATE.CONNECTING

    ) {

        return;

    }


    // 获取用户输入地址
    const rawURL =
        elements.urlInput.value.trim();

    let url;

    try {

        // 默认使用当前网页的服务器地址
        const parsedURL = new URL(

            rawURL ||
            COMMUNICATION_CONFIG.socketio.url

        );

        // Socket.IO 使用 HTTP / HTTPS Origin
        if (

            parsedURL.protocol !== "http:" &&

            parsedURL.protocol !== "https:"

        ) {

            throw new Error(
                "Please use an HTTP or HTTPS server URL."
            );

        }

        if (
            parsedURL.username ||
            parsedURL.password
        ) {

            throw new Error(
                "Server URL must not contain credentials."
            );

        }

        url = parsedURL.origin;

    } catch (error) {

        appendLog(
            "error",
            "Invalid Socket.IO server address.",
            error.message
        );

        return;

    }


    // 生成当前连接操作序列号
    const operationId =
        ++pageState.operationId;

    pageState.connectPending = true;

    elements.urlInput.value = url;

    refreshPageState();


    appendLog(
        "system",
        "Connecting to Socket.IO server.",
        {
            url,

            path:
                COMMUNICATION_CONFIG.socketio.path
        }
    );


    try {

        // MCU Service 自动完成 hello 协议握手
        await connectMCUService(url);

    } catch (error) {

        // 已经主动取消的连接任务不再处理
        if (
            operationId !==
            pageState.operationId
        ) {

            return;

        }

        appendLog(
            "error",
            "Connection attempt failed.",
            error.message
        );

        const currentInfo =
            getSocketInfo();

        // 如果通信层仍在自动重连，则提示用户
        if (
            currentInfo.readyState ===
                READY_STATE.CONNECTING
        ) {

            appendLog(
                "system",
                "Automatic reconnection is active."
            );

        }

    } finally {

        // 只刷新当前仍然有效的连接操作
        if (
            operationId ===
            pageState.operationId
        ) {

            pageState.connectPending = false;

            refreshPageState();

        }

    }

}


// =========================================
// 24. 主动断开连接
// =========================================

/*
 * @description         : 主动断开 Socket.IO 并取消重连
 * @return              : void，无返回值
 */

function handleDisconnect() {

    // 使之前的异步连接任务失效
    pageState.operationId++;

    pageState.connectPending = false;

    try {

        disconnectMCUService();

        appendLog(
            "system",
            "Manual disconnect requested."
        );

    } catch (error) {

        appendLog(
            "error",
            "Failed to disconnect.",
            error.message
        );

    } finally {

        refreshPageState();

    }

}


// =========================================
// 25. 发送 JSON 消息
// =========================================

/*
 * @description         : 校验并发送用户输入的 JSON 消息
 * @return              : void，无返回值
 */

function handleSendJSON() {

    // 检查网络连接状态
    if (!isSocketConnected()) {

        appendLog(
            "error",
            "Socket.IO is not connected."
        );

        return;

    }


    // 获取 JSON 输入框内容
    const rawMessage =

        pageState.elements.messageInput

            .value.trim();


    if (!rawMessage) {

        appendLog(
            "error",
            "JSON message cannot be empty."
        );

        return;

    }


    let message;

    try {

        // 解析 JSON
        message = JSON.parse(rawMessage);


        // 检查是否为 JSON 对象
        if (

            message === null ||

            typeof message !== "object" ||

            Array.isArray(message)

        ) {

            throw new TypeError(
                "Message must be a JSON object."
            );

        }


        // 检查业务消息类型
        if (

            typeof message.type !== "string" ||

            !message.type.trim()

        ) {

            throw new TypeError(
                "Message type is required."
            );

        }

    } catch (error) {

        appendLog(
            "error",
            "Invalid JSON message.",
            error.message
        );

        return;

    }


    // 自动补充协议版本
    if (!Object.hasOwn(message, "version")) {

        message.version =
            COMMUNICATION_CONFIG.socketio.protocolVersion;

    }


    // 自动补充发送时间戳
    if (!Object.hasOwn(message, "timestamp")) {

        message.timestamp = Date.now();

    }


    // 正式发送业务消息
    try {

        sendMessage(message);

        appendLog(
            "sent",
            `Sent message: ${message.type}`,
            message
        );

    } catch (error) {

        appendLog(
            "error",
            "Failed to send JSON message.",
            error.message
        );

        refreshPageState();

    }

}


// =========================================
// 26. 清空通信日志
// =========================================

/*
 * @description         : 清空页面通信日志区域
 * @return              : void，无返回值
 */

function handleClearLog() {

    pageState.elements.messageLog
        .replaceChildren();

    appendLog(
        "system",
        "Communication log cleared."
    );

}


// =========================================
// 27. 初始化页面输入框
// =========================================

/*
 * @description         : 初始化服务器地址和默认 JSON 测试报文
 * @return              : void，无返回值
 */

function initializeInputs() {

    const elements =
        pageState.elements;


    // 使用 Socket.IO 服务器地址
    elements.urlInput.value =
        COMMUNICATION_CONFIG.socketio.url;


    // 更新输入框提示
    elements.urlInput.placeholder =
        "http://192.168.1.100:7000";


    // 初始化 JSON 测试消息
    if (
        !elements.messageInput.value.trim()
    ) {

        elements.messageInput.value =
            PAGE_CONFIG.defaultMessage;

    }

}


// =========================================
// 28. 初始化 Socket.IO 事件监听
// =========================================

/*
 * @description         : 注册底层网络通信事件
 * @return              : void，无返回值
 */

function initializeSocketListeners() {

    pageState.subscriptions.push(

        subscribeSocketEvent(
            SOCKET_EVENTS.OPEN,
            handleSocketOpen
        ),

        subscribeSocketEvent(
            SOCKET_EVENTS.CLOSE,
            handleSocketClose
        ),

        subscribeSocketEvent(
            SOCKET_EVENTS.ERROR,
            handleSocketError
        ),

        subscribeSocketEvent(
            SOCKET_EVENTS.RECONNECT,
            handleSocketReconnect
        ),

        subscribeSocketEvent(
            SOCKET_EVENTS.MESSAGE,
            handleSocketMessage
        )

    );

}


// =========================================
// 29. 初始化 MCU 事件监听
// =========================================

/*
 * @description         : 注册 MCU 业务通信事件
 * @return              : void，无返回值
 */

function initializeMCUListeners() {

    pageState.subscriptions.push(

        subscribeMCUEvent(
            MCU_EVENTS.STATUS,
            handleMCUStatus
        ),

        subscribeMCUEvent(
            MCU_EVENTS.ERROR,
            handleMCUError
        ),

        subscribeMCUEvent(
            MCU_EVENTS.TRANSPORT_ERROR,
            handleMCUTransportError
        )

    );

}


// =========================================
// 30. 初始化 Store 状态订阅
// =========================================

/*
 * @description         : 注册全局状态变化监听
 * @return              : void，无返回值
 */

function initializeStoreListener() {

    pageState.subscriptions.push(

        subscribe(
            handleStoreChange
        )

    );

}


// =========================================
// 31. 初始化页面操作事件
// =========================================

/*
 * @description         : 注册页面按钮及输入框事件
 * @return              : void，无返回值
 */

function initializePageEvents() {

    const elements =
        pageState.elements;


    // 建立连接
    elements.connectButton.addEventListener(

        "click",

        handleConnect

    );


    // 断开连接
    elements.disconnectButton.addEventListener(

        "click",

        handleDisconnect

    );


    // 发送 JSON
    elements.sendButton.addEventListener(

        "click",

        handleSendJSON

    );


    // 清空日志
    elements.clearLogButton.addEventListener(

        "click",

        handleClearLog

    );


    // 支持服务器地址输入框回车连接
    elements.urlInput.addEventListener(

        "keydown",

        (event) => {

            if (
                event.key === "Enter" &&
                !elements.connectButton.disabled
            ) {

                event.preventDefault();

                handleConnect();

            }

        }

    );


    // 支持 Ctrl + Enter 发送 JSON
    elements.messageInput.addEventListener(

        "keydown",

        (event) => {

            if (

                event.ctrlKey &&

                event.key === "Enter" &&

                !elements.sendButton.disabled

            ) {

                event.preventDefault();

                handleSendJSON();

            }

        }

    );

}


// =========================================
// 32. 初始化 Connection Lab 页面
// =========================================

/*
 * @description         : 初始化通信测试页面
 * @return              : bool，是否初始化成功
 */

export function initializeConnectionPage() {

    // 防止重复初始化
    if (pageState.initialized) {

        return true;

    }


    // 获取并检查页面元素
    const elements =
        getPageElements();

    if (!validatePageElements(elements)) {

        console.error(
            "[Connection Page] Initialization failed."
        );

        return false;

    }

    pageState.elements = elements;


    // 初始化页面输入框
    initializeInputs();


    // 初始化 Socket.IO 事件
    initializeSocketListeners();


    // 初始化 MCU 业务事件
    initializeMCUListeners();


    // 初始化全局状态订阅
    initializeStoreListener();


    // 初始化页面操作事件
    initializePageEvents();


    // 同步当前通信状态
    refreshPageState();


    // 标记页面初始化完成
    pageState.initialized = true;


    // 添加初始日志
    appendLog(
        "system",
        "Connection Lab initialized.",
        {

            transport: "socket.io",

            url:
                COMMUNICATION_CONFIG.socketio.url,

            path:
                COMMUNICATION_CONFIG.socketio.path

        }
    );


    console.log(
        "[Connection Page] Initialized successfully."
    );

    return true;

}
