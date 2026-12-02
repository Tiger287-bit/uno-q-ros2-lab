
/*
 * @description         : Motor PID Lab 核心通信模块
 *                      : 基于 Arduino WebUI Brick 和 Socket.IO
 *                      : 负责连接管理、自动重连、消息收发及事件分发
 */


// =========================================
// 1. 导入基础模块
// =========================================

import { io } from "../../vendor/socket.io.esm.min.js";

import {
    COMMUNICATION_CONFIG
} from "../config.js";

import {
    SOCKET_STATUS,
    setSocketIOStatus,
    markSocketIOMessageReceived
} from "./store.js";


// =========================================
// 2. 通信事件定义
// =========================================

/*
 * @description         : 定义统一通信事件
 *                      : 定义应用统一通信事件接口
 */

export const SOCKET_EVENTS = Object.freeze({

    OPEN: "open",

    CLOSE: "close",

    ERROR: "error",

    MESSAGE: "message",

    RECONNECT: "reconnect"

});


// =========================================
// 3. 通信配置
// =========================================

const SOCKET_CONFIG = COMMUNICATION_CONFIG.socketio;


/*
 * @description         : 定义应用通信连接状态值
 *                      : 供上层业务模块统一使用
 */

const READY_STATE = Object.freeze({

    CONNECTING: 0,

    OPEN: 1,

    CLOSING: 2,

    CLOSED: 3

});


// =========================================
// 4. 通信运行状态
// =========================================

const socketState = {

    // Socket.IO 客户端实例
    instance: null,

    // 当前连接地址
    url: "",

    // 应用通信连接状态
    readyState: READY_STATE.CLOSED,

    // 是否主动断开
    manuallyClosed: false,

    // 当前重连次数
    reconnectAttempts: 0,

    // 当前连接任务
    pendingConnection: null

};


// 通信事件监听器
const eventListeners = new Map();


// 业务消息处理器
const messageHandlers = new Map();


// =========================================
// 5. 通信事件分发
// =========================================

/*
 * @description         : 向已注册的订阅者分发通信事件
 * @param - event       : 通信事件名称
 * @param - payload     : 事件附带数据
 * @return              : void，无返回值
 */

function emit(event, payload = null) {

    const handlers = eventListeners.get(event);

    if (!handlers) {

        return;

    }

    handlers.forEach((handler) => {

        try {

            handler(payload);

        } catch (error) {

            console.error(
                "[Socket.IO] Event handler error:",
                error
            );

        }

    });

}


// =========================================
// 6. 服务器地址处理
// =========================================

/*
 * @description         : 将服务器地址转换为 Socket.IO Origin
 * @param - url         : 用户输入的服务器地址
 * @return              : string，标准服务器 Origin
 */

function normalizeSocketURL(url) {

    if (
        typeof url !== "string" ||
        !url.trim()
    ) {

        throw new Error(
            "[Socket.IO] Server URL is empty."
        );

    }

    const parsedURL = new URL(url.trim());

    if (
        parsedURL.protocol !== "http:" &&
        parsedURL.protocol !== "https:"
    ) {

        throw new Error(
            "[Socket.IO] Unsupported server protocol."
        );

    }

    if (
        parsedURL.username ||
        parsedURL.password
    ) {

        throw new Error(
            "[Socket.IO] Server URL must not contain credentials."
        );

    }

    return parsedURL.origin;

}


// =========================================
// 7. 连接状态同步
// =========================================

/*
 * @description         : 更新内部连接状态及全局 Store
 * @param - readyState  : 连接状态值
 * @param - status      : Store 通信状态
 * @return              : void，无返回值
 */

function updateConnectionState(
    readyState,
    status
) {

    socketState.readyState = readyState;

    setSocketIOStatus(status);

}


// =========================================
// 8. 创建连接任务
// =========================================

/*
 * @description         : 创建异步连接任务
 *                      : 允许上层使用 await connectSocket()
 * @return              : Promise，连接结果
 */

function createConnectionPromise() {

    if (socketState.pendingConnection) {

        return socketState.pendingConnection.promise;

    }

    let resolveConnection;

    let rejectConnection;

    const promise = new Promise(
        (resolve, reject) => {

            resolveConnection = resolve;

            rejectConnection = reject;

        }
    );

    socketState.pendingConnection = {

        promise,

        resolve: resolveConnection,

        reject: rejectConnection

    };

    return promise;

}


// =========================================
// 9. 完成连接任务
// =========================================

/*
 * @description         : 完成当前异步连接任务
 * @param - error       : 连接错误，null 表示成功
 * @return              : void，无返回值
 */

function finishConnection(error = null) {

    const pending = socketState.pendingConnection;

    if (!pending) {

        return;

    }

    socketState.pendingConnection = null;

    if (error) {

        pending.reject(error);

    } else {

        pending.resolve(
            socketState.instance
        );

    }

}


// =========================================
// 10. 消息解析
// =========================================

/*
 * @description         : 将收到的消息转换为 JavaScript 对象
 * @param - data        : 原始消息内容
 * @return              : 解析后的消息
 */

function parseMessage(data) {

    // Socket.IO 通常直接返回 JavaScript 对象
    if (typeof data !== "string") {

        return data;

    }

    // 兼容 JSON 字符串
    try {

        return JSON.parse(data);

    } catch {

        return data;

    }

}


// =========================================
// 11. 业务消息分发
// =========================================

/*
 * @description         : 根据消息 type 字段分发业务消息
 * @param - message     : 已解析的消息对象
 * @return              : void，无返回值
 */

function dispatchMessage(message) {

    if (
        message === null ||
        typeof message !== "object" ||
        Array.isArray(message) ||
        typeof message.type !== "string"
    ) {

        return;

    }

    const handlers = messageHandlers.get(
        message.type
    );

    if (!handlers) {

        console.debug(
            `[Socket.IO] No handler for message type: ${message.type}`
        );

        return;

    }

    handlers.forEach((handler) => {

        try {

            handler(message);

        } catch (error) {

            console.error(
                "[Socket.IO] Message handler error:",
                error
            );

        }

    });

}


// =========================================
// 12. 订阅通信事件
// =========================================

/*
 * @description         : 注册通信事件监听器
 * @param - event       : 通信事件名称
 * @param - handler     : 事件处理函数
 * @return              : 取消订阅的函数
 */

export function subscribeSocketEvent(
    event,
    handler
) {

    if (!Object.values(SOCKET_EVENTS).includes(event)) {

        throw new Error(
            `[Socket.IO] Unknown event: ${event}`
        );

    }

    if (typeof handler !== "function") {

        throw new TypeError(
            "[Socket.IO] Handler must be a function."
        );

    }

    if (!eventListeners.has(event)) {

        eventListeners.set(
            event,
            new Set()
        );

    }

    const handlers = eventListeners.get(event);

    handlers.add(handler);

    return function unsubscribe() {

        handlers.delete(handler);

        if (handlers.size === 0) {

            eventListeners.delete(event);

        }

    };

}


// =========================================
// 13. 注册业务消息处理器
// =========================================

/*
 * @description         : 注册指定消息类型的业务处理函数
 * @param - type        : 消息类型
 * @param - handler     : 消息处理函数
 * @return              : 取消注册的函数
 */

export function registerMessageHandler(
    type,
    handler
) {

    if (
        typeof type !== "string" ||
        !type.trim()
    ) {

        throw new TypeError(
            "[Socket.IO] Invalid message type."
        );

    }

    if (typeof handler !== "function") {

        throw new TypeError(
            "[Socket.IO] Handler must be a function."
        );

    }

    if (!messageHandlers.has(type)) {

        messageHandlers.set(
            type,
            new Set()
        );

    }

    const handlers = messageHandlers.get(type);

    handlers.add(handler);

    return function unregister() {

        handlers.delete(handler);

        if (handlers.size === 0) {

            messageHandlers.delete(type);

        }

    };

}


// =========================================
// 14. 检查客户端实例
// =========================================

/*
 * @description         : 检查事件是否来自当前有效客户端
 *                      : 防止旧客户端事件覆盖新连接状态
 * @param - socket      : Socket.IO 客户端实例
 * @return              : bool，是否为当前实例
 */

function isCurrentSocket(socket) {

    return socketState.instance === socket;

}


// =========================================
// 15. 注册 Socket.IO 事件
// =========================================

/*
 * @description         : 注册连接、断开、重连和消息接收事件
 * @param - socket      : Socket.IO 客户端实例
 * @return              : void，无返回值
 */

function registerSocketListeners(socket) {

    // -------------------------------------
    // 15.1 连接成功
    // -------------------------------------

    socket.on("connect", () => {

        if (!isCurrentSocket(socket)) {

            return;

        }

        socketState.reconnectAttempts = 0;

        updateConnectionState(
            READY_STATE.OPEN,
            SOCKET_STATUS.CONNECTED
        );

        console.log(
            "[Socket.IO] Connected:",
            socket.id
        );

        // 通知上层 MCU Service 执行协议握手
        emit(
            SOCKET_EVENTS.OPEN,
            {
                url: socketState.url,
                sid: socket.id,
                transport: "socket.io"
            }
        );

        finishConnection();

    });


    // -------------------------------------
    // 15.2 连接异常
    // -------------------------------------

    socket.on("connect_error", (error) => {

        if (!isCurrentSocket(socket)) {

            return;

        }

        const willReconnect =
            SOCKET_CONFIG.reconnectEnabled &&
            socket.active &&
            !socketState.manuallyClosed;

        updateConnectionState(

            willReconnect
                ? READY_STATE.CONNECTING
                : READY_STATE.CLOSED,

            SOCKET_STATUS.ERROR

        );

        console.error(
            "[Socket.IO] Connection error:",
            error.message
        );

        emit(
            SOCKET_EVENTS.ERROR,
            error
        );

        finishConnection(error);

    });


    // -------------------------------------
    // 15.3 连接断开
    // -------------------------------------

    socket.on("disconnect", (reason) => {

        if (!isCurrentSocket(socket)) {

            return;

        }

        // 清除尚未发送的离线缓存
        // 防止重连后重新发送旧控制指令
        socket.sendBuffer.length = 0;

        const willReconnect =
            SOCKET_CONFIG.reconnectEnabled &&
            socket.active &&
            !socketState.manuallyClosed;

        updateConnectionState(

            willReconnect
                ? READY_STATE.CONNECTING
                : READY_STATE.CLOSED,

            SOCKET_STATUS.DISCONNECTED

        );

        console.warn(
            "[Socket.IO] Disconnected:",
            reason
        );

        emit(
            SOCKET_EVENTS.CLOSE,
            {
                reason,
                wasClean: !willReconnect,
                reconnecting: willReconnect
            }
        );

        finishConnection(
            new Error(
                `[Socket.IO] Disconnected: ${reason}`
            )
        );

    });


    // -------------------------------------
    // 15.4 接收业务消息
    // -------------------------------------

    socket.on(
        SOCKET_CONFIG.events.message,
        (data) => {

            if (!isCurrentSocket(socket)) {

                return;

            }

            // 更新 Store 最后接收时间
            markSocketIOMessageReceived();

            const message = parseMessage(data);

            // 通知 Connection Lab 等通用订阅者
            emit(
                SOCKET_EVENTS.MESSAGE,
                message
            );

            // 根据消息类型分发给业务模块
            dispatchMessage(message);

        }
    );


    // -------------------------------------
    // 15.5 自动重连
    // -------------------------------------
    // Socket.IO 重连事件由 Manager 管理

    socket.io.on("reconnect_attempt", (attempt) => {

        if (!isCurrentSocket(socket)) {

            return;

        }

        socketState.reconnectAttempts = attempt;

        updateConnectionState(
            READY_STATE.CONNECTING,
            SOCKET_STATUS.CONNECTING
        );

        console.warn(
            `[Socket.IO] Reconnection attempt: ${attempt}`
        );

        emit(
            SOCKET_EVENTS.RECONNECT,
            {
                attempt,
                url: socketState.url
            }
        );

    });


    // -------------------------------------
    // 15.6 自动重连失败
    // -------------------------------------

    socket.io.on("reconnect_failed", () => {

        if (!isCurrentSocket(socket)) {

            return;

        }

        updateConnectionState(
            READY_STATE.CLOSED,
            SOCKET_STATUS.ERROR
        );

        const error = new Error(
            "[Socket.IO] Reconnection failed."
        );

        emit(
            SOCKET_EVENTS.ERROR,
            error
        );

        finishConnection(error);

    });

}


// =========================================
// 16. 创建 Socket.IO 客户端
// =========================================

/*
 * @description         : 根据全局配置创建 Socket.IO 客户端
 * @param - url         : Socket.IO 服务器 Origin
 * @return              : Socket.IO 客户端实例
 */

function createSocket(url) {

    const socket = io(url, {

        // 官方 WebUI Brick Socket.IO 路径
        path: SOCKET_CONFIG.path,

        // 底层使用 WebSocket
        transports: [
            ...SOCKET_CONFIG.transports
        ],

        // 注册事件后再手动连接
        autoConnect: false,

        // 使用独立 Manager
        forceNew: true,

        // 启用自动重连
        reconnection:
            SOCKET_CONFIG.reconnectEnabled,

        // 最大重连次数
        reconnectionAttempts:
            SOCKET_CONFIG.reconnectAttempts,

        // 初始重连间隔
        reconnectionDelay:
            SOCKET_CONFIG.reconnectInterval,

        // 最大重连间隔
        reconnectionDelayMax:
            SOCKET_CONFIG.reconnectIntervalMax,

        // 单次连接超时
        timeout:
            SOCKET_CONFIG.connectionTimeout

    });

    return socket;

}


// =========================================
// 17. 释放旧客户端
// =========================================

/*
 * @description         : 断开旧客户端并清理所有通信监听器
 * @param - socket      : 待释放的 Socket.IO 客户端
 * @return              : void，无返回值
 */

function releaseSocket(socket) {

    if (!socket) {

        return;

    }

    // 移除客户端业务监听器
    socket.removeAllListeners();

    // 移除 Manager 重连监听器
    socket.io.off("reconnect_attempt");

    socket.io.off("reconnect_failed");

    // 清理离线发送缓存
    socket.sendBuffer.length = 0;

    // 关闭连接及自动重连任务
    socket.disconnect();

}


// =========================================
// 18. 建立 Socket.IO 连接
// =========================================

/*
 * @description         : 建立与 UNO Q WebUI Brick 的通信连接
 * @param - url         : 服务器地址
 * @return              : Promise，连接成功后返回客户端实例
 */

export function connectSocket(
    url = SOCKET_CONFIG.url
) {

    let targetURL;

    try {

        targetURL = normalizeSocketURL(url);

    } catch (error) {

        return Promise.reject(error);

    }

    const currentSocket = socketState.instance;

    // -------------------------------------
    // 已经建立连接
    // -------------------------------------

    if (currentSocket?.connected) {

        if (socketState.url === targetURL) {

            return Promise.resolve(
                currentSocket
            );

        }

        return Promise.reject(
            new Error(
                "[Socket.IO] Disconnect before changing server URL."
            )
        );

    }

    // -------------------------------------
    // 正在连接或自动重连
    // -------------------------------------

    if (
        currentSocket &&
        socketState.readyState === READY_STATE.CONNECTING
    ) {

        if (socketState.url !== targetURL) {

            return Promise.reject(
                new Error(
                    "[Socket.IO] Another connection is in progress."
                )
            );

        }

        return createConnectionPromise();

    }

    // -------------------------------------
    // 清理旧连接
    // -------------------------------------

    socketState.instance = null;

    releaseSocket(currentSocket);

    socketState.url = targetURL;

    socketState.manuallyClosed = false;

    socketState.reconnectAttempts = 0;

    updateConnectionState(
        READY_STATE.CONNECTING,
        SOCKET_STATUS.CONNECTING
    );

    // -------------------------------------
    // 创建新客户端
    // -------------------------------------

    try {

        const socket = createSocket(targetURL);

        socketState.instance = socket;

        // 连接前完成所有事件注册
        registerSocketListeners(socket);

        // 创建连接 Promise
        const promise = createConnectionPromise();

        console.log(
            "[Socket.IO] Connecting:",
            targetURL
        );

        // 正式建立连接
        try {

            socket.connect();

        } catch (error) {

            socketState.instance = null;

            releaseSocket(socket);

            updateConnectionState(
                READY_STATE.CLOSED,
                SOCKET_STATUS.ERROR
            );

            emit(
                SOCKET_EVENTS.ERROR,
                error
            );

            finishConnection(error);

        }

        return promise;

    } catch (error) {

        const failedSocket = socketState.instance;

        socketState.instance = null;

        releaseSocket(failedSocket);

        updateConnectionState(
            READY_STATE.CLOSED,
            SOCKET_STATUS.ERROR
        );

        emit(
            SOCKET_EVENTS.ERROR,
            error
        );

        return Promise.reject(error);

    }

}


// =========================================
// 19. 发送业务消息
// =========================================

/*
 * @description         : 向 Python 后端发送标准 JSON 消息
 *                      : 兼容 JavaScript 对象和 JSON 字符串
 * @param - message     : 待发送的消息
 * @return              : bool，是否成功提交发送
 */

export function sendMessage(message) {

    const socket = socketState.instance;

    // 禁止在未连接状态下发送消息
    if (
        !socket ||
        !socket.connected ||
        socketState.readyState !== READY_STATE.OPEN
    ) {

        throw new Error(
            "[Socket.IO] Cannot send message: not connected."
        );

    }

    // 检查底层传输连接
    if (socket.io.engine?.readyState !== "open") {

        throw new Error(
            "[Socket.IO] Transport is not ready."
        );

    }

    let payload = message;

    // 兼容 Connection Lab 发送 JSON 字符串
    if (typeof payload === "string") {

        payload = JSON.parse(payload);

    }

    // 应用协议要求消息为 JSON 对象
    if (
        payload === null ||
        typeof payload !== "object" ||
        Array.isArray(payload)
    ) {

        throw new TypeError(
            "[Socket.IO] Message must be a JSON object."
        );

    }

    if (
        typeof payload.type !== "string" ||
        !payload.type.trim()
    ) {

        throw new TypeError(
            "[Socket.IO] Message type is required."
        );

    }

    // 检查 JSON 序列化是否正常
    try {

        payload = JSON.parse(
            JSON.stringify(payload)
        );

    } catch (error) {

        throw new Error(
            `[Socket.IO] Message serialization failed: ${error.message}`
        );

    }

    // 禁止离线消息缓存
    socket.sendBuffer.length = 0;

    // 通过统一业务事件发送数据
    socket.emit(
        SOCKET_CONFIG.events.command,
        payload
    );

    // 如果连接在发送期间失效，
    // 清除 Socket.IO 产生的离线缓存
    if (socket.sendBuffer.length > 0) {

        socket.sendBuffer.length = 0;

        throw new Error(
            "[Socket.IO] Message was not sent."
        );

    }

    return true;

}


// =========================================
// 20. 主动断开连接
// =========================================

/*
 * @description         : 主动断开 Socket.IO 并停止自动重连
 * @param - code        : 兼容旧版调用接口的关闭代码
 * @param - reason      : 主动断开的原因
 * @return              : void，无返回值
 */

export function disconnectSocket(
    code = 1000,
    reason = "Client disconnected"
) {

    const socket = socketState.instance;

    socketState.manuallyClosed = true;

    socketState.instance = null;

    // 结束尚未完成的连接任务
    finishConnection(
        new Error(reason)
    );

    // 关闭客户端和自动重连
    releaseSocket(socket);

    socketState.reconnectAttempts = 0;

    updateConnectionState(
        READY_STATE.CLOSED,
        SOCKET_STATUS.DISCONNECTED
    );

    // 通知上层业务模块
    if (socket) {

        emit(
            SOCKET_EVENTS.CLOSE,
            {
                code,
                reason,
                wasClean: true,
                reconnecting: false
            }
        );

    }

    console.log(
        "[Socket.IO] Disconnect requested."
    );

}


// =========================================
// 21. 获取连接状态
// =========================================

/*
 * @description         : 检查当前 Socket.IO 是否已经连接
 * @return              : bool，是否处于连接状态
 */

export function isSocketConnected() {

    return (

        socketState.instance !== null &&

        socketState.instance.connected &&

        socketState.readyState === READY_STATE.OPEN

    );

}


// =========================================
// 22. 获取通信信息
// =========================================

/*
 * @description         : 获取当前通信状态及客户端相关信息
 * @return              : object，通信状态信息
 */

export function getSocketInfo() {

    const socket = socketState.instance;

    return {

        // 当前连接地址
        url: socketState.url,

        // 通信方式
        transport: "socket.io",

        // 是否已经连接
        connected: isSocketConnected(),

        // 应用通信连接状态
        readyState: socketState.readyState,

        // 当前客户端会话 ID
        sid: socket?.id ?? null,

        // 当前重连次数
        reconnectAttempts:
            socketState.reconnectAttempts,

        // 是否主动断开
        manuallyClosed:
            socketState.manuallyClosed

    };

}
