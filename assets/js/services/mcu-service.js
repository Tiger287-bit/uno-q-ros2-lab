
/*
 * @description         : Motor PID Lab MCU 业务通信服务
 *                      : 基于 Socket.IO 通信层实现 MCU 业务协议
 *                      : 负责协议握手、设备状态、指令及遥测数据管理
 */


// =========================================
// 1. 导入基础模块
// =========================================

import {
    COMMUNICATION_CONFIG,
    MCU_STATUS,
    MOTOR_CONFIG,
    PWM_CONFIG
} from "../config.js";

import {
    getState,
    setMCUStatus,
    setMotorTelemetry,
    setMCUHeartbeat
} from "../core/store.js";

import {
    connectSocket,
    disconnectSocket,
    sendMessage,
    isSocketConnected,
    getSocketInfo,
    subscribeSocketEvent,
    registerMessageHandler,
    SOCKET_EVENTS
} from "../core/socket.js";


// =========================================
// 2. MCU 通信协议配置
// =========================================

export const MCU_PROTOCOL_VERSION =
    COMMUNICATION_CONFIG.socketio.protocolVersion;


const MCU_SERVICE_CONFIG = Object.freeze({

    // 客户端名称
    clientName: "motor-pid-lab",

    // 协议握手超时时间，单位 ms
    handshakeTimeout: 5000

});


// =========================================
// 3. MCU 业务事件定义
// =========================================

export const MCU_EVENTS = Object.freeze({

    // MCU 状态变化
    STATUS: "status",

    // 实时遥测数据
    TELEMETRY: "telemetry",

    // 指令确认
    ACK: "ack",

    // 设备业务异常
    ERROR: "error",

    // 网络传输异常
    TRANSPORT_ERROR: "transport_error"

});


// =========================================
// 4. MCU 服务运行状态
// =========================================

const serviceState = {

    // 是否已经初始化
    initialized: false,

    // 请求序列号
    requestSequence: 0,

    // 协议握手定时器
    handshakeTimer: null,

    // 是否正在等待握手响应
    awaitingHandshake: false,

    // 事件订阅记录
    subscriptions: []

};


// MCU 业务事件监听器
const eventListeners = new Map();


// =========================================
// 5. MCU 事件分发
// =========================================

/*
 * @description         : 向所有订阅者分发 MCU 业务事件
 * @param - event       : 业务事件名称
 * @param - payload     : 事件附带数据
 * @return              : void，无返回值
 */

function emitMCUEvent(event, payload = null) {

    const handlers = eventListeners.get(event);

    if (!handlers) {

        return;

    }

    handlers.forEach((handler) => {

        try {

            handler(payload);

        } catch (error) {

            console.error(
                "[MCU Service] Event handler error:",
                error
            );

        }

    });

}


// =========================================
// 6. 生成请求 ID
// =========================================

/*
 * @description         : 生成当前客户端会话中的唯一请求 ID
 * @return              : string，请求标识符
 */

function generateRequestId() {

    serviceState.requestSequence++;

    const sid = getSocketInfo().sid ?? "unknown";

    return [

        "mcu",

        sid,

        Date.now(),

        serviceState.requestSequence

    ].join("-");

}


// =========================================
// 7. 验证电机编号
// =========================================

/*
 * @description         : 检查电机编号是否合法
 * @param - motorId     : 电机编号 M1 或 M2
 * @return              : void，无效时抛出异常
 */

function validateMotorId(motorId) {

    if (
        !Object.prototype.hasOwnProperty.call(
            MOTOR_CONFIG,
            motorId
        )
    ) {

        throw new Error(
            `[MCU Service] Invalid motor ID: ${motorId}`
        );

    }

}


// =========================================
// 8. 更新 MCU 状态
// =========================================

/*
 * @description         : 更新 Store 中的 MCU 状态并通知订阅者
 * @param - status      : MCU 当前连接状态
 * @param - details     : 可选状态详情
 * @return              : void，无返回值
 */

function updateMCUStatus(status, details = null) {

    setMCUStatus(status);

    emitMCUEvent(
        MCU_EVENTS.STATUS,
        {

            status,

            details,

            timestamp: Date.now()

        }
    );

}


// =========================================
// 9. 检查消息协议版本
// =========================================

/*
 * @description         : 验证服务器返回的业务消息
 * @param - message     : 接收到的业务消息
 * @return              : bool，消息是否合法
 */

function validateMessage(message) {

    if (
        message === null ||
        typeof message !== "object" ||
        Array.isArray(message)
    ) {

        console.warn(
            "[MCU Service] Invalid message:",
            message
        );

        return false;

    }

    if (
        message.version !== MCU_PROTOCOL_VERSION
    ) {

        console.warn(
            "[MCU Service] Protocol version mismatch:",
            message.version
        );

        return false;

    }

    if (
        typeof message.type !== "string" ||
        !message.type.trim()
    ) {

        console.warn(
            "[MCU Service] Invalid message type."
        );

        return false;

    }

    return true;

}


// =========================================
// 10. 检查 MCU 是否就绪
// =========================================

/*
 * @description         : 检查网络连接和 MCU 业务连接状态
 * @return              : bool，MCU 是否就绪
 */

function isMCUReady() {

    return (

        isSocketConnected() &&

        getState().connection.mcu.status ===
            MCU_STATUS.CONNECTED

    );

}


// =========================================
// 11. 清理协议握手定时器
// =========================================

/*
 * @description         : 清理等待 MCU 状态响应的定时器
 * @return              : void，无返回值
 */

function clearHandshakeTimer() {

    if (serviceState.handshakeTimer !== null) {

        clearTimeout(
            serviceState.handshakeTimer
        );

        serviceState.handshakeTimer = null;

    }

    serviceState.awaitingHandshake = false;

}


// =========================================
// 12. 启动协议握手定时器
// =========================================

/*
 * @description         : 启动协议握手超时检测
 * @return              : void，无返回值
 */

function startHandshakeTimer() {

    clearHandshakeTimer();

    serviceState.awaitingHandshake = true;

    serviceState.handshakeTimer = setTimeout(() => {

        serviceState.handshakeTimer = null;

        serviceState.awaitingHandshake = false;

        if (!isSocketConnected()) {

            updateMCUStatus(
                MCU_STATUS.DISCONNECTED
            );

            return;

        }

        const error = new Error(
            "[MCU Service] Handshake timeout."
        );

        updateMCUStatus(
            MCU_STATUS.ERROR,
            {
                message: error.message
            }
        );

        emitMCUEvent(
            MCU_EVENTS.TRANSPORT_ERROR,
            error
        );

        console.error(error.message);

    }, MCU_SERVICE_CONFIG.handshakeTimeout);

}


// =========================================
// 13. 发送协议握手
// =========================================

/*
 * @description         : 向 Python 服务端发送 hello 握手报文
 * @return              : void，无返回值
 */

function sendHandshake() {

    if (!isSocketConnected()) {

        throw new Error(
            "[MCU Service] Socket.IO is not connected."
        );

    }

    // 创建握手消息
    const message = {

        version: MCU_PROTOCOL_VERSION,

        type: "hello",

        client: MCU_SERVICE_CONFIG.clientName,

        timestamp: Date.now()

    };

    // MCU 状态进入连接中
    updateMCUStatus(
        MCU_STATUS.CONNECTING
    );

    // 等待服务器返回 device.status
    startHandshakeTimer();

    try {

        sendMessage(message);

        console.log(
            "[MCU Service] Handshake sent."
        );

    } catch (error) {

        clearHandshakeTimer();

        throw error;

    }

}


// =========================================
// 14. 发送 MCU 业务指令
// =========================================

/*
 * @description         : 封装并发送标准 MCU 控制指令
 * @param - command     : 指令名称
 * @param - payload     : 指令参数
 * @return              : string，指令请求 ID
 */

export function sendMCUCommand(
    command,
    payload = {}
) {

    // 检查 Socket.IO 连接
    if (!isSocketConnected()) {

        throw new Error(
            "[MCU Service] Socket.IO is not connected."
        );

    }

    // 验证指令名称
    if (
        typeof command !== "string" ||
        !command.trim()
    ) {

        throw new TypeError(
            "[MCU Service] Invalid command."
        );

    }

    // 验证指令负载
    if (
        payload === null ||
        typeof payload !== "object" ||
        Array.isArray(payload)
    ) {

        throw new TypeError(
            "[MCU Service] Invalid command payload."
        );

    }

    // 停机指令允许在网络连接正常时尝试发送
    const isStopCommand = [

        "motor.stop",

        "motor.stop_all"

    ].includes(command);

    // 其他业务指令必须等待 MCU 就绪
    if (!isStopCommand && !isMCUReady()) {

        throw new Error(
            "[MCU Service] MCU is not ready."
        );

    }

    const requestId = generateRequestId();

    // 创建标准指令报文
    const message = {

        version: MCU_PROTOCOL_VERSION,

        type: "command",

        request_id: requestId,

        command,

        payload,

        timestamp: Date.now()

    };

    // 通过底层 Socket.IO 通信模块发送
    sendMessage(message);

    console.debug(
        "[MCU Service] Command sent:",
        message
    );

    return requestId;

}


// =========================================
// 15. 设置电机 PWM
// =========================================

/*
 * @description         : 设置指定电机的 PWM 输出及旋转方向
 * @param - motorId     : 电机编号 M1 或 M2
 * @param - pwm         : PWM 输出值，范围 0~255
 * @param - direction   : forward 或 reverse
 * @return              : string，指令请求 ID
 */

export function sendMotorPWM(
    motorId,
    pwm,
    direction
) {

    validateMotorId(motorId);

    // 验证 PWM 参数
    if (
        !Number.isInteger(pwm) ||
        pwm < PWM_CONFIG.min ||
        pwm > PWM_CONFIG.max
    ) {

        throw new RangeError(
            "[MCU Service] PWM must be between 0 and 255."
        );

    }

    // PWM 为 0 时使用停止指令
    if (pwm === 0) {

        return stopMotor(motorId);

    }

    // 检查电机运行方向
    if (
        !["forward", "reverse"].includes(direction)
    ) {

        throw new Error(
            "[MCU Service] Invalid motor direction."
        );

    }

    // 发送电机 PWM 控制指令
    return sendMCUCommand(
        "motor.set_pwm",
        {

            motor_id: motorId,

            pwm,

            direction

        }
    );

}


// =========================================
// 16. 停止指定电机
// =========================================

/*
 * @description         : 向 MCU 发送单电机停止指令
 * @param - motorId     : 电机编号 M1 或 M2
 * @return              : string，指令请求 ID
 */

export function stopMotor(motorId) {

    validateMotorId(motorId);

    return sendMCUCommand(
        "motor.stop",
        {
            motor_id: motorId
        }
    );

}


// =========================================
// 17. 停止全部电机
// =========================================

/*
 * @description         : 向 MCU 发送全部电机停止指令
 * @return              : string，指令请求 ID
 */

export function stopAllMotors() {

    return sendMCUCommand(
        "motor.stop_all",
        {}
    );

}


// =========================================
// 18. 请求实时遥测数据
// =========================================

/*
 * @description         : 请求 MCU 返回当前电机及编码器数据
 * @return              : string，指令请求 ID
 */

export function requestTelemetry() {

    return sendMCUCommand(
        "telemetry.request",
        {}
    );

}


// =========================================
// 19. 请求 MCU 状态
// =========================================

/*
 * @description         : 主动向 Python 查询 MCU 当前连接状态
 * @return              : bool，是否成功提交发送
 */

export function requestDeviceStatus() {

    return sendMessage({

        version: MCU_PROTOCOL_VERSION,

        type: "device.status.get",

        timestamp: Date.now()

    });

}


// =========================================
// 20. 处理 MCU 状态消息
// =========================================

/*
 * @description         : 处理 Python 返回的 device.status 消息
 * @param - message     : 设备状态报文
 * @return              : void，无返回值
 */

function handleDeviceStatus(message) {

    if (
        !isSocketConnected() ||
        !validateMessage(message)
    ) {

        return;

    }

    const status = message.payload?.status;

    const validStatuses = [

        MCU_STATUS.CONNECTED,

        MCU_STATUS.DISCONNECTED,

        MCU_STATUS.ERROR

    ];

    // 检查设备状态是否合法
    if (!validStatuses.includes(status)) {

        console.warn(
            "[MCU Service] Invalid device status:",
            message
        );

        return;

    }

    // 收到有效设备状态，完成协议握手
    clearHandshakeTimer();

    // 只有真实 MCU 已连接才记录心跳
    if (status === MCU_STATUS.CONNECTED) {

        setMCUHeartbeat(Date.now());

    }

    // 同步设备状态
    updateMCUStatus(
        status,
        message.payload
    );

    console.log(
        `[MCU Service] Device status: ${status}`,
        message.payload
    );

}


// =========================================
// 21. 处理实时遥测消息
// =========================================

/*
 * @description         : 解析 MCU 电机及编码器实时数据
 * @param - message     : telemetry 类型消息
 * @return              : void，无返回值
 */

function handleTelemetry(message) {

    if (
        !isMCUReady() ||
        !validateMessage(message)
    ) {

        return;

    }

    const payload = message.payload;

    // 检查遥测负载
    if (
        !payload ||
        typeof payload !== "object" ||
        !payload.motors ||
        typeof payload.motors !== "object" ||
        Array.isArray(payload.motors)
    ) {

        console.warn(
            "[MCU Service] Invalid telemetry message:",
            message
        );

        return;

    }

    // 服务器数据时间戳
    const timestamp =
        Number.isFinite(message.timestamp)
            ? message.timestamp
            : Date.now();

    let updatedMotors = 0;

    // 遍历左右轮数据
    Object.entries(payload.motors).forEach(
        ([motorId, data]) => {

            // 忽略未知电机编号
            if (
                !Object.prototype.hasOwnProperty.call(
                    MOTOR_CONFIG,
                    motorId
                )
            ) {

                return;

            }

            if (
                !data ||
                typeof data !== "object" ||
                Array.isArray(data)
            ) {

                return;

            }

            // 转换为 Store 使用的数据结构
            const telemetry = {};

            if ("pwm" in data) {

                telemetry.pwm = data.pwm;

            }

            if ("encoder_count" in data) {

                telemetry.encoderCount =
                    data.encoder_count;

            }

            if ("cps" in data) {

                telemetry.cps = data.cps;

            }

            if ("rpm" in data) {

                telemetry.rpm = data.rpm;

            }

            if ("direction" in data) {

                telemetry.direction =
                    data.direction;

            }

            if ("enabled" in data) {

                telemetry.enabled = data.enabled;

            }

            try {

                if (
                    Object.keys(telemetry).length > 0
                ) {

                    setMotorTelemetry(
                        motorId,
                        telemetry
                    );

                    updatedMotors++;

                }

            } catch (error) {

                console.error(
                    `[MCU Service] Invalid telemetry for ${motorId}:`,
                    error
                );

            }

        }
    );

    // 没有有效数据时不更新心跳
    if (updatedMotors === 0) {

        return;

    }

    // 使用浏览器实际接收时间记录心跳
    setMCUHeartbeat(Date.now());

    // 通知实时数据订阅者
    emitMCUEvent(
        MCU_EVENTS.TELEMETRY,
        {

            payload,

            timestamp,

            receivedAt: Date.now()

        }
    );

}


// =========================================
// 22. 处理指令确认消息
// =========================================

/*
 * @description         : 处理 MCU 指令执行确认
 * @param - message     : ack 类型消息
 * @return              : void，无返回值
 */

function handleCommandAck(message) {

    if (
        !isSocketConnected() ||
        !validateMessage(message)
    ) {

        return;

    }

    console.debug(
        "[MCU Service] Command ACK:",
        message
    );

    emitMCUEvent(
        MCU_EVENTS.ACK,
        message
    );

}


// =========================================
// 23. 处理设备异常消息
// =========================================

/*
 * @description         : 处理 Python 或 MCU 返回的业务异常
 * @param - message     : device.error 类型消息
 * @return              : void，无返回值
 */

function handleDeviceError(message) {

    if (
        !isSocketConnected() ||
        !validateMessage(message)
    ) {

        return;

    }

    console.error(
        "[MCU Service] Device error:",
        message
    );

    // 协议版本错误导致握手失败
    if (
        serviceState.awaitingHandshake &&
        message.payload?.code ===
            "unsupported_version"
    ) {

        clearHandshakeTimer();

        updateMCUStatus(
            MCU_STATUS.ERROR,
            message.payload
        );

    }

    // 普通业务异常不直接修改 MCU 连接状态
    emitMCUEvent(
        MCU_EVENTS.ERROR,
        message
    );

}


// =========================================
// 24. 初始化业务消息处理器
// =========================================

/*
 * @description         : 注册 MCU 协议消息处理函数
 * @return              : void，无返回值
 */

function initializeMessageHandlers() {

    serviceState.subscriptions.push(

        registerMessageHandler(
            "device.status",
            handleDeviceStatus
        ),

        registerMessageHandler(
            "encoder.telemetry",
            handleTelemetry
        ),

        registerMessageHandler(
            "ack",
            handleCommandAck
        ),

        registerMessageHandler(
            "device.error",
            handleDeviceError
        )

    );

}


// =========================================
// 25. 处理 Socket.IO 连接成功
// =========================================

/*
 * @description         : 网络连接建立后启动 MCU 协议握手
 * @return              : void，无返回值
 */

function handleTransportOpen() {

    console.log(
        "[MCU Service] Transport connected."
    );

    try {

        sendHandshake();

    } catch (error) {

        clearHandshakeTimer();

        updateMCUStatus(
            MCU_STATUS.ERROR,
            {
                message: error.message
            }
        );

        emitMCUEvent(
            MCU_EVENTS.TRANSPORT_ERROR,
            error
        );

        console.error(
            "[MCU Service] Handshake failed:",
            error
        );

    }

}


// =========================================
// 26. 处理 Socket.IO 连接断开
// =========================================

/*
 * @description         : 网络断开后同步 MCU 不可用状态
 * @param - event       : 连接关闭事件
 * @return              : void，无返回值
 */

function handleTransportClose(event) {

    clearHandshakeTimer();

    updateMCUStatus(
        MCU_STATUS.DISCONNECTED,
        event
    );

    console.warn(
        "[MCU Service] Transport disconnected."
    );

}


// =========================================
// 27. 处理 Socket.IO 通信异常
// =========================================

/*
 * @description         : 处理网络传输异常
 * @param - error       : 通信错误对象
 * @return              : void，无返回值
 */

function handleTransportError(error) {

    clearHandshakeTimer();

    const socketInfo = getSocketInfo();

    // 主动断开时不覆盖 disconnected 状态
    if (!socketInfo.manuallyClosed) {

        updateMCUStatus(
            MCU_STATUS.ERROR,
            {
                message: error?.message ??
                    "Transport error."
            }
        );

    }

    emitMCUEvent(
        MCU_EVENTS.TRANSPORT_ERROR,
        error
    );

}


// =========================================
// 28. 处理 Socket.IO 自动重连
// =========================================

/*
 * @description         : 网络重连期间禁止 MCU 运动指令
 * @param - event       : 自动重连事件
 * @return              : void，无返回值
 */

function handleTransportReconnect(event) {

    clearHandshakeTimer();

    updateMCUStatus(
        MCU_STATUS.CONNECTING,
        event
    );

    console.log(
        `[MCU Service] Reconnecting: ${event.attempt}`
    );

}


// =========================================
// 29. 初始化 Socket.IO 事件监听
// =========================================

/*
 * @description         : 注册底层通信连接生命周期事件
 * @return              : void，无返回值
 */

function initializeSocketListeners() {

    serviceState.subscriptions.push(

        subscribeSocketEvent(
            SOCKET_EVENTS.OPEN,
            handleTransportOpen
        ),

        subscribeSocketEvent(
            SOCKET_EVENTS.CLOSE,
            handleTransportClose
        ),

        subscribeSocketEvent(
            SOCKET_EVENTS.ERROR,
            handleTransportError
        ),

        subscribeSocketEvent(
            SOCKET_EVENTS.RECONNECT,
            handleTransportReconnect
        )

    );

}


// =========================================
// 30. 初始化 MCU 业务服务
// =========================================

/*
 * @description         : 初始化 MCU 通信业务服务
 * @return              : void，无返回值
 */

export function initializeMCUService() {

    // 防止重复注册事件
    if (serviceState.initialized) {

        return;

    }

    // 注册业务消息处理器
    initializeMessageHandlers();

    // 注册底层通信事件
    initializeSocketListeners();

    serviceState.initialized = true;

    console.log(
        "[MCU Service] Initialized successfully."
    );

    // 兼容初始化前已经建立网络连接的情况
    if (isSocketConnected()) {

        handleTransportOpen();

    }

}


// =========================================
// 31. 建立 MCU 通信服务
// =========================================

/*
 * @description         : 建立与 UNO Q WebUI 服务的连接
 * @param - url         : Socket.IO 服务器地址
 * @return              : Promise，网络连接结果
 */

export async function connectMCUService(
    url = COMMUNICATION_CONFIG.socketio.url
) {

    // 确保 MCU 业务服务已经初始化
    initializeMCUService();

    // 连接生命周期及状态变化交给 socket.js
    // 避免重复连接时覆盖已有 MCU 状态
    return await connectSocket(url);

}


// =========================================
// 32. 主动断开 MCU 通信服务
// =========================================

/*
 * @description         : 断开网络连接并清理握手状态
 * @return              : void，无返回值
 */

export function disconnectMCUService() {

    clearHandshakeTimer();

    // 关闭 Socket.IO 客户端
    disconnectSocket();

    // 保证 MCU 状态同步
    if (
        getState().connection.mcu.status !==
            MCU_STATUS.DISCONNECTED
    ) {

        updateMCUStatus(
            MCU_STATUS.DISCONNECTED
        );

    }

}


// =========================================
// 33. 订阅 MCU 业务事件
// =========================================

/*
 * @description         : 注册 MCU 业务事件订阅者
 * @param - event       : MCU 业务事件名称
 * @param - handler     : 事件回调函数
 * @return              : 取消订阅的函数
 */

export function subscribeMCUEvent(
    event,
    handler
) {

    // 检查事件名称
    if (
        !Object.values(MCU_EVENTS).includes(event)
    ) {

        throw new Error(
            `[MCU Service] Unknown event: ${event}`
        );

    }

    // 检查回调函数
    if (typeof handler !== "function") {

        throw new TypeError(
            "[MCU Service] Handler must be a function."
        );

    }

    // 创建事件订阅集合
    if (!eventListeners.has(event)) {

        eventListeners.set(
            event,
            new Set()
        );

    }

    const handlers = eventListeners.get(event);

    handlers.add(handler);

    // 返回取消订阅接口
    return function unsubscribe() {

        handlers.delete(handler);

        if (handlers.size === 0) {

            eventListeners.delete(event);

        }

    };

}
