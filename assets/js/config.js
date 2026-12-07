/*
 * @description : Motor PID Lab 全局配置
 */

// =====================================================
// 1. 应用配置
// =====================================================

export const APP_CONFIG = Object.freeze({

    name: "Motor PID Lab",
    version: "0.7.0",
    platform: "Arduino UNO Q",
    description: "Robot Base Motion Control & PID Tuning"

});


// =====================================================
// 2. 通信配置
// =====================================================

export const COMMUNICATION_CONFIG = Object.freeze({

    transport: "socket.io",

    socketio: Object.freeze({

        url: window.location.origin,
        path: "/socket.io",
        namespace: "/",

        transports: Object.freeze([
            "websocket"
        ]),

        autoConnect: false,
        reconnectEnabled: true,
        reconnectInterval: 1000,
        reconnectIntervalMax: 5000,
        reconnectAttempts: Infinity,
        connectionTimeout: 5000,
        protocolVersion: 1,

        events: Object.freeze({
            command: "pid.command",
            message: "pid.message"
        })

    }),

    http: Object.freeze({

        baseUrl: "",
        timeout: 5000,

        endpoints: Object.freeze({
            health: "/api/health",
            chassis: "/api/chassis"
        })

    })

});


// =====================================================
// 3. MCU 状态
// =====================================================

export const MCU_STATUS = Object.freeze({

    DISCONNECTED: "disconnected",
    CONNECTING: "connecting",
    CONNECTED: "connected",
    ERROR: "error"

});


// =====================================================
// 4. 电机配置
// =====================================================

export const MOTOR_CONFIG = Object.freeze({

    M1: Object.freeze({
        id: "M1",
        index: 0,
        side: "right",
        label: "右轮"
    }),

    M2: Object.freeze({
        id: "M2",
        index: 1,
        side: "left",
        label: "左轮"
    })

});

export const MOTOR_LIST = Object.freeze([
    MOTOR_CONFIG.M1,
    MOTOR_CONFIG.M2
]);


// =====================================================
// 5. 硬件配置
// =====================================================

export const HARDWARE_CONFIG = Object.freeze({

    motor: Object.freeze({
        ratedVoltage: 12,
        noLoadRPM: 136,
        gearRatio: 118
    }),

    chassis: Object.freeze({
        wheelDiameter: 65,
        wheelBase: 153.5
    }),

    encoder: Object.freeze({
        cpr: 3304
    })

});


// =====================================================
// 6. PWM 配置
// =====================================================

export const PWM_CONFIG = Object.freeze({

    min: 0,
    max: 255,
    default: 64

});


// =====================================================
// 7. PID 配置
// =====================================================

export const PID_CONFIG = Object.freeze({

    controlInterval: 10,

    minTargetRPM: -120,
    maxTargetRPM: 120,

    defaultTargetRPM: 150 * 60 / (Math.PI * 65),
    defaultTargetMMPS: 150,

    accelerationMMPS2: 200,
    feedforwardRampMMPS: 50,

    outputLimit: 230,

    defaultKp: 2.0,
    defaultKi: 0.8,
    defaultKd: 0.2,

    maxKp: 50,
    maxKi: 100,
    maxKd: 10,

    commandTimeout: 3000,
    chartWindow: 30000

});


// =====================================================
// 8. 死区前馈配置
// =====================================================

export const FEEDFORWARD_CONFIG = Object.freeze({

    M1: 125,
    M2: 125,

    min: 0,
    max: 200,
    step: 1

});


// =====================================================
// 9. 差速底盘遥控配置
// =====================================================

export const CHASSIS_CONFIG = Object.freeze({

    linear: Object.freeze({

        min: 100,
        max: 400,
        default: 200,
        step: 10

    }),

    angular: Object.freeze({

        min: 1.0,
        max: 5.0,
        default: 4.0,
        step: 0.1

    }),

    joystickDeadzone: 0.08,

    // 运动指令发送周期，单位 ms
    commandInterval: 100,

    // 指令确认超时，单位 ms
    commandTimeout: 350,

    // 遥测失效阈值，单位 ms
    telemetryTimeout: 450,

    // 使能后等待驱动器遥测的时间
    enableGracePeriod: 350

});


// =====================================================
// 10. 运动安全配置
// =====================================================

export const SAFETY_CONFIG = Object.freeze({

    heartbeatInterval: 200,
    controlTimeout: 800

});


// =====================================================
// 11. 遥测配置
// =====================================================

export const TELEMETRY_CONFIG = Object.freeze({

    refreshInterval: 100,
    maxDataPoints: 300,
    chartEnabled: true

});


// =====================================================
// 12. 页面路由
// =====================================================

export const ROUTE_CONFIG = Object.freeze({

    DASHBOARD: "dashboard",
    MOTOR: "motor",
    PID: "pid",
    CHASSIS: "chassis",
    HEADING: "heading",
    ODOM: "odom",
    SLAM: "slam",
    NAVIGATION: "navigation",

    VISION: "vision",
    LOGS: "logs",
    CONNECTION: "connection"

});