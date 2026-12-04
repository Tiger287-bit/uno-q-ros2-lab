import { initializeLogsPage } from "./pages/logs.js";

/*
 * @description : Motor PID Lab 应用入口
 *                负责页面初始化及运动安全管理
 */

import {
    APP_CONFIG,
    COMMUNICATION_CONFIG,
    MCU_STATUS,
    SAFETY_CONFIG,
    ROUTE_CONFIG
} from "./config.js";

import {
    getState,
    subscribe,
    setAppInitialized
} from "./core/store.js";

import {
    initializeRouter
} from "./core/router.js";

import {
    sendMessage,
    isSocketConnected
} from "./core/socket.js";

import {
    initializeMCUService
} from "./services/mcu-service.js";

import {
    initializeConnectionPage
} from "./pages/connection.js";

import {
    initializeMotorPage
} from "./pages/motor.js";

import {
    initializePIDPage
} from "./pages/pid.js";

import {
    initializeChassisPage,

    initializeDashboardMotion,
    isChassisHeartbeatAllowed
} from "./pages/chassis.js";

import {
    initializeOdomPage
} from "./pages/odom.js";

import { initializeSlamPage } from "./pages/slam.js";

import { initializeNavigationPage } from "./pages/navigation.js";

import { initializeVisionPage } from "./pages/vision.js";

import { initializeDashboardPage } from "./pages/dashboard.js";


// =====================================================
// 1. 应用运行状态
// =====================================================

const appState = {

    initialized: false,
    heartbeatTimer: null,
    currentRoute: null

};


// =====================================================
// 2. DOM 检查
// =====================================================

/*
 * @description : 验证应用基础 DOM
 * @return      : true 表示检查通过
 */
function validateDOM() {

    return [
        "app",
        "app-sidebar",
        "main-content",
        "page-container"
    ].every(id => {

        if (!document.getElementById(id)) {

            console.error(`[PID Lab] Missing DOM: ${id}`);

            return false;

        }

        return true;

    });

}


// =====================================================
// 3. 应用信息
// =====================================================

/*
 * @description : 初始化应用信息
 */
function initializeAppInfo() {

    document.title =
        `${APP_CONFIG.name} | ${APP_CONFIG.platform}`;

    const root = document.getElementById("app");

    root.dataset.appName = APP_CONFIG.name;

    root.dataset.appVersion = APP_CONFIG.version;

    root.dataset.platform = APP_CONFIG.platform;

}


// =====================================================
// 4. 全局异常处理
// =====================================================

/*
 * @description : 注册前端异常监听
 */
function initializeErrorHandler() {

    window.addEventListener("error", event => {

        console.error(
            "[PID Lab] Runtime error:",
            event.message
        );

    });

    window.addEventListener("unhandledrejection", event => {

        console.error(
            "[PID Lab] Promise rejection:",
            event.reason
        );

    });

}


// =====================================================
// 5. 运动控制页面
// =====================================================

/*
 * @description : 检查指定页面是否为运动控制页面
 * @param route : 当前路由
 * @return      : true 表示允许运动控制
 */
function isMotionPage(route) {

    return [
        ROUTE_CONFIG.MOTOR,
        ROUTE_CONFIG.PID,
        ROUTE_CONFIG.DASHBOARD,

        ROUTE_CONFIG.CHASSIS,
        ROUTE_CONFIG.HEADING
    ].includes(route);

}


// =====================================================
// 6. 运动控制心跳
// =====================================================

/*
 * @description : 向 Python 服务端发送运动控制心跳
 */
function sendMotionHeartbeat() {

    const state = getState();

    const route = state.app.currentPage;

    if (
        document.visibilityState !== "visible" ||
        !isSocketConnected() ||
        !isMotionPage(route) ||
        state.connection.mcu.status !== MCU_STATUS.CONNECTED
    ) {

        return;

    }

    // 底盘页面必须已申请或持有控制权
    if (
        (
            route === ROUTE_CONFIG.DASHBOARD ||

            route === ROUTE_CONFIG.CHASSIS ||
            route === ROUTE_CONFIG.HEADING
        ) &&
        !isChassisHeartbeatAllowed()
    ) {

        return;

    }

    try {

        sendMessage({

            version:
                COMMUNICATION_CONFIG.socketio.protocolVersion,

            type: "motion.heartbeat",

            timestamp: Date.now(),

            payload: {}

        });

    } catch (error) {

        console.debug(
            "[PID Lab] Heartbeat unavailable:",
            error.message
        );

    }

}


// =====================================================
// 7. 释放运动控制权
// =====================================================

/*
 * @description : 请求关闭驱动器并释放客户端控制权
 */
function releaseMotionControl() {

    if (!isSocketConnected()) {

        return;

    }

    try {

        sendMessage({

            version:
                COMMUNICATION_CONFIG.socketio.protocolVersion,

            type: "motion.release",

            timestamp: Date.now(),

            payload: {}

        });

    } catch (error) {

        console.warn(
            "[PID Lab] Motion release failed:",
            error.message
        );

    }

}


// =====================================================
// 8. 运动安全初始化
// =====================================================

/*
 * @description : 初始化控制心跳及页面生命周期监听
 */
function initializeMotionSafety() {

    appState.currentRoute = getState().app.currentPage;

    appState.heartbeatTimer = window.setInterval(

        sendMotionHeartbeat,

        SAFETY_CONFIG.heartbeatInterval

    );

    // 切换运动控制页面时释放原控制权
    subscribe(state => {

        const nextRoute = state.app.currentPage;

        const previousRoute = appState.currentRoute;

        if (nextRoute === previousRoute) {

            return;

        }

        appState.currentRoute = nextRoute;

        if (isMotionPage(previousRoute)) {

            releaseMotionControl();

        }

    });

    document.addEventListener("visibilitychange", () => {

        if (document.visibilityState !== "visible") {

            releaseMotionControl();

        }

    });

    window.addEventListener(
        "pagehide",
        releaseMotionControl
    );

}


// =====================================================
// 9. 应用初始化
// =====================================================

/*
 * @description : 初始化前端全部业务模块
 */
function initializeApplication() {

    if (appState.initialized || !validateDOM()) {

        return;

    }

    initializeErrorHandler();

    initializeAppInfo();

    // 动态页面必须在路由初始化之前创建
    if (!initializeMotorPage()) {

        console.error("[PID Lab] Motor page initialization failed.");

        return;

    }

    if (!initializePIDPage()) {

        console.error("[PID Lab] PID page initialization failed.");

        return;

    }

    if (!initializeChassisPage()) {

        console.error("[PID Lab] Chassis page initialization failed.");

        return;

    }

    if (!initializeOdomPage()) {

        console.error(
            "[PID Lab] Odometry page initialization failed."
        );

        return;

    }

    if (!initializeSlamPage()) {

        console.error("SLAM page initialization failed.");

    }

    if (!initializeNavigationPage()) {

        console.error("Navigation page initialization failed.");

    }

    if (!initializeVisionPage()) {

        console.error(
            "Vision page initialization failed."
        );

    }

    if (!initializeDashboardPage()) {

        console.error(
            "Dashboard page initialization failed."
        );

    }

    // 所有原有页面创建完成后，再接入总览遥控区。
    if (!initializeDashboardMotion()) {

        console.warn(
            "Dashboard motion panel unavailable."
        );

    }

    // 日志页面异常不阻止其他页面初始化。
    try {

        initializeLogsPage();

    } catch (error) {

        console.error(
            "System logs initialization failed:",
            error
        );

    }

    initializeRouter();

    initializeMCUService();

    if (!initializeConnectionPage()) {

        console.error("[PID Lab] Connection page initialization failed.");

        return;

    }

    initializeMotionSafety();

    setAppInitialized(true);

    appState.initialized = true;

    // HIDE_LEGACY_CHASSIS_ENTRY
    // 保留底盘控制组件，仅隐藏重复的导航入口。
    const legacyChassisNav = document.querySelector(
        '.sidebar-nav [data-route="chassis"]'
    )?.closest("li");

    if (legacyChassisNav) {

        legacyChassisNav.hidden = true;
        legacyChassisNav.style.display = "none";

    }

    // 隐藏系统总览中重复的底盘遥控快捷入口。
    document.querySelectorAll(
        '#page-dashboard .dash-feature[data-route="chassis"]'
    ).forEach(element => {

        element.hidden = true;
        element.style.display = "none";

    });

    document.documentElement.dataset.appReady = "true";

    console.log(`[PID Lab] v${APP_CONFIG.version} initialized.`);

}


// =====================================================
// 10. 应用启动
// =====================================================

/*
 * @description : 等待 DOM 加载并启动应用
 */
function bootstrap() {

    if (document.readyState === "loading") {

        document.addEventListener(

            "DOMContentLoaded",

            initializeApplication,

            { once: true }

        );

    } else {

        initializeApplication();

    }

}

bootstrap();