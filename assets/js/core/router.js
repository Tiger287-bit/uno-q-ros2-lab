/*
 * @description : Motor PID Lab 前端路由管理模块
 */

import { ROUTE_CONFIG } from "../config.js";

import {
    getState,
    setCurrentPage
} from "./store.js";


// =====================================================
// 1. 页面路由元数据
// =====================================================

const ROUTE_META = Object.freeze({

    [ROUTE_CONFIG.DASHBOARD]: {
        eyebrow: "WORKSPACE",
        title: "系统总览"
    },

    [ROUTE_CONFIG.MOTOR]: {
        eyebrow: "MOTOR CONTROL",
        title: "电机控制"
    },

    [ROUTE_CONFIG.PID]: {
        eyebrow: "CONTROL SYSTEM",
        title: "PID 调试"
    },

    [ROUTE_CONFIG.CHASSIS]: {
        eyebrow: "CHASSIS CONTROL",
        title: "底盘遥控"
    },

    [ROUTE_CONFIG.HEADING]: {
        eyebrow: "HEADING CONTROL",
        title: "航向调试"
    },

    [ROUTE_CONFIG.ODOM]: {
        eyebrow: "LOCALIZATION",
        title: "轮式里程计"
    },

    [ROUTE_CONFIG.SLAM]: {
        eyebrow: "LOCALIZATION / MAPPING",
        title: "SLAM 建图"
    },

    [ROUTE_CONFIG.NAVIGATION]: {
        eyebrow: "NAVIGATION",
        title: "自主导航"
    },

    [ROUTE_CONFIG.VISION]: {

        eyebrow: "VISION AI",

        title: "物体识别"

    },

    [ROUTE_CONFIG.LOGS]: {
        eyebrow: "SYSTEM",
        title: "系统日志"
    },

    [ROUTE_CONFIG.CONNECTION]: {
        eyebrow: "SYSTEM",
        title: "通信测试"
    }

});


// =====================================================
// 2. 路由运行状态
// =====================================================

const routerState = {

    initialized: false,
    currentRoute: null

};


// =====================================================
// 3. 路由辅助函数
// =====================================================

/*
 * @description : 检查路由是否合法
 * @param route : 路由名称
 * @return      : true 表示有效路由
 */
function isValidRoute(route) {

    return Object.values(ROUTE_CONFIG).includes(route);

}


/*
 * @description : 查找指定路由对应的页面
 * @param route : 路由名称
 * @return      : 页面 DOM 元素
 */
function getPageElement(route) {

    return Array.from(
        document.querySelectorAll("[data-page]")
    ).find(
        page => page.dataset.page === route
    ) ?? null;

}


/*
 * @description : 读取浏览器 Hash 路由
 * @return      : 路由名称
 */
function getRouteFromHash() {

    return window.location.hash.replace(/^#/, "");

}


// =====================================================
// 4. 页面导航及标题
// =====================================================

/*
 * @description : 更新导航栏选中状态
 * @param route : 当前路由
 */
function updateNavigation(route) {

    document.querySelectorAll("[data-route]")
        .forEach(item => {

            const active = item.dataset.route === route;

            item.classList.toggle("is-active", active);

            if (active) {

                item.setAttribute("aria-current", "page");

            } else {

                item.removeAttribute("aria-current");

            }

        });

}


/*
 * @description : 更新顶部页面标题
 * @param route : 当前路由
 */
function updatePageHeader(route) {

    const metadata = ROUTE_META[route];

    if (!metadata) {

        return;

    }

    const eyebrow = document.getElementById("header-eyebrow");

    const title = document.getElementById("header-title");

    if (eyebrow) {

        eyebrow.textContent = metadata.eyebrow;

    }

    if (title) {

        title.textContent = metadata.title;

    }

}


// =====================================================
// 5. 页面切换
// =====================================================

/*
 * @description : 渲染指定路由对应的页面
 * @param route : 目标路由
 * @return      : true 表示切换成功
 */
function renderRoute(route) {

    if (!isValidRoute(route)) {

        return false;

    }

    const target = getPageElement(route);

    if (!target) {

        console.warn(`[Router] Page unavailable: ${route}`);

        return false;

    }

    document.querySelectorAll("[data-page]")
        .forEach(page => {

            const active = page === target;

            page.hidden = !active;

            page.setAttribute(
                "aria-hidden",
                String(!active)
            );

        });

    updateNavigation(route);

    updatePageHeader(route);

    if (getState().app.currentPage !== route) {

        setCurrentPage(route);

    }

    routerState.currentRoute = route;

    console.log(`[Router] Page switched: ${route}`);

    return true;

}


/*
 * @description : 导航到指定页面
 * @param route : 目标路由
 * @return      : true 表示导航成功
 */
export function navigateTo(route) {

    if (route === ROUTE_CONFIG.CHASSIS) {

        route = ROUTE_CONFIG.DASHBOARD;

    }

    if (!isValidRoute(route) || !getPageElement(route)) {

        return false;

    }

    const hash = `#${route}`;

    if (window.location.hash !== hash) {

        window.location.hash = route;

    }

    return renderRoute(route);

}


// =====================================================
// 6. 路由事件
// =====================================================

/*
 * @description : 处理导航栏点击事件
 * @param event : 浏览器事件
 */
function handleNavigationClick(event) {

    const target = event.target.closest("[data-route]");

    if (
        !target ||
        target.hasAttribute("disabled") ||
        target.getAttribute("aria-disabled") === "true"
    ) {

        return;

    }

    event.preventDefault();

    navigateTo(target.dataset.route);

}


/*
 * @description : 处理浏览器 Hash 变化
 */
function handleHashChange() {

    let route = getRouteFromHash();

    if (route === ROUTE_CONFIG.CHASSIS) {

        route = ROUTE_CONFIG.DASHBOARD;

        window.history.replaceState(
            null,
            "",
            "#dashboard"
        );

    }

    if (isValidRoute(route) && getPageElement(route)) {

        renderRoute(route);

        return;

    }

    const defaultRoute = ROUTE_CONFIG.DASHBOARD;

    window.history.replaceState(
        null,
        "",
        `#${defaultRoute}`
    );

    renderRoute(defaultRoute);

}


// =====================================================
// 7. 路由初始化
// =====================================================

/*
 * @description : 初始化前端路由管理器
 */
export function initializeRouter() {

    if (routerState.initialized) {

        return;

    }

    document.addEventListener(
        "click",
        handleNavigationClick
    );

    window.addEventListener(
        "hashchange",
        handleHashChange
    );

    handleHashChange();

    routerState.initialized = true;

    console.log("[Router] Router initialized.");

}