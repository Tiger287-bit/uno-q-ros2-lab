
/*
 * @description         : Motor PID Lab HTTP API 请求封装模块
 *                      : 统一管理 HTTP 请求、响应解析及异常处理
 */

import { COMMUNICATION_CONFIG } from "../config.js";


// =========================================
// 1. API 异常类
// =========================================

/*
 * @description         : 定义统一的 API 异常对象
 * @param - message     : 异常描述
 * @param - options     : HTTP 状态码、响应数据及请求地址
 * @return              : API 异常对象
 */

export class ApiError extends Error {

    constructor(message, options = {}) {

        super(message);

        this.name = "ApiError";

        // HTTP 状态码，0 表示请求未获得 HTTP 响应
        this.status = options.status ?? 0;

        // 服务器返回的数据
        this.data = options.data ?? null;

        // 请求地址
        this.url = options.url ?? "";

        // 原始异常
        this.cause = options.cause ?? null;

    }

}


// =========================================
// 2. 构建请求 URL
// =========================================

/*
 * @description         : 根据配置和请求参数构建完整 URL
 * @param - path        : API 请求路径
 * @param - params      : URL 查询参数
 * @return              : 完整请求 URL
 */

function buildRequestURL(path, params = null) {

    if (typeof path !== "string" || !path.trim()) {

        throw new TypeError(
            "[API] Request path must be a non-empty string."
        );

    }

    // 获取 API 服务地址
    const baseURL =
        COMMUNICATION_CONFIG.http.baseUrl ||
        window.location.origin;

    // 统一处理请求路径
    const normalizedPath = path.startsWith("/")
        ? path
        : `/${path}`;

    const url = new URL(normalizedPath, baseURL);

    // 添加查询参数
    if (params !== null && params !== undefined) {

        if (
            typeof params !== "object" ||
            Array.isArray(params)
        ) {

            throw new TypeError(
                "[API] Query parameters must be an object."
            );

        }

        Object.entries(params).forEach(([key, value]) => {

            if (value === null || value === undefined) {
                return;
            }

            // 数组参数使用重复的 query key
            if (Array.isArray(value)) {

                value.forEach((item) => {

                    url.searchParams.append(key, String(item));

                });

            } else {

                url.searchParams.set(key, String(value));

            }

        });

    }

    return url.toString();

}


// =========================================
// 3. 解析 HTTP 响应
// =========================================

/*
 * @description         : 根据响应类型解析服务器返回的数据
 * @param - response    : Fetch Response 对象
 * @param - url         : 请求地址
 * @return              : 解析后的响应数据
 */

async function parseResponse(response, url) {

    // HTTP 204 表示请求成功但没有响应内容
    if (response.status === 204) {

        return null;

    }

    // 读取响应文本
    const text = await response.text();

    // 空响应
    if (!text) {

        return null;

    }

    // 获取响应类型
    const contentType =
        response.headers.get("content-type") || "";

    // JSON 响应
    if (contentType.includes("application/json")) {

        try {

            return JSON.parse(text);

        } catch (error) {

            throw new ApiError(
                "[API] Failed to parse JSON response.",
                {
                    status: response.status,
                    data: text,
                    url,
                    cause: error
                }
            );

        }

    }

    // 非 JSON 响应直接返回文本
    return text;

}


// =========================================
// 4. 提取服务器错误信息
// =========================================

/*
 * @description         : 从服务器响应中提取错误描述
 * @param - data        : 服务器返回的数据
 * @param - status      : HTTP 状态码
 * @return              : 错误描述字符串
 */

function extractErrorMessage(data, status) {

    if (typeof data === "string" && data.trim()) {

        return data;

    }

    if (data && typeof data === "object") {

        return (
            data.message ||
            data.detail ||
            data.error ||
            `HTTP Error ${status}`
        );

    }

    return `HTTP Error ${status}`;

}


// =========================================
// 5. 通用 HTTP 请求
// =========================================

/*
 * @description         : 执行通用 HTTP 请求
 * @param - path        : API 请求路径
 * @param - options     : 请求方法、参数、请求体及超时时间
 * @return              : Promise，成功时返回服务器响应数据
 */

export async function request(path, options = {}) {

    const {

        method = "GET",

        params = null,

        body = undefined,

        headers = {},

        timeout = COMMUNICATION_CONFIG.http.timeout

    } = options;


    // 验证超时时间
    if (
        !Number.isFinite(timeout) ||
        timeout <= 0
    ) {

        throw new RangeError(
            "[API] Timeout must be greater than zero."
        );

    }


    // 构建请求地址
    const url = buildRequestURL(path, params);


    // 创建请求控制器
    const controller = new AbortController();

    let timeoutTriggered = false;


    // 设置请求超时
    const timeoutId = setTimeout(() => {

        timeoutTriggered = true;

        controller.abort();

    }, timeout);


    // 创建请求头
    const requestHeaders = new Headers(headers);


    // 默认接受 JSON
    if (!requestHeaders.has("Accept")) {

        requestHeaders.set(
            "Accept",
            "application/json"
        );

    }


    // 处理请求体
    let requestBody = undefined;

    if (body !== undefined && body !== null) {

        const isFormData =
            typeof FormData !== "undefined" &&
            body instanceof FormData;

        if (
            typeof body === "string" ||
            isFormData
        ) {

            requestBody = body;

        } else {

            // 对象自动转换为 JSON
            requestBody = JSON.stringify(body);

            if (!requestHeaders.has("Content-Type")) {

                requestHeaders.set(
                    "Content-Type",
                    "application/json"
                );

            }

        }

    }


    try {

        // 执行 HTTP 请求
        const response = await fetch(url, {

            method: method.toUpperCase(),

            headers: requestHeaders,

            body: requestBody,

            signal: controller.signal,

            credentials: "same-origin"

        });


        // 解析响应
        const data = await parseResponse(response, url);


        // 检查 HTTP 状态
        if (!response.ok) {

            throw new ApiError(
                extractErrorMessage(data, response.status),
                {
                    status: response.status,
                    data,
                    url
                }
            );

        }


        return data;

    } catch (error) {

        // 保留已经封装的 API 异常
        if (error instanceof ApiError) {

            throw error;

        }


        // 请求超时
        if (timeoutTriggered) {

            throw new ApiError(
                `[API] Request timeout after ${timeout} ms.`,
                {
                    url,
                    cause: error
                }
            );

        }


        // 网络连接异常
        throw new ApiError(
            `[API] Network request failed: ${error.message}`,
            {
                url,
                cause: error
            }
        );

    } finally {

        // 清除超时计时器
        clearTimeout(timeoutId);

    }

}


// =========================================
// 6. GET 请求
// =========================================

/*
 * @description         : 发送 HTTP GET 请求
 * @param - path        : API 请求路径
 * @param - params      : URL 查询参数
 * @param - options     : 其他请求配置
 * @return              : Promise，返回服务器响应数据
 */

export function get(path, params = null, options = {}) {

    return request(path, {

        ...options,

        method: "GET",

        params

    });

}


// =========================================
// 7. POST 请求
// =========================================

/*
 * @description         : 发送 HTTP POST 请求
 * @param - path        : API 请求路径
 * @param - data        : 请求数据
 * @param - options     : 其他请求配置
 * @return              : Promise，返回服务器响应数据
 */

export function post(path, data = null, options = {}) {

    return request(path, {

        ...options,

        method: "POST",

        body: data

    });

}


// =========================================
// 8. PUT 请求
// =========================================

/*
 * @description         : 发送 HTTP PUT 请求
 * @param - path        : API 请求路径
 * @param - data        : 请求数据
 * @param - options     : 其他请求配置
 * @return              : Promise，返回服务器响应数据
 */

export function put(path, data = null, options = {}) {

    return request(path, {

        ...options,

        method: "PUT",

        body: data

    });

}


// =========================================
// 9. PATCH 请求
// =========================================

/*
 * @description         : 发送 HTTP PATCH 请求
 * @param - path        : API 请求路径
 * @param - data        : 请求数据
 * @param - options     : 其他请求配置
 * @return              : Promise，返回服务器响应数据
 */

export function patch(path, data = null, options = {}) {

    return request(path, {

        ...options,

        method: "PATCH",

        body: data

    });

}


// =========================================
// 10. DELETE 请求
// =========================================

/*
 * @description         : 发送 HTTP DELETE 请求
 * @param - path        : API 请求路径
 * @param - options     : 其他请求配置
 * @return              : Promise，返回服务器响应数据
 */

export function del(path, options = {}) {

    return request(path, {

        ...options,

        method: "DELETE"

    });

}
