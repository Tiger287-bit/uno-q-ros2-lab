/*
 * @description : 自主导航独立页面入口
 *                地图加载及手动位姿标定
 */

import {
    createMapPage
} from "../components/map-workspace.js";

export const initializeNavigationPage =
    createMapPage("navigation");
