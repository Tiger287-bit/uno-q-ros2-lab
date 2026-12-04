"""
@description : UNO Q A*全局路径规划
             : 障碍膨胀及八邻域搜索
"""

import base64
import heapq
import math
import time
import uuid


# 机器人规划安全半径，单位m。
ROBOT_RADIUS_M = 0.20

MAX_EXPANSIONS = 150000

SEARCH_TIMEOUT_S = 5.0


def world_to_cell(data, x, y):
    """
    @description : 地图世界坐标转换为PGM栅格坐标
    @param data : 地图元数据
    @param x : 地图X坐标，单位m
    @param y : 地图Y坐标，单位m
    @return : 栅格列号及行号
    """

    mx, my, yaw = data["origin"]

    dx = x - mx
    dy = y - my

    c = math.cos(yaw)
    s = math.sin(yaw)

    res = data["resolution"]

    gx = math.floor(
        (c * dx + s * dy) / res
    )

    gy = math.floor(
        (-s * dx + c * dy) / res
    )

    return gx, data["height"] - gy - 1


def cell_to_world(data, col, row):
    """
    @description : 将栅格中心转换为世界坐标
    @param col : 栅格列号
    @param row : 栅格行号
    @return : 地图坐标[x,y]，单位m
    """

    mx, my, yaw = data["origin"]

    res = data["resolution"]

    x = (col + 0.5) * res
    y = (data["height"] - row - 0.5) * res

    c = math.cos(yaw)
    s = math.sin(yaw)

    return [
        mx + c * x - s * y,
        my + s * x + c * y
    ]


def inflated_grid(data, radius):
    """
    @description : 生成障碍膨胀后的安全栅格
    @param data : 地图数据
    @param radius : 安全半径，单位m
    @return : 0为可通行，1为禁止通行
    """

    w = data["width"]
    h = data["height"]
    res = data["resolution"]

    if (
        w <= 0 or h <= 0
        or w * h > 2000000
        or not math.isfinite(res)
        or res <= 0
    ):

        raise RuntimeError("地图尺寸无效")

    pixels = base64.b64decode(
        data["gray"],
        validate=True
    )

    if len(pixels) != w * h:

        raise RuntimeError("地图数据长度错误")

    # 未知区域及障碍物均禁止通行。
    blocked = bytearray(
        0 if p >= 250 else 1
        for p in pixels
    )

    r = math.ceil(radius / res) + 1

    if 2 * r >= min(w, h):

        raise RuntimeError("可通行空间不足")

    horizontal = bytearray(w * h)

    result = bytearray(w * h)

    # 水平方向滑动窗口膨胀。
    for y in range(h):

        base = y * w

        count = sum(
            blocked[base:base + r + 1]
        )

        for x in range(w):

            horizontal[base + x] = int(
                x < r
                or x >= w - r
                or count > 0
            )

            if x - r >= 0:

                count -= blocked[base + x - r]

            if x + r + 1 < w:

                count += blocked[base + x + r + 1]

    # 垂直方向滑动窗口膨胀。
    for x in range(w):

        count = sum(
            horizontal[y * w + x]
            for y in range(r + 1)
        )

        for y in range(h):

            result[y * w + x] = int(
                y < r
                or y >= h - r
                or count > 0
            )

            if y - r >= 0:

                count -= horizontal[(y - r) * w + x]

            if y + r + 1 < h:

                count += horizontal[(y + r + 1) * w + x]

    return result


def plan_path(data, start, goal, radius=ROBOT_RADIUS_M):
    """
    @description : 执行A*全局路径规划
    @param data : 历史地图
    @param start : 机器人起始坐标
    @param goal : 目标点坐标
    @param radius : 规划安全半径
    @return : 规划路径及统计信息
    """

    begin = time.monotonic()

    w = data["width"]
    h = data["height"]

    blocked = inflated_grid(data, radius)

    sx, sy = world_to_cell(data, *start[:2])

    gx, gy = world_to_cell(data, *goal[:2])

    def valid(x, y):

        return (
            0 <= x < w
            and 0 <= y < h
            and not blocked[y * w + x]
        )

    if not valid(sx, sy):

        raise RuntimeError(
            "机器人起点位于障碍物或安全膨胀区"
        )

    if not valid(gx, gy):

        raise RuntimeError(
            "目标点不可通行，请选择白色开阔区域"
        )

    source = sy * w + sx

    target = gy * w + gx

    diagonal = math.sqrt(2.0)

    directions = (
        (1, 0, 1.0),
        (-1, 0, 1.0),
        (0, 1, 1.0),
        (0, -1, 1.0),
        (1, 1, diagonal),
        (1, -1, diagonal),
        (-1, 1, diagonal),
        (-1, -1, diagonal)
    )

    def heuristic(x, y):

        dx = abs(gx - x)
        dy = abs(gy - y)

        return (
            max(dx, dy)
            + (diagonal - 1.0) * min(dx, dy)
        )

    queue = [
        (heuristic(sx, sy), 0.0, source)
    ]

    scores = {source: 0.0}

    parents = {}

    closed = set()

    expanded = 0

    while queue:

        if (
            expanded >= MAX_EXPANSIONS
            or time.monotonic() - begin > SEARCH_TIMEOUT_S
        ):

            raise RuntimeError("路径规划超时")

        _, cost, current = heapq.heappop(queue)

        if current in closed:

            continue

        if cost > scores.get(current, math.inf):

            continue

        if current == target:

            break

        closed.add(current)

        expanded += 1

        x = current % w
        y = current // w

        for dx, dy, step in directions:

            nx = x + dx
            ny = y + dy

            if not valid(nx, ny):

                continue

            # 禁止斜向穿越障碍物拐角。
            if dx and dy:

                if not (
                    valid(x + dx, y)
                    and valid(x, y + dy)
                ):

                    continue

            neighbor = ny * w + nx

            if neighbor in closed:

                continue

            new_cost = cost + step

            if new_cost >= scores.get(
                neighbor,
                math.inf
            ):

                continue

            scores[neighbor] = new_cost

            parents[neighbor] = current

            heapq.heappush(
                queue,
                (
                    new_cost + heuristic(nx, ny),
                    new_cost,
                    neighbor
                )
            )

    else:

        raise RuntimeError("未找到可通行路径")

    # 回溯路径。
    cells = [target]

    while cells[-1] != source:

        cells.append(
            parents[cells[-1]]
        )

    cells.reverse()

    points = [
        (cell % w, cell // w)
        for cell in cells
    ]

    # 合并同方向的连续栅格。
    simplified = [points[0]]

    previous_direction = None

    for i in range(1, len(points)):

        direction = (
            points[i][0] - points[i - 1][0],
            points[i][1] - points[i - 1][1]
        )

        if (
            previous_direction is not None
            and direction != previous_direction
        ):

            simplified.append(points[i - 1])

        previous_direction = direction

    if simplified[-1] != points[-1]:

        simplified.append(points[-1])

    path = [list(start[:2])]

    path.extend(
        cell_to_world(data, x, y)
        for x, y in simplified
    )

    if len(path) > 4096:

        raise RuntimeError("路径过于复杂")

    length = sum(
        math.dist(a, b)
        for a, b in zip(path, path[1:])
    )

    return {
        "points": path,
        "start": list(start[:2]),
        "goal": path[-1],
        "requested_goal": list(goal[:2]),
        "length_m": round(length, 3),
        "expanded": expanded,
        "radius_m": radius,
        "duration_ms": round(
            (time.monotonic() - begin) * 1000,
            1
        )
    }


class NavigationPlannerMixin:

    def init_navigation_planner(self):
        """
        @description : 初始化规划状态
        """

        self.nav_plan = None

    def clear_navigation_plan(self):
        """
        @description : 清除当前导航路径
        """

        with self.data_lock:

            self.nav_plan = None

    def create_navigation_plan(self, payload):
        """
        @description : 从当前机器人位置规划导航路径
        @param payload : 目标点及地图代次
        """

        with self.data_lock:

            self.nav_plan = None

            if not self.manual_ready():

                raise RuntimeError(
                    "请先应用初始位姿"
                )

            revision = self.manual_revision

            if payload.get("revision") != revision:

                raise RuntimeError(
                    "地图已切换，请重新选择目标"
                )

            goal = [
                payload.get("x"),
                payload.get("y")
            ]

            if not all(
                type(v) in (int, float)
                and math.isfinite(v)
                for v in goal
            ):

                raise RuntimeError("目标坐标无效")

            # 目标航向角，单位rad。
            # 兼容未提供航向角的旧版规划请求。
            goal_yaw = payload.get("yaw")

            if goal_yaw is not None:

                if (
                    type(goal_yaw) not in (int, float)
                    or not math.isfinite(goal_yaw)
                ):

                    raise RuntimeError("目标朝向无效")

                goal_yaw = math.atan2(
                    math.sin(goal_yaw),
                    math.cos(goal_yaw)
                )

            data = dict(self.map_data)

            start = list(self.pose["value"])

        # 不占用地图锁执行路径搜索。
        result = plan_path(
            data,
            start,
            goal
        )

        with self.data_lock:

            if (
                not self.manual_ready()
                or self.manual_revision != revision
            ):

                raise RuntimeError("定位状态发生变化")

            if math.dist(
                self.pose["value"][:2],
                start[:2]
            ) > 0.03:

                raise RuntimeError("规划期间机器人发生移动")

            result["goal_yaw"] = goal_yaw

            result["revision"] = revision

            result["id"] = uuid.uuid4().hex

            self.nav_plan = result

    def get_navigation_plan(self):
        """
        @description : 获取路径及当前有效状态
        """

        with self.data_lock:

            if self.nav_plan is None:

                return None

            plan = dict(self.nav_plan)

            if plan["revision"] != self.manual_revision:

                return None

            plan["valid"] = (
                self.manual_ready()
                and math.dist(
                    self.pose["value"][:2],
                    plan["start"]
                ) <= 0.10
            )

            return plan
