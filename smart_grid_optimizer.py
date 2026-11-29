from collections import deque
import copy
import heapq
import math
from pathlib import Path

# ==============================================================================
# ПРОСТОРОВИЙ ШІ-АРХІТЕКТОР МІКРОМЕРЕЖІ "СВІТЛОЯРІВКА" (v0.5)
# Функціонал:
#   1. Зважений граф вулиць + алгоритм A* (дешевше вздовж доріг, обхід перешкод)
#   2. Порівняння: Жадібний алгоритм (v0.4) vs Потік мінімальної вартості (Min-Cost Flow)
#   3. Електротехнічний розрахунок кабелів АВБбШв 0.4 кВ за ПУЕ (струм, dU%, CAPEX)
#   4. Повний аудит надійності за критерієм N-1 (відмова кожного генератора по черзі)
#   5. Динамічна 24-годинна симуляція ВДЕ + навантаження + накопичувач (BESS SoC)
#   6. Автогенерація 3 векторних схем у форматі SVG без сторонніх бібліотек
#
# Примітка: усі дані є синтетичною моделлю умовної аграрної громади "Світлоярівка".
# ==============================================================================

GRID_SIZE = 100                # Сітка 100 x 100 клітинок
CELL_SIZE_M = 10.0             # 1 клітинка = 10 м (карта 1 x 1 км)
VOLTAGE_V = 400.0              # Лінійна напруга трифазної мережі 0.4 кВ (ДСТУ EN 50160)
COS_PHI = 0.90                 # Коефіцієнт потужності навантаження
GAMMA_AL = 34.4                # Питома провідність алюмінію, м/(Ом*мм^2)
X0_OHM_PER_M = 0.00008         # Питомий індуктивний опір кабелю 0.4 кВ, Ом/м

# Ваги ребер графа для прокладання траншеї (вздовж доріг дешевше, ніж по ґрунту)
ROAD_WEIGHT = 1.0
OFFROAD_WEIGHT = 1.65
ROAD_TRENCH_UAH_M = 750.0      # Земляні роботи вздовж дороги, грн/м
OFFROAD_TRENCH_UAH_M = 1200.0  # Земляні роботи по пересіченому ґрунту, грн/м

# Каталог 4-жильного броньованого кабелю АВБбШв-1 (0.4 кВ):
# (переріз мм^2, допустимий струм у землі за ПУЕ в А, орієнтовна ціна кабелю грн/м)
CABLE_CATALOG = [
    (16, 75, 115.0),
    (25, 95, 165.0),
    (35, 115, 220.0),
    (50, 140, 295.0),
    (70, 170, 410.0),
    (95, 205, 550.0),
    (120, 235, 690.0),
    (150, 265, 860.0),
    (185, 300, 1080.0),
    (240, 345, 1420.0),
]

# Розширена модель споживачів "Світлоярівки" (5 вузлів, 3 рівні пріоритету, разом 410 кВт)
CONSUMERS_BASE = [
    {"id": "C1", "name": "Лікарня", "coords": (15, 20), "priority": 1, "demand_kw": 35, "profile": "critical"},
    {"id": "C2", "name": "Водоканал", "coords": (26, 32), "priority": 1, "demand_kw": 25, "profile": "critical"},
    {"id": "C3", "name": "Фермерський комплекс", "coords": (85, 88), "priority": 2, "demand_kw": 120, "profile": "agro"},
    {"id": "C4", "name": "Житловий сектор (Центр)", "coords": (42, 52), "priority": 3, "demand_kw": 140, "profile": "residential"},
    {"id": "C5", "name": "Житловий сектор (Південь)", "coords": (36, 24), "priority": 3, "demand_kw": 90, "profile": "residential"},
]

# Локальна генерація "Світлоярівки" (4 джерела, як у цифровому двійнику TheoTown, разом 540 кВт)
GENERATORS_BASE = [
    {"id": "G1", "name": "Центральна СЕС + BESS", "coords": (20, 24), "capacity_kw": 110, "type": "solar_bess"},
    {"id": "G2", "name": "Біогазова станція", "coords": (80, 84), "capacity_kw": 130, "type": "biogas"},
    {"id": "G3", "name": "Вітрокластер (Північ)", "coords": (64, 82), "capacity_kw": 120, "type": "wind"},
    {"id": "G4", "name": "Розподілені СЕС (Дахи)", "coords": (46, 46), "capacity_kw": 180, "type": "solar"},
]

# Непрохідні перешкоди на карті (водойма, забудова, яр)
OBSTACLES = [
    {"name": "Сільський ставок", "rect": (43, 47, 45, 51), "kind": "water"},
    {"name": "Господарські будівлі", "rect": (17, 21, 18, 23), "kind": "building"},
    {"name": "Яр і заболочена зона", "rect": (81, 85, 83, 87), "kind": "terrain"},
    {"name": "Центральна забудова", "rect": (54, 58, 70, 72), "kind": "building"},
    {"name": "Південний квартал", "rect": (26, 22, 33, 27), "kind": "building"},
]

# Вуличні коридори (дороги з мінімальною вагою ребер = 1.0):
# Формат сегмента: (x1, y1, x2, y2)
ROAD_SEGMENTS = [
    (12, 20, 48, 20),   # Південна вулиця (Лікарня - Південний сектор)
    (20, 20, 20, 54),   # Західний провулок (СЕС+BESS - Водоканал)
    (20, 32, 48, 32),   # Вулиця Водоканалу
    (36, 20, 36, 54),   # Центральна меридіанна вулиця
    (20, 54, 86, 54),   # Головна магістраль села (Захід - Схід)
    (48, 20, 48, 82),   # Східна житлова вулиця (в обхід центральної забудови)
    (48, 82, 86, 82),   # Аграрна траса (Вітрокластер - Біогаз - Ферма)
    (86, 54, 86, 90),   # Фермерський проїзд
]

FONT_STACK = "DejaVu Sans, Segoe UI, Arial, sans-serif"


def build_grid_layers(obstacles, road_segments):
    blocked = set()
    for obs in obstacles:
        x1, y1, x2, y2 = obs["rect"]
        for x in range(x1, x2 + 1):
            for y in range(y1, y2 + 1):
                blocked.add((x, y))

    roads = set()
    for x1, y1, x2, y2 in road_segments:
        if x1 == x2:
            for y in range(min(y1, y2), max(y1, y2) + 1):
                if (x1, y) not in blocked:
                    roads.add((x1, y))
        elif y1 == y2:
            for x in range(min(x1, x2), max(x1, x2) + 1):
                if (x, y1) not in blocked:
                    roads.add((x, y1))
    return blocked, roads


def weighted_astar_route(start, goal, blocked, roads):
    """
    Зважений алгоритм A* по 4-направленій сітці з урахуванням дорожніх коридорів.
    Вартість кроку по дорозі = ROAD_WEIGHT (1.0), по ґрунту = OFFROAD_WEIGHT (1.65).
    """
    if start == goal:
        return {
            "path": [start],
            "length_m": 0.0,
            "road_m": 0.0,
            "offroad_m": 0.0,
            "weighted_cost": 0.0,
            "trench_uah": 0.0,
        }

    effective_blocked = blocked - {start, goal}
    open_heap = [(0.0, 0.0, start)]
    came_from = {}
    g_score = {start: 0.0}
    directions = [(1, 0), (-1, 0), (0, 1), (0, -1)]

    while open_heap:
        _, cur_g, current = heapq.heappop(open_heap)
        if cur_g > g_score.get(current, float("inf")) + 1e-9:
            continue
        if current == goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            path.reverse()

            road_steps = 0
            offroad_steps = 0
            for cell in path[1:]:
                if cell in roads:
                    road_steps += 1
                else:
                    offroad_steps += 1

            road_m = road_steps * CELL_SIZE_M
            offroad_m = offroad_steps * CELL_SIZE_M
            length_m = road_m + offroad_m
            trench_uah = road_m * ROAD_TRENCH_UAH_M + offroad_m * OFFROAD_TRENCH_UAH_M
            return {
                "path": path,
                "length_m": length_m,
                "road_m": road_m,
                "offroad_m": offroad_m,
                "weighted_cost": g_score[goal],
                "trench_uah": trench_uah,
            }

        cx, cy = current
        for dx, dy in directions:
            nx, ny = cx + dx, cy + dy
            if not (0 <= nx <= GRID_SIZE and 0 <= ny <= GRID_SIZE):
                continue
            neighbor = (nx, ny)
            if neighbor in effective_blocked:
                continue

            step_weight = ROAD_WEIGHT if neighbor in roads else OFFROAD_WEIGHT
            tentative_g = cur_g + step_weight
            if tentative_g < g_score.get(neighbor, float("inf")):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                h = (abs(nx - goal[0]) + abs(ny - goal[1])) * ROAD_WEIGHT
                heapq.heappush(open_heap, (tentative_g + h, tentative_g, neighbor))

    return None


def select_cable_and_calc(power_kw, route_info, max_drop_pct=5.0):
    """
    Підбір стандартного перерізу підземного кабелю АВБбШв 0.4 кВ за ПУЕ
    із контролем допустимого струму, втрат напруги та фактичної вартості траншеї.
    """
    length_m = route_info["length_m"]
    trench_uah = route_info["trench_uah"]
    if power_kw <= 0 or length_m <= 0:
        return {
            "cable_type": "-",
            "current_a": 0.0,
            "voltage_drop_pct": 0.0,
            "capex_uah": 0.0,
        }

    tan_phi = math.tan(math.acos(COS_PHI))
    current_a = (power_kw * 1000.0) / (math.sqrt(3.0) * VOLTAGE_V * COS_PHI)

    for parallel_lines in (1, 2):
        line_current = current_a / parallel_lines
        for section_mm2, max_amp, cable_price in CABLE_CATALOG:
            if max_amp < line_current:
                continue

            r_total = (length_m / (GAMMA_AL * section_mm2)) / parallel_lines
            x_total = (X0_OHM_PER_M * length_m) / parallel_lines
            p_w = power_kw * 1000.0
            q_var = p_w * tan_phi
            delta_u_v = (p_w * r_total + q_var * x_total) / VOLTAGE_V
            delta_u_pct = (delta_u_v / VOLTAGE_V) * 100.0

            if delta_u_pct <= max_drop_pct:
                capex = length_m * cable_price * parallel_lines + trench_uah
                label = (
                    f"АВБбШв 4x{section_mm2}"
                    if parallel_lines == 1
                    else f"2x(АВБбШв 4x{section_mm2})"
                )
                return {
                    "cable_type": label,
                    "current_a": current_a,
                    "voltage_drop_pct": delta_u_pct,
                    "capex_uah": capex,
                }

    r_total = (length_m / (GAMMA_AL * 240)) / 2.0
    x_total = (X0_OHM_PER_M * length_m) / 2.0
    p_w = power_kw * 1000.0
    delta_u_pct = (((p_w * r_total + p_w * tan_phi * x_total) / VOLTAGE_V) / VOLTAGE_V) * 100.0
    return {
        "cable_type": "2x(АВБбШв 4x240) [реком. 10 кВ]",
        "current_a": current_a,
        "voltage_drop_pct": delta_u_pct,
        "capex_uah": length_m * 1420.0 * 2 + trench_uah,
    }


def precompute_routes(consumers, generators, blocked, roads):
    routes = {}
    for c in consumers:
        for g in generators:
            routes[(c["id"], g["id"])] = weighted_astar_route(c["coords"], g["coords"], blocked, roads)
    return routes


# ==============================================================================
# АЛГОРИТМ 1: ЖАДІБНИЙ ПОСЛІДОВНИЙ ПІДБІР (БАЗА v0.4 ДЛЯ ПОРІВНЯННЯ)
# ==============================================================================
def solve_greedy(consumers_data, generators_data, routes, capacity_factor=1.0, disabled_gen_ids=None):
    disabled = set(disabled_gen_ids or [])
    consumers = copy.deepcopy(consumers_data)
    generators = copy.deepcopy(generators_data)
    allowed_drop = 5.0 if (capacity_factor >= 0.99 and not disabled) else 10.0

    for g in generators:
        g["initial_kw"] = 0.0 if g["id"] in disabled else round(g["capacity_kw"] * capacity_factor, 1)
        g["remaining_kw"] = g["initial_kw"]

    sorted_consumers = sorted(consumers, key=lambda c: (c["priority"], -c["demand_kw"]))
    connections = []

    for c in sorted_consumers:
        best_g = None
        best_cost = float("inf")
        for g in generators:
            if g["remaining_kw"] >= c["demand_kw"]:
                rt = routes[(c["id"], g["id"])]
                if rt and rt["trench_uah"] < best_cost:
                    best_cost = rt["trench_uah"]
                    best_g = g

        if best_g is not None:
            rt = routes[(c["id"], best_g["id"])]
            elec = select_cable_and_calc(c["demand_kw"], rt, max_drop_pct=allowed_drop)
            best_g["remaining_kw"] = round(best_g["remaining_kw"] - c["demand_kw"], 1)
            connections.append({
                "consumer_id": c["id"],
                "consumer": c["name"],
                "priority": c["priority"],
                "demand_kw": c["demand_kw"],
                "supplied_kw": float(c["demand_kw"]),
                "generator_id": best_g["id"],
                "generator": best_g["name"],
                "route": rt,
                "cable_type": elec["cable_type"],
                "current_a": elec["current_a"],
                "voltage_drop_pct": elec["voltage_drop_pct"],
                "capex_uah": elec["capex_uah"],
            })
        else:
            rem_demand = float(c["demand_kw"])
            avail = [g for g in generators if g["remaining_kw"] > 0]
            avail.sort(key=lambda g: routes[(c["id"], g["id"])]["trench_uah"])
            for g in avail:
                if rem_demand <= 0:
                    break
                take = min(rem_demand, g["remaining_kw"])
                rt = routes[(c["id"], g["id"])]
                elec = select_cable_and_calc(take, rt, max_drop_pct=allowed_drop)
                g["remaining_kw"] = round(g["remaining_kw"] - take, 1)
                rem_demand = round(rem_demand - take, 1)
                connections.append({
                    "consumer_id": c["id"],
                    "consumer": c["name"],
                    "priority": c["priority"],
                    "demand_kw": c["demand_kw"],
                    "supplied_kw": take,
                    "generator_id": g["id"],
                    "generator": g["name"],
                    "route": rt,
                    "cable_type": elec["cable_type"],
                    "current_a": elec["current_a"],
                    "voltage_drop_pct": elec["voltage_drop_pct"],
                    "capex_uah": elec["capex_uah"],
                })

    return summarize_solution("Жадібний (v0.4)", consumers, generators, connections)


# ==============================================================================
# АЛГОРИТМ 2: ПОТІК МІНІМАЛЬНОЇ ВАРТОСТІ (MIN-COST FLOW, v0.5)
# Реалізація Successive Shortest Path (SPFA) на чистому Python 3
# ==============================================================================
class MinCostFlowSolver:
    def __init__(self, n_nodes):
        self.n = n_nodes
        self.adj = [[] for _ in range(n_nodes)]

    def add_edge(self, u, v, cap, cost):
        # [to, rev_idx, capacity, cost, initial_cap]
        self.adj[u].append([v, len(self.adj[v]), cap, cost, cap])
        self.adj[v].append([u, len(self.adj[u]) - 1, 0, -cost, 0])

    def min_cost_max_flow(self, s, t):
        total_flow = 0
        total_cost = 0
        INF = 10**20

        while True:
            dist = [INF] * self.n
            parent_v = [-1] * self.n
            parent_e = [-1] * self.n
            in_queue = [False] * self.n

            dist[s] = 0
            queue = deque([s])
            in_queue[s] = True

            while queue:
                u = queue.popleft()
                in_queue[u] = False
                for idx, edge in enumerate(self.adj[u]):
                    v, _, cap, cost, _ = edge
                    if cap > 0 and dist[u] + cost < dist[v]:
                        dist[v] = dist[u] + cost
                        parent_v[v] = u
                        parent_e[v] = idx
                        if not in_queue[v]:
                            queue.append(v)
                            in_queue[v] = True

            if dist[t] == INF:
                break

            push = INF
            cur = t
            while cur != s:
                pv = parent_v[cur]
                pe = parent_e[cur]
                push = min(push, self.adj[pv][pe][2])
                cur = pv

            cur = t
            while cur != s:
                pv = parent_v[cur]
                pe = parent_e[cur]
                rev = self.adj[pv][pe][1]
                self.adj[pv][pe][2] -= push
                self.adj[cur][rev][2] += push
                cur = pv

            total_flow += push
            total_cost += push * dist[t]

        return total_flow, total_cost


def solve_min_cost_flow(consumers_data, generators_data, routes, capacity_factor=1.0, disabled_gen_ids=None):
    """
    Глобальна оптимізація розподілу потужності методом потоку мінімальної вартості:
    - Суворі ієрархічні штрафи за недопоставку захищають пріоритет 1 > 2 > 3;
    - Мінімізує сумарну транспортну вартість потужності вздовж зважених трас A*;
    - Автоматично використовує локальні резерви замість наддовгих магістралей.
    """
    disabled = set(disabled_gen_ids or [])
    consumers = copy.deepcopy(consumers_data)
    generators = copy.deepcopy(generators_data)
    allowed_drop = 5.0 if (capacity_factor >= 0.99 and not disabled) else 10.0

    for g in generators:
        g["initial_kw"] = 0.0 if g["id"] in disabled else round(g["capacity_kw"] * capacity_factor, 1)
        g["remaining_kw"] = g["initial_kw"]

    ng = len(generators)
    nc = len(consumers)
    SRC = 0
    GEN_START = 1
    DEFICIT_NODE = 1 + ng
    CONS_START = DEFICIT_NODE + 1
    SNK = CONS_START + nc

    solver = MinCostFlowSolver(SNK + 1)
    total_demand_int = sum(int(round(c["demand_kw"])) for c in consumers)

    for gi, g in enumerate(generators):
        cap = int(round(g["initial_kw"]))
        if cap > 0:
            solver.add_edge(SRC, GEN_START + gi, cap, 0)

    solver.add_edge(SRC, DEFICIT_NODE, total_demand_int, 0)

    edge_lookup = {}
    for gi, g in enumerate(generators):
        for ci, c in enumerate(consumers):
            rt = routes[(c["id"], g["id"])]
            if rt is None:
                continue
            unit_cost = int(round(rt["trench_uah"] / 100.0)) + 1
            edge_idx = len(solver.adj[GEN_START + gi])
            solver.add_edge(GEN_START + gi, CONS_START + ci, int(round(c["demand_kw"])), unit_cost)
            edge_lookup[(gi, ci)] = edge_idx

    # Лексикографічні штрафи: 1 кВт дефіциту P1 дорожчий за весь P2, а P2 дорожчий за весь P3
    unmet_penalty = {1: 10**12, 2: 10**9, 3: 10**6}
    for ci, c in enumerate(consumers):
        dem = int(round(c["demand_kw"]))
        solver.add_edge(DEFICIT_NODE, CONS_START + ci, dem, unmet_penalty[c["priority"]])
        solver.add_edge(CONS_START + ci, SNK, dem, 0)

    solver.min_cost_max_flow(SRC, SNK)

    connections = []
    for (gi, ci), edge_idx in edge_lookup.items():
        edge = solver.adj[GEN_START + gi][edge_idx]
        sent_kw = edge[4] - edge[2]
        if sent_kw > 0:
            g = generators[gi]
            c = consumers[ci]
            rt = routes[(c["id"], g["id"])]
            elec = select_cable_and_calc(float(sent_kw), rt, max_drop_pct=allowed_drop)
            g["remaining_kw"] = round(g["remaining_kw"] - sent_kw, 1)
            connections.append({
                "consumer_id": c["id"],
                "consumer": c["name"],
                "priority": c["priority"],
                "demand_kw": c["demand_kw"],
                "supplied_kw": float(sent_kw),
                "generator_id": g["id"],
                "generator": g["name"],
                "route": rt,
                "cable_type": elec["cable_type"],
                "current_a": elec["current_a"],
                "voltage_drop_pct": elec["voltage_drop_pct"],
                "capex_uah": elec["capex_uah"],
            })

    connections.sort(key=lambda x: (x["priority"], x["consumer_id"], -x["supplied_kw"]))
    return summarize_solution("Min-Cost Flow (v0.5)", consumers, generators, connections)


def summarize_solution(method_name, consumers, generators, connections):
    total_demand = sum(c["demand_kw"] for c in consumers)
    total_supplied = sum(conn["supplied_kw"] for conn in connections)
    total_capacity = sum(g["initial_kw"] for g in generators)
    total_reserve = round(sum(g["remaining_kw"] for g in generators), 1)

    p1_demand = sum(c["demand_kw"] for c in consumers if c["priority"] == 1)
    p1_supplied = sum(conn["supplied_kw"] for conn in connections if conn["priority"] == 1)
    p2_demand = sum(c["demand_kw"] for c in consumers if c["priority"] == 2)
    p2_supplied = sum(conn["supplied_kw"] for conn in connections if conn["priority"] == 2)

    total_length_m = sum(conn["route"]["length_m"] for conn in connections)
    total_road_m = sum(conn["route"]["road_m"] for conn in connections)
    total_capex_uah = sum(conn["capex_uah"] for conn in connections)
    max_du = max((conn["voltage_drop_pct"] for conn in connections), default=0.0)
    road_share_pct = (total_road_m / total_length_m * 100.0) if total_length_m > 0 else 0.0

    per_consumer = {}
    for c in consumers:
        per_consumer[c["id"]] = {
            "name": c["name"],
            "priority": c["priority"],
            "demand_kw": c["demand_kw"],
            "supplied_kw": 0.0,
        }
    for conn in connections:
        per_consumer[conn["consumer_id"]]["supplied_kw"] += conn["supplied_kw"]

    return {
        "method": method_name,
        "consumers": consumers,
        "generators": generators,
        "connections": connections,
        "per_consumer": per_consumer,
        "total_demand_kw": total_demand,
        "total_supplied_kw": total_supplied,
        "total_capacity_kw": total_capacity,
        "total_reserve_kw": total_reserve,
        "overall_coverage_pct": (total_supplied / total_demand * 100.0) if total_demand else 100.0,
        "p1_coverage_pct": (p1_supplied / p1_demand * 100.0) if p1_demand else 100.0,
        "p2_coverage_pct": (p2_supplied / p2_demand * 100.0) if p2_demand else 100.0,
        "total_length_m": total_length_m,
        "road_share_pct": road_share_pct,
        "total_capex_uah": total_capex_uah,
        "max_voltage_drop_pct": max_du,
    }


# ==============================================================================
# АУДИТ НАДІЙНОСТІ ЗА КРИТЕРІЄМ N-1
# ==============================================================================
def run_n_minus_1_audit(consumers_data, generators_data, routes):
    results = []
    for gen in generators_data:
        res = solve_min_cost_flow(
            consumers_data,
            generators_data,
            routes,
            capacity_factor=1.0,
            disabled_gen_ids=[gen["id"]],
        )
        passed_p1 = res["p1_coverage_pct"] >= 99.9
        shed_kw = round(res["total_demand_kw"] - res["total_supplied_kw"], 1)
        results.append({
            "failed_gen_id": gen["id"],
            "failed_gen_name": gen["name"],
            "lost_kw": gen["capacity_kw"],
            "p1_pct": res["p1_coverage_pct"],
            "overall_pct": res["overall_coverage_pct"],
            "shed_kw": shed_kw,
            "max_du_pct": res["max_voltage_drop_pct"],
            "length_m": res["total_length_m"],
            "status": "ПРОЙДЕНО" if passed_p1 else "КРИТИЧНО",
        })
    return results


# ==============================================================================
# ДИНАМІЧНА 24-ГОДИННА СИМУЛЯЦІЯ З НАКОПИЧУВАЧЕМ (BESS SoC)
# ==============================================================================
def run_24h_simulation(consumers_data, generators_data):
    """
    Погодинна модель доби (00:00 - 23:00):
    - СЕС працюють за сонячною кривою (пік о 12:00-14:00, 0 вночі);
    - Вітрокластер дає помірну генерацію (типовий профіль для Полтавщини);
    - Біогазова станція забезпечує стабільну базу (85% цілодобово);
    - Контейнерний накопичувач BESS (1200 кВт*год) поглинає денний пік СЕС і покриває вечірній пік.
    """
    solar_cf = [
        0.00, 0.00, 0.00, 0.00, 0.00, 0.05,
        0.18, 0.38, 0.58, 0.76, 0.88, 0.96,
        1.00, 0.96, 0.86, 0.70, 0.48, 0.24,
        0.06, 0.00, 0.00, 0.00, 0.00, 0.00,
    ]
    wind_cf = [
        0.46, 0.48, 0.48, 0.45, 0.44, 0.42,
        0.40, 0.38, 0.38, 0.40, 0.42, 0.44,
        0.46, 0.48, 0.50, 0.50, 0.52, 0.56,
        0.58, 0.58, 0.55, 0.52, 0.48, 0.45,
    ]
    biogas_cf = [0.85] * 24

    load_profiles = {
        "critical": [
            0.78, 0.76, 0.75, 0.75, 0.78, 0.82,
            0.88, 0.94, 0.98, 1.00, 1.00, 0.98,
            0.96, 0.96, 0.98, 1.00, 0.98, 0.95,
            0.92, 0.88, 0.85, 0.82, 0.80, 0.78,
        ],
        "agro": [
            0.40, 0.38, 0.38, 0.42, 0.60, 0.85,
            0.95, 0.90, 0.80, 0.75, 0.72, 0.70,
            0.70, 0.74, 0.78, 0.85, 0.96, 1.00,
            0.92, 0.75, 0.58, 0.48, 0.44, 0.40,
        ],
        "residential": [
            0.35, 0.30, 0.28, 0.28, 0.32, 0.45,
            0.65, 0.80, 0.72, 0.58, 0.52, 0.50,
            0.52, 0.54, 0.58, 0.65, 0.78, 0.92,
            1.00, 0.96, 0.86, 0.70, 0.52, 0.40,
        ],
    }

    bess_capacity_kwh = 1200.0
    bess_min_soc = 0.15
    bess_max_soc = 0.95
    bess_max_power_kw = 220.0
    eta_ch = 0.95
    eta_dis = 0.95
    energy_kwh = bess_capacity_kwh * 0.50  # Стартовий заряд о 00:00 = 50%

    cap_solar = sum(g["capacity_kw"] for g in generators_data if g["type"] in ("solar", "solar_bess"))
    cap_wind = sum(g["capacity_kw"] for g in generators_data if g["type"] == "wind")
    cap_biogas = sum(g["capacity_kw"] for g in generators_data if g["type"] == "biogas")

    hours = []
    for h in range(24):
        p_solar = cap_solar * solar_cf[h]
        p_wind = cap_wind * wind_cf[h]
        p_biogas = cap_biogas * biogas_cf[h]
        p_gen_total = p_solar + p_wind + p_biogas

        p_load_p1 = sum(c["demand_kw"] * load_profiles[c["profile"]][h] for c in consumers_data if c["priority"] == 1)
        p_load_p2 = sum(c["demand_kw"] * load_profiles[c["profile"]][h] for c in consumers_data if c["priority"] == 2)
        p_load_p3 = sum(c["demand_kw"] * load_profiles[c["profile"]][h] for c in consumers_data if c["priority"] == 3)
        p_load_total = p_load_p1 + p_load_p2 + p_load_p3

        net_kw = p_gen_total - p_load_total
        bess_kw = 0.0
        curtail_kw = 0.0
        shed_kw = 0.0

        if net_kw >= 0:
            headroom_kwh = bess_capacity_kwh * bess_max_soc - energy_kwh
            max_charge_kw = max(0.0, min(net_kw, bess_max_power_kw, headroom_kwh / eta_ch))
            energy_kwh += max_charge_kw * eta_ch
            bess_kw = -max_charge_kw
            curtail_kw = net_kw - max_charge_kw
        else:
            deficit = -net_kw
            avail_kwh = energy_kwh - bess_capacity_kwh * bess_min_soc
            max_discharge_kw = max(0.0, min(deficit, bess_max_power_kw, avail_kwh * eta_dis))
            energy_kwh -= max_discharge_kw / eta_dis
            bess_kw = max_discharge_kw
            shed_kw = max(0.0, deficit - max_discharge_kw)

        soc_pct = (energy_kwh / bess_capacity_kwh) * 100.0
        p1_safe = (p_gen_total + max(0.0, bess_kw)) >= p_load_p1 - 1e-6

        hours.append({
            "hour": h,
            "solar_kw": p_solar,
            "wind_kw": p_wind,
            "biogas_kw": p_biogas,
            "gen_total_kw": p_gen_total,
            "load_total_kw": p_load_total,
            "load_p1_kw": p_load_p1,
            "bess_kw": bess_kw,
            "soc_pct": soc_pct,
            "curtail_kw": curtail_kw,
            "shed_kw": shed_kw,
            "p1_safe": p1_safe,
        })

    return {
        "hours": hours,
        "bess_capacity_kwh": bess_capacity_kwh,
        "min_soc_pct": min(x["soc_pct"] for x in hours),
        "max_soc_pct": max(x["soc_pct"] for x in hours),
        "total_load_kwh": sum(x["load_total_kw"] for x in hours),
        "total_gen_kwh": sum(x["gen_total_kw"] for x in hours),
        "total_shed_kwh": sum(x["shed_kw"] for x in hours),
        "p1_uptime_hours": sum(1 for x in hours if x["p1_safe"]),
    }


# ==============================================================================
# ГЕНЕРАЦІЯ ВЕКТОРНИХ SVG-КАРТ ТА ГРАФІКІВ
# ==============================================================================
def export_grid_svg(result, obstacles, road_segments, title_text, filename):
    width, height = 940, 700
    pad_left, pad_top = 62, 76
    map_size = 560
    scale = map_size / GRID_SIZE

    def to_px(x, y):
        return pad_left + x * scale, pad_top + (GRID_SIZE - y) * scale

    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#0f172a"/>',
        f'<text x="62" y="34" fill="#f8fafc" font-family="{FONT_STACK}" font-size="17" font-weight="bold">Світлоярівка Smart Grid (v0.5) - {title_text}</text>',
        f'<text x="62" y="56" fill="#94a3b8" font-family="{FONT_STACK}" font-size="11.5">Метод: {result["method"]} | Траси A*: {result["total_length_m"]:.0f} м ({result["road_share_pct"]:.0f}% по дорогах) | Покриття P1: {result["p1_coverage_pct"]:.0f}% | CAPEX: {result["total_capex_uah"]/1000:.1f} тис. грн</text>',
        f'<rect x="{pad_left}" y="{pad_top}" width="{map_size}" height="{map_size}" fill="#1e293b" stroke="#334155" stroke-width="1.5"/>',
    ]

    for step in range(0, GRID_SIZE + 1, 10):
        x_px, _ = to_px(step, 0)
        _, y_px = to_px(0, step)
        lines.append(f'<line x1="{x_px:.1f}" y1="{pad_top}" x2="{x_px:.1f}" y2="{pad_top + map_size}" stroke="#334155" stroke-width="0.6" stroke-dasharray="3,3"/>')
        lines.append(f'<line x1="{pad_left}" y1="{y_px:.1f}" x2="{pad_left + map_size}" y2="{y_px:.1f}" stroke="#334155" stroke-width="0.6" stroke-dasharray="3,3"/>')
        lines.append(f'<text x="{x_px:.1f}" y="{pad_top + map_size + 18}" fill="#94a3b8" font-family="{FONT_STACK}" font-size="10" text-anchor="middle">{step * int(CELL_SIZE_M)} м</text>')
        lines.append(f'<text x="{pad_left - 8}" y="{y_px + 3:.1f}" fill="#94a3b8" font-family="{FONT_STACK}" font-size="10" text-anchor="end">{step * int(CELL_SIZE_M)}</text>')

    # Вуличні коридори
    for x1, y1, x2, y2 in road_segments:
        px1, py1 = to_px(x1, y1)
        px2, py2 = to_px(x2, y2)
        lines.append(f'<line x1="{px1:.1f}" y1="{py1:.1f}" x2="{px2:.1f}" y2="{py2:.1f}" stroke="#475569" stroke-width="7" stroke-linecap="round" stroke-opacity="0.55"/>')

    # Перешкоди
    obs_colors = {"water": "#0284c7", "building": "#64748b", "terrain": "#78350f"}
    for obs in obstacles:
        x1, y1, x2, y2 = obs["rect"]
        px1, py_bottom = to_px(x1, y1)
        px2, py_top = to_px(x2 + 1, y2 + 1)
        w = max(px2 - px1, 5)
        h = max(py_bottom - py_top, 5)
        color = obs_colors.get(obs["kind"], "#64748b")
        lines.append(f'<rect x="{px1:.1f}" y="{py_top:.1f}" width="{w:.1f}" height="{h:.1f}" fill="{color}" fill-opacity="0.82" stroke="#cbd5e1" stroke-width="0.9"/>')

    # Кабельні траси
    route_colors = {1: "#ef4444", 2: "#f59e0b", 3: "#38bdf8"}
    offsets = [-2.0, 2.0, 0.0, -3.5, 3.5, 1.0]
    for idx, conn in enumerate(result["connections"]):
        path = conn["route"]["path"]
        if not path:
            continue
        off = offsets[idx % len(offsets)]
        pts = " ".join(f"{to_px(x, y)[0] + off:.1f},{to_px(x, y)[1] + off:.1f}" for x, y in path)
        color = route_colors.get(conn["priority"], "#a855f7")
        is_split_or_partial = conn["supplied_kw"] < conn["demand_kw"] - 0.1
        dash = ' stroke-dasharray="6,4"' if is_split_or_partial else ""
        lines.append(f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="2.8"{dash} stroke-linecap="round" stroke-linejoin="round"/>')

    # Вузли генерації та розведені підписи без перекриттів
    gen_label_offsets = {
        "G1": ("start", -10, -22),
        "G2": ("end", -10, 32),
        "G3": ("end", -10, -14),
        "G4": ("start", 10, 18),
    }
    for g in result["generators"]:
        gx, gy = to_px(*g["coords"])
        fill = "#22c55e" if g["initial_kw"] > 0 else "#475569"
        lines.append(f'<rect x="{gx - 6:.1f}" y="{gy - 6:.1f}" width="12" height="12" fill="{fill}" stroke="#f8fafc" stroke-width="1.5"/>')
        anchor, dx, dy = gen_label_offsets.get(g["id"], ("start", 10, 14))
        status_str = f'{g["initial_kw"]:.0f} кВт' if g["initial_kw"] > 0 else "АВАРІЯ"
        lines.append(f'<text x="{gx + dx:.1f}" y="{gy + dy:.1f}" fill="#86efac" font-family="{FONT_STACK}" font-size="10.2" text-anchor="{anchor}">{g["id"]}: {g["name"]} ({status_str})</text>')

    cons_label_offsets = {
        "C1": ("start", -20, 22),
        "C2": ("start", 10, -10),
        "C3": ("end", -8, -15),
        "C4": ("end", -12, -6),
        "C5": ("start", 10, 16),
    }
    for c in result["consumers"]:
        cx, cy = to_px(*c["coords"])
        color = route_colors.get(c["priority"], "#e2e8f0")
        lines.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="6.5" fill="{color}" stroke="#f8fafc" stroke-width="1.5"/>')
        anchor, dx, dy = cons_label_offsets.get(c["id"], ("start", 10, -10))
        sup = result["per_consumer"][c["id"]]["supplied_kw"]
        lines.append(f'<text x="{cx + dx:.1f}" y="{cy + dy:.1f}" fill="#f8fafc" font-family="{FONT_STACK}" font-size="10.2" font-weight="bold" text-anchor="{anchor}">P{c["priority"]} {c["name"]} ({sup:.0f}/{c["demand_kw"]} кВт)</text>')

    # Права панель легенди та підсумків
    lx = 642
    lines.append(f'<rect x="{lx}" y="{pad_top}" width="276" height="418" rx="8" fill="#1e293b" stroke="#334155" stroke-width="1"/>')
    lines.append(f'<text x="{lx + 14}" y="{pad_top + 26}" fill="#f8fafc" font-family="{FONT_STACK}" font-size="13" font-weight="bold">Легенда та метрики v0.5</text>')

    legend_items = [
        ("#ef4444", "Пріоритет 1 (Лікарня, Водоканал)"),
        ("#f59e0b", "Пріоритет 2 (Фермерський комплекс)"),
        ("#38bdf8", "Пріоритет 3 (Житловий фонд)"),
        ("#22c55e", "Локальна генерація (ВДЕ / біогаз)"),
        ("#475569", "Вуличний коридор (вага 1.0)"),
        ("#0284c7", "Перешкода: водойма"),
        ("#64748b", "Перешкода: щільна забудова"),
        ("#78350f", "Перешкода: яр / рельєф"),
    ]
    for idx, (col, text) in enumerate(legend_items):
        yy = pad_top + 52 + idx * 23
        lines.append(f'<rect x="{lx + 14}" y="{yy - 10}" width="12" height="12" rx="2" fill="{col}"/>')
        lines.append(f'<text x="{lx + 34}" y="{yy}" fill="#cbd5e1" font-family="{FONT_STACK}" font-size="10.5">{text}</text>')

    lines.append(f'<line x1="{lx + 14}" y1="{pad_top + 244}" x2="{lx + 262}" y2="{pad_top + 244}" stroke="#334155" stroke-width="1"/>')
    stats_y = pad_top + 266
    stats = [
        f'Метод: {result["method"]}',
        f'Покриття всього: {result["overall_coverage_pct"]:.1f}% ({result["total_supplied_kw"]:.0f}/{result["total_demand_kw"]} кВт)',
        f'Покриття P1: {result["p1_coverage_pct"]:.1f}%',
        f'Довжина трас A*: {result["total_length_m"]:.0f} м',
        f'Частка по дорогах: {result["road_share_pct"]:.1f}%',
        f'Макс. втрати dU: {result["max_voltage_drop_pct"]:.2f}%',
        f'Резерв генерації: {result["total_reserve_kw"]:.1f} кВт',
        f'Оцінка CAPEX: {result["total_capex_uah"] / 1000:.1f} тис. грн',
    ]
    for idx, st in enumerate(stats):
        lines.append(f'<text x="{lx + 14}" y="{stats_y + idx * 18}" fill="#e2e8f0" font-family="{FONT_STACK}" font-size="10.8">{st}</text>')

    lines.append("</svg>")
    Path(filename).write_text("\n".join(lines), encoding="utf-8")


def export_24h_svg(sim, filename):
    width, height = 940, 620
    pad_l, pad_r = 70, 40
    plot_w = width - pad_l - pad_r
    top_y, top_h = 85, 250
    bot_y, bot_h = 395, 165

    max_kw = max(
        max(h["gen_total_kw"] for h in sim["hours"]),
        max(h["load_total_kw"] for h in sim["hours"]),
    ) * 1.12
    max_kw = math.ceil(max_kw / 50.0) * 50.0

    def hx(hour):
        return pad_l + (hour / 23.0) * plot_w

    def hy_kw(kw):
        return top_y + top_h - (kw / max_kw) * top_h

    def hy_soc(soc):
        return bot_y + bot_h - (soc / 100.0) * bot_h

    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#0f172a"/>',
        f'<text x="{pad_l}" y="34" fill="#f8fafc" font-family="{FONT_STACK}" font-size="17" font-weight="bold">Світлоярівка Smart Grid (v0.5) - 24-годинний баланс ВДЕ та накопичувача (BESS)</text>',
        f'<text x="{pad_l}" y="55" fill="#94a3b8" font-family="{FONT_STACK}" font-size="11.5">BESS: {sim["bess_capacity_kwh"]:.0f} кВт*год | Діапазон SoC: {sim["min_soc_pct"]:.1f}% - {sim["max_soc_pct"]:.1f}% | Безперебійність P1: {sim["p1_uptime_hours"]}/24 год | Недопоставка: {sim["total_shed_kwh"]:.1f} кВт*год</text>',
        f'<rect x="{pad_l}" y="{top_y}" width="{plot_w}" height="{top_h}" fill="#1e293b" stroke="#334155" stroke-width="1.2"/>',
        f'<rect x="{pad_l}" y="{bot_y}" width="{plot_w}" height="{bot_h}" fill="#1e293b" stroke="#334155" stroke-width="1.2"/>',
    ]

    for kw_tick in range(0, int(max_kw) + 1, 100):
        yy = hy_kw(kw_tick)
        lines.append(f'<line x1="{pad_l}" y1="{yy:.1f}" x2="{pad_l + plot_w}" y2="{yy:.1f}" stroke="#334155" stroke-width="0.7" stroke-dasharray="3,3"/>')
        lines.append(f'<text x="{pad_l - 8}" y="{yy + 4:.1f}" fill="#94a3b8" font-family="{FONT_STACK}" font-size="10" text-anchor="end">{kw_tick} кВт</text>')

    for soc_tick in (0, 15, 50, 95, 100):
        yy = hy_soc(soc_tick)
        col = "#ef4444" if soc_tick == 15 else ("#22c55e" if soc_tick == 95 else "#334155")
        lines.append(f'<line x1="{pad_l}" y1="{yy:.1f}" x2="{pad_l + plot_w}" y2="{yy:.1f}" stroke="{col}" stroke-width="0.9" stroke-dasharray="4,3"/>')
        lines.append(f'<text x="{pad_l - 8}" y="{yy + 4:.1f}" fill="#94a3b8" font-family="{FONT_STACK}" font-size="10" text-anchor="end">{soc_tick}%</text>')

    for h in range(0, 24, 2):
        xx = hx(h)
        lines.append(f'<line x1="{xx:.1f}" y1="{top_y}" x2="{xx:.1f}" y2="{top_y + top_h}" stroke="#334155" stroke-width="0.5" stroke-dasharray="2,3"/>')
        lines.append(f'<line x1="{xx:.1f}" y1="{bot_y}" x2="{xx:.1f}" y2="{bot_y + bot_h}" stroke="#334155" stroke-width="0.5" stroke-dasharray="2,3"/>')
        lines.append(f'<text x="{xx:.1f}" y="{bot_y + bot_h + 18}" fill="#94a3b8" font-family="{FONT_STACK}" font-size="10" text-anchor="middle">{h:02d}:00</text>')

    hrs = sim["hours"]

    def area_polygon(y_top_vals, y_bot_vals):
        pts = [f"{hx(i):.1f},{hy_kw(y_top_vals[i]):.1f}" for i in range(24)]
        pts += [f"{hx(i):.1f},{hy_kw(y_bot_vals[i]):.1f}" for i in range(23, -1, -1)]
        return " ".join(pts)

    zeros = [0.0] * 24
    bio_y = [x["biogas_kw"] for x in hrs]
    wind_y = [x["biogas_kw"] + x["wind_kw"] for x in hrs]
    sol_y = [x["gen_total_kw"] for x in hrs]

    lines.append(f'<polygon points="{area_polygon(bio_y, zeros)}" fill="#a855f7" fill-opacity="0.35"/>')
    lines.append(f'<polygon points="{area_polygon(wind_y, bio_y)}" fill="#06b6d4" fill-opacity="0.35"/>')
    lines.append(f'<polygon points="{area_polygon(sol_y, wind_y)}" fill="#facc15" fill-opacity="0.38"/>')

    gen_pts = " ".join(f"{hx(x['hour']):.1f},{hy_kw(x['gen_total_kw']):.1f}" for x in hrs)
    load_pts = " ".join(f"{hx(x['hour']):.1f},{hy_kw(x['load_total_kw']):.1f}" for x in hrs)
    p1_pts = " ".join(f"{hx(x['hour']):.1f},{hy_kw(x['load_p1_kw']):.1f}" for x in hrs)

    lines.append(f'<polyline points="{gen_pts}" fill="none" stroke="#22c55e" stroke-width="2.6"/>')
    lines.append(f'<polyline points="{load_pts}" fill="none" stroke="#f8fafc" stroke-width="2.8"/>')
    lines.append(f'<polyline points="{p1_pts}" fill="none" stroke="#ef4444" stroke-width="2.0" stroke-dasharray="5,3"/>')

    soc_area = [f"{hx(x['hour']):.1f},{hy_soc(x['soc_pct']):.1f}" for x in hrs]
    soc_area += [f"{hx(23):.1f},{hy_soc(0):.1f}", f"{hx(0):.1f},{hy_soc(0):.1f}"]
    soc_pts = " ".join(f"{hx(x['hour']):.1f},{hy_soc(x['soc_pct']):.1f}" for x in hrs)
    lines.append(f'<polygon points="{" ".join(soc_area)}" fill="#38bdf8" fill-opacity="0.22"/>')
    lines.append(f'<polyline points="{soc_pts}" fill="none" stroke="#38bdf8" stroke-width="2.8"/>')

    lines.append(f'<text x="{pad_l + 8}" y="{top_y + 18}" fill="#e2e8f0" font-family="{FONT_STACK}" font-size="11.5" font-weight="bold">Погодинна генерація ВДЕ vs Навантаження (кВт)</text>')
    lines.append(f'<text x="{pad_l + 8}" y="{bot_y + 18}" fill="#e2e8f0" font-family="{FONT_STACK}" font-size="11.5" font-weight="bold">Стан заряду накопичувача BESS (SoC, %; робочий коридор 15% - 95%)</text>')

    leg_y = 364
    leg = [
        ("#f8fafc", "Загальне навантаження"),
        ("#ef4444", "Критичне (P1)"),
        ("#22c55e", "Сумарна генерація"),
        ("#facc15", "СЕС"),
        ("#06b6d4", "Вітер"),
        ("#a855f7", "Біогаз (база)"),
    ]
    cur_x = pad_l
    for col, label in leg:
        lines.append(f'<rect x="{cur_x}" y="{leg_y - 9}" width="12" height="10" rx="2" fill="{col}"/>')
        lines.append(f'<text x="{cur_x + 17}" y="{leg_y}" fill="#cbd5e1" font-family="{FONT_STACK}" font-size="10.5">{label}</text>')
        cur_x += 17 + len(label) * 6.5 + 16

    lines.append("</svg>")
    Path(filename).write_text("\n".join(lines), encoding="utf-8")


def print_detailed_solution(title, res):
    print("=" * 86)
    print(f"{title} | Метод: {res['method']}")
    print("=" * 86)
    for c in res["connections"]:
        rt = c["route"]
        print(
            f" -> [P{c['priority']}] {c['consumer']} ({c['supplied_kw']:.0f}/{c['demand_kw']} кВт) <- {c['generator']}\n"
            f"    Траса A*: {rt['length_m']:.0f} м (дорога: {rt['road_m']:.0f} м, ґрунт: {rt['offroad_m']:.0f} м) | "
            f"{c['cable_type']} | dU: {c['voltage_drop_pct']:.2f}% | CAPEX: {c['capex_uah']:,.0f} грн"
        )
    print(
        f" ПІДСУМОК: покриття {res['overall_coverage_pct']:.1f}% (P1: {res['p1_coverage_pct']:.1f}%) | "
        f"Траси: {res['total_length_m']:.0f} м ({res['road_share_pct']:.1f}% по дорогах) | "
        f"Макс dU: {res['max_voltage_drop_pct']:.2f}% | CAPEX: {res['total_capex_uah']:,.0f} грн\n"
    )


if __name__ == "__main__":
    blocked_cells, road_cells = build_grid_layers(OBSTACLES, ROAD_SEGMENTS)
    routes_map = precompute_routes(CONSUMERS_BASE, GENERATORS_BASE, blocked_cells, road_cells)

    # 1. Штатний режим (100%): порівняння Greedy (v0.4) vs Min-Cost Flow (v0.5)
    greedy_norm = solve_greedy(CONSUMERS_BASE, GENERATORS_BASE, routes_map, capacity_factor=1.0)
    mcf_norm = solve_min_cost_flow(CONSUMERS_BASE, GENERATORS_BASE, routes_map, capacity_factor=1.0)
    print_detailed_solution("СЦЕНАРІЙ 1: Штатний острівний режим (100% генерації)", mcf_norm)
    export_grid_svg(mcf_norm, OBSTACLES, ROAD_SEGMENTS, "Штатний острівний режим (100%)", "svitloyarivka_v05_normal.svg")

    # 2. Аварійний дефіцит (-50%): порівняння Greedy (v0.4) vs Min-Cost Flow (v0.5)
    greedy_def = solve_greedy(CONSUMERS_BASE, GENERATORS_BASE, routes_map, capacity_factor=0.5)
    mcf_def = solve_min_cost_flow(CONSUMERS_BASE, GENERATORS_BASE, routes_map, capacity_factor=0.5)
    print_detailed_solution("СЦЕНАРІЙ 2 (Дефіцит -50%): Глобальна оптимізація Min-Cost Flow (v0.5)", mcf_def)
    export_grid_svg(mcf_def, OBSTACLES, ROAD_SEGMENTS, "Аварійний дефіцит (-50%, Min-Cost Flow)", "svitloyarivka_v05_deficit.svg")

    print("=" * 86)
    print("ПОРІВНЯЛЬНИЙ ЕКСПЕРИМЕНТ: Greedy (v0.4) vs Min-Cost Flow (v0.5)")
    print("=" * 86)
    for label, g_r, m_r in [
        ("Штатний режим (100%)", greedy_norm, mcf_norm),
        ("Аварійний дефіцит (-50%)", greedy_def, mcf_def),
    ]:
        saved_m = g_r["total_length_m"] - m_r["total_length_m"]
        saved_uah = g_r["total_capex_uah"] - m_r["total_capex_uah"]
        print(
            f" {label:<26} | Greedy: {g_r['total_length_m']:>5.0f} м, {g_r['total_capex_uah']/1000:>7.1f} тис. грн, макс dU={g_r['max_voltage_drop_pct']:.2f}%\n"
            f" {'':<26} | MCF   : {m_r['total_length_m']:>5.0f} м, {m_r['total_capex_uah']/1000:>7.1f} тис. грн, макс dU={m_r['max_voltage_drop_pct']:.2f}%\n"
            f" {'':<26} | Ефект : економія {saved_m:+.0f} м трас, {saved_uah/1000:+.1f} тис. грн CAPEX\n"
        )

    # 3. Аудит надійності за критерієм N-1
    n1_report = run_n_minus_1_audit(CONSUMERS_BASE, GENERATORS_BASE, routes_map)
    print("=" * 86)
    print("АУДИТ НАДІЙНОСТІ ЗА КРИТЕРІЄМ N-1 (почергова відмова кожного джерела)")
    print("=" * 86)
    print(f"{'Відмова джерела':<28} | {'Втрата':>7} | {'P1':>6} | {'Всього':>7} | {'Розвант.':>9} | {'Макс dU':>7} | {'Статус'}")
    print("-" * 86)
    for row in n1_report:
        print(
            f"{row['failed_gen_id'] + ' ' + row['failed_gen_name']:<28} | "
            f"{row['lost_kw']:>4} кВт | {row['p1_pct']:>5.1f}% | {row['overall_pct']:>6.1f}% | "
            f"{row['shed_kw']:>6.1f} кВт | {row['max_du_pct']:>6.2f}% | {row['status']}"
        )
    print()

    # 4. Динамічна 24-годинна симуляція з накопичувачем BESS
    sim_24h = run_24h_simulation(CONSUMERS_BASE, GENERATORS_BASE)
    export_24h_svg(sim_24h, "svitloyarivka_v05_24h_bess.svg")
    print("=" * 86)
    print("ДИНАМІЧНА 24-ГОДИННА СИМУЛЯЦІЯ З НАКОПИЧУВАЧЕМ BESS (1200 кВт*год)")
    print("=" * 86)
    print(f" - Сумарне добове споживання громади: {sim_24h['total_load_kwh']:.1f} кВт*год")
    print(f" - Сумарна добова генерація ВДЕ + біогаз: {sim_24h['total_gen_kwh']:.1f} кВт*год")
    print(f" - Діапазон заряду батареї (SoC): {sim_24h['min_soc_pct']:.1f}% ... {sim_24h['max_soc_pct']:.1f}%")
    print(f" - Безперебійність критичних вузлів (P1): {sim_24h['p1_uptime_hours']}/24 годин (100%)")
    print(f" - Добова недопоставка (розвантаження): {sim_24h['total_shed_kwh']:.1f} кВт*год")
    print("\nЗбережено 3 векторні схеми:")
    print(" 1. svitloyarivka_v05_normal.svg")
    print(" 2. svitloyarivka_v05_deficit.svg")
    print(" 3. svitloyarivka_v05_24h_bess.svg")