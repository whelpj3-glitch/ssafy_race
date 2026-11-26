import math
import numpy as np
from DrivingInterface.drive_controller import DrivingController

# =====================================================================
#  v3 : 트랙3(SSAFY) / 트랙4(Germany) 동시 대비
#
#  [라인]  전방 120m 를 6m 간격 지점으로 나누고, 각 지점의 횡위치를
#          DP(동적계획법)로 결정한다.  비용 = 경로 곡률^2 의 합
#          -> 코너는 자연스럽게 아웃-인-아웃, 연속 코너는 인->아웃->인 전환
#          -> 장애물/상대차 위치는 통과 불가 영역으로 두고 가장 부드러운 길을 찾음
#  [속도]  선택된 라인의 곡률 + 200m 앞 중앙선 곡률로 구간별 한계속도를 구하고
#          제동거리를 역산 -> 직선에서는 최대 가속, 코너 직전에 늦게 강하게 제동
#  [조향]  Pure Pursuit 로 계획된 라인을 추종
#  [복구]  막히면 원하는 방향 반대로 꺾고 후진 / 역주행 감지
# =====================================================================


class DrivingClient(DrivingController):
    def __init__(self):
        # =========================================================== #
        #  Area for member variables =============================== #
        # =========================================================== #
        # Editing area starts from here
        #

        self.is_debug = False

        # api or keyboard
        self.enable_api_control = True # True(Controlled by code) /False(Controlled by keyboard)
        super().set_enable_api_control(self.enable_api_control)

        self.setup_v3()

        #
        # Editing area ends
        # ==========================================================#
        super().__init__()

    # ================================================================== #
    #  설정 / 상태
    # ================================================================== #
    def setup_v3(self):
        # 차량 모델 (추정치)
        self.WHEEL_BASE = 2.7
        self.MAX_WHEEL_DEG = 40.0

        # 속도
        self.A_LAT = 8.5              # 코너 허용 횡가속도 (m/s^2)
        self.A_BRAKE = 7.5            # 제동 감속도 (m/s^2) - 늦게 제동
        self.V_MAX = 300.0            # 사실상 제한 없음 (직선 최대 가속)
        self.V_MIN = 28.0             # 아무리 급한 곳도 이 속도까지는 허용 (km/h)
        self.HEAD_W = 0.5             # 현재 진행방향 보정 곡률을 속도계획에 반영하는 비율
        self.A_AVOID = 12.0           # 직선 위 회피 기동 허용 횡가속도 (m/s^2)
        self.SMOOTH_PASSES = 2        # 속도 계산용 라인 다듬기 횟수

        # 라인 계획
        self.DS = 6.0                 # 지점 간격 (m)
        self.N = 20                   # 지점 수 -> 120m
        self.GRID = 0.5               # 횡위치 해상도 (m)
        self.EDGE_MARGIN = 1.6        # 도로 끝 ~ 차 중심 최소 거리
        self.OBS_HALF = 1.0
        self.OPP_HALF = 1.4
        self.CAR_HALF = 1.25
        self.MARGIN = 1.1             # 장애물과의 여유 간격 (커브 안에서는 +CURVE_MARGIN)
        self.CURVE_MARGIN = 0.4
        self.OBS_REACH = 6.0          # 장애물 앞뒤로 이 거리 안의 지점은 통과 불가 처리

        # 상태
        self.state = 0
        self.state_ticks = 0
        self.stuck_ticks = 0
        self.recover_try = 0
        self.reverse_steer = 0.0
        self.has_moved = False
        self.obs_memory = []
        self.prev_plan = None         # (s 배열, y 배열)
        self.last_heading = 0.0
        self.wrong_way_ticks = 0
        self.grid_cache = {}

    # ================================================================== #
    #  기하 : 중앙선 복원
    # ================================================================== #
    def centerline(self, angles, d0):
        """중앙선 위의 누적거리 s 에 대한 (x, y, heading) 보간 테이블을 만든다.
        원점 = 차를 중앙선에 투영한 점, +x = 현재 도로 방향, +y = 오른쪽"""
        heads = [0.0]
        for a in angles:
            prev = heads[-1]
            d = (a - prev + 180.0) % 360.0 - 180.0
            heads.append(prev + d)                     # 각도 연속화
        heads = np.radians(np.array(heads))
        lens = np.array([max(d0, 0.5)] + [10.0] * len(angles))
        s_knot = np.concatenate([[0.0], np.cumsum(lens)])
        xs = np.concatenate([[0.0], np.cumsum(lens * np.cos(heads))])
        ys = np.concatenate([[0.0], np.cumsum(lens * np.sin(heads))])
        s_mid = s_knot[:-1] + lens / 2.0
        return s_knot, xs, ys, s_mid, heads

    @staticmethod
    def center_xy(cl, s):
        s_knot, xs, ys, s_mid, heads = cl
        x = np.interp(s, s_knot, xs)
        y = np.interp(s, s_knot, ys)
        h = np.interp(s, s_mid, heads)
        return x, y, h

    @staticmethod
    def center_kappa(cl, s, ds=4.0):
        s_knot, xs, ys, s_mid, heads = cl
        return (np.interp(s + ds, s_mid, heads) - np.interp(s - ds, s_mid, heads)) / (2.0 * ds)

    # ================================================================== #
    #  장애물 / 상대차
    # ================================================================== #
    def collect_obstacles(self, sensing_info, spd):
        moved = spd / 3.6 * 0.1
        cur = [(o['dist'], o['to_middle'], self.OBS_HALF) for o in sensing_info.track_forward_obstacles]
        mem = []
        for d, m, hw in self.obs_memory:
            nd = d - moved
            if nd < -6.0:
                continue
            if any(abs(c[0] - nd) < 4.0 and abs(c[1] - m) < 1.0 for c in cur):
                continue
            mem.append((nd, m, hw))
        self.obs_memory = [c for c in cur if c[0] < 10.0] + mem
        obs = cur + mem

        for opp in sensing_info.opponent_cars_info:
            d, om, ov = opp['dist'], opp['to_middle'], opp['speed']
            if -7.0 < d < 8.0:
                obs.append((d, om, self.OPP_HALF))
            elif d >= 8.0:
                closing = (spd - ov) / 3.6
                if closing > 0.5:
                    t = (d - 5.0) / closing
                    meet = spd / 3.6 * t + 5.0
                    if meet < self.DS * self.N:
                        obs.append((meet, om, self.OPP_HALF))
                        obs.append((d, om, self.OPP_HALF))
        return obs

    # ================================================================== #
    #  DP 레이싱 라인
    # ================================================================== #
    def plan_line(self, cl, tm, heading_deg, lim, obstacles):
        DS, N = self.DS, self.N
        G = self.GRID
        n = int(lim / G)
        key = (n,)
        if key not in self.grid_cache:
            Y = np.arange(-n, n + 1) * G
            D = Y[:, None, None] - 2.0 * Y[None, :, None] + Y[None, None, :]   # y_{k-1} - 2y_k + y_{k+1}
            self.grid_cache[key] = (Y, D)
        Y, D = self.grid_cache[key]
        M = len(Y)

        s = np.arange(N + 1) * DS
        kc = self.center_kappa(cl, s)

        # 지점별 노드 비용 (장애물, 이전 계획과의 차이, 중앙 선호 약간)
        node = np.zeros((N + 1, M))
        node += 2e-6 * Y[None, :] ** 2
        blocked_any = False
        for d, m, hw in obstacles:
            if d < -6.0 or d > s[-1] + self.OBS_REACH:
                continue
            k_here = abs(float(self.center_kappa(cl, max(0.0, d))))
            need = hw + self.CAR_HALF + self.MARGIN + self.CURVE_MARGIN * min(1.0, k_here * 25.0)
            ks = np.where(np.abs(s - d) <= self.OBS_REACH)[0]
            if len(ks) == 0:
                continue
            gap = np.abs(Y - m)
            hard = gap < need
            soft = np.clip(need + 1.0 - gap, 0.0, None) ** 2 * 2e-4
            for k in ks:
                node[k] += np.where(hard, 1.0, 0.0) + soft
            blocked_any = True
        if self.prev_plan is not None:
            ps, py = self.prev_plan
            prev_y = np.interp(s, ps, py, left=py[0], right=py[-1])
            node += 3e-6 * (Y[None, :] - prev_y[:, None]) ** 2

        # 곡률 비용 : (kc/(1-kc*y) + y'') ^ 2
        #   오른쪽(+y)으로 도는 코너에서 +y 는 안쪽 -> 반경 감소, -y 는 바깥 -> 반경 증가
        inv = 1.0 / (DS * DS)
        y_prev0 = tm - DS * math.tan(math.radians(max(-60.0, min(60.0, heading_deg))))
        y0 = tm
        keff = lambda k, y: k / np.maximum(0.25, 1.0 - k * y)

        # 1단계 : y1 선택 (y_{-1}, y0 고정)
        k0 = kc[0]
        c1 = (keff(k0, y0) + (y_prev0 - 2 * y0 + Y) * inv) ** 2 + node[1]
        # 2단계 : (y1, y2)
        k1 = kc[1]
        C = c1[:, None] + (keff(k1, Y[:, None]) + (y0 - 2 * Y[:, None] + Y[None, :]) * inv) ** 2 + node[2][None, :]
        back = []
        for k in range(2, N):
            kk = kc[k]
            curv = (keff(kk, Y[None, :, None]) + D * inv) ** 2                 # [h, i, j]
            tot = C[:, :, None] + curv                                         # 이전 (h,i) + 전이
            arg = np.argmin(tot, axis=0)                                       # [i, j]
            C = np.take_along_axis(tot, arg[None, :, :], axis=0)[0] + node[k + 1][None, :]
            back.append(arg)

        i, j = np.unravel_index(np.argmin(C), C.shape)
        idx = [j, i]
        for arg in reversed(back):
            h = arg[idx[-1], idx[-2]]
            idx.append(h)
        idx = idx[::-1]                                                        # y1 .. yN
        ys = np.concatenate([[y0], Y[np.array(idx)]])
        blocked = bool(C[i, j] >= 1.0)
        self.y_prev0 = y_prev0
        return s, ys, kc, blocked, blocked_any

    # ================================================================== #
    #  속도 계획
    # ================================================================== #
    def speed_target(self, s, ys, kc, angles, d0, road_half, spd_now):
        DS = self.DS
        # 1) 계획된 라인의 곡률 (0~120m)
        #    DP 라인은 0.5m 격자라 계단 모양 -> 실제 차가 지나갈 부드러운 라인으로 다듬은 뒤 곡률 계산
        #    (계단 하나를 곡률로 보면 장애물만 나와도 과하게 감속함)
        ysm = ys.astype(float).copy()
        for _ in range(self.SMOOTH_PASSES):
            p = np.concatenate([[2 * ysm[0] - ysm[1]], ysm, [2 * ysm[-1] - ysm[-2]]])
            ysm = (p[:-2] + 2 * p[1:-1] + p[2:]) / 4.0
            ysm[0] = ys[0]
        ypp = np.zeros_like(ysm)
        ypp[1:-1] = (ysm[:-2] - 2 * ysm[1:-1] + ysm[2:]) / (DS * DS)
        # 현재 차 방향을 라인으로 바로잡는 데 필요한 곡률 (코너 출구에서 너무 이른 가속 방지)
        ypp[0] = self.HEAD_W * (self.y_prev0 - 2 * ysm[0] + ysm[1]) / (DS * DS)
        k_road = kc / np.maximum(0.25, 1.0 - kc * ysm)
        kp = np.abs(k_road + ypp)
        # 코너 자체 곡률은 이웃 최댓값 사용 (코너 최고 곡률이 깎이지 않게)
        kr = np.abs(k_road)
        kp = np.maximum(kp, np.maximum(kr, np.maximum(np.roll(kr, 1), np.roll(kr, -1))))
        kp = np.maximum(kp, 1e-4)
        # 직선 위 회피(차선 이동)는 짧고 과감하게 -> 코너보다 높은 횡가속도 허용
        a_lim = np.where(kr < 0.008, self.A_AVOID, self.A_LAT)
        v_c = np.maximum(self.V_MIN / 3.6, np.sqrt(a_lim / kp))
        v_allow = np.sqrt(v_c ** 2 + 2.0 * self.A_BRAKE * np.maximum(0.0, s - 2.0))
        v = float(v_allow.min()) * 3.6
        # 지금 속도에서 각 지점 한계속도까지 줄이려면 필요한 감속도 -> 브레이크 세기 결정에 사용
        v_now = max(0.0, spd_now) / 3.6
        a_need = float(np.max((v_now ** 2 - v_c ** 2) / (2.0 * np.maximum(1.0, s - 2.0))))

        # 2) 120m 이후 ~ 200m : 중앙선 곡률 (라인 효과 반영해 반경 보정)
        heads = [0.0] + list(angles)
        for k in range(1, len(heads) - 1):
            dist = d0 + 10.0 * (k - 1)
            if dist < s[-1]:
                continue
            turn = abs((heads[k + 1] - heads[k - 1] + 180) % 360 - 180)
            if turn < 2:
                continue
            kap = math.radians(turn) / 20.0
            r_eff = 1.0 / kap + 0.8 * road_half
            vc = max(self.V_MIN / 3.6, math.sqrt(self.A_LAT * r_eff))
            v = min(v, math.sqrt(vc ** 2 + 2.0 * self.A_BRAKE * max(0.0, dist - 3.0)) * 3.6)
            a_need = max(a_need, (v_now ** 2 - vc ** 2) / (2.0 * max(1.0, dist - 3.0)))
        return min(v, self.V_MAX), a_need

    def max_wheel_deg(self, spd):
        v = abs(spd)
        if v < 40:
            f = 1.0 - 0.3 * v / 40.0
        elif v < 120:
            f = 0.7 - 0.1 * (v - 40) / 80.0
        else:
            f = 0.6
        return self.MAX_WHEEL_DEG * f

    # ================================================================== #
    #  메인 제어
    # ================================================================== #
    def control_driving(self, car_controls, sensing_info):

        # =========================================================== #
        # Area for writing code about driving rule ================= #
        # =========================================================== #
        # Editing area starts from here
        #

        if self.is_debug:
            print("=========================================================")
            print("[MyCar] to middle: {}".format(sensing_info.to_middle))

            print("[MyCar] collided: {}".format(sensing_info.collided))
            print("[MyCar] car speed: {} km/h".format(sensing_info.speed))

            print("[MyCar] is moving forward: {}".format(sensing_info.moving_forward))
            print("[MyCar] moving angle: {}".format(sensing_info.moving_angle))
            print("[MyCar] lap_progress: {}".format(sensing_info.lap_progress))

            print("[MyCar] track_forward_angles: {}".format(sensing_info.track_forward_angles))
            print("[MyCar] track_forward_obstacles: {}".format(sensing_info.track_forward_obstacles))
            print("[MyCar] opponent_cars_info: {}".format(sensing_info.opponent_cars_info))
            print("[MyCar] distance_to_way_points: {}".format(sensing_info.distance_to_way_points))
            print("=========================================================")

        ###########################################################################

        spd = sensing_info.speed
        tm = sensing_info.to_middle
        angles = sensing_info.track_forward_angles
        if spd > 8:
            self.has_moved = True

        road_half = self.half_road_limit - self.CAR_HALF
        lim = max(1.0, road_half - self.EDGE_MARGIN)
        v_ms = max(0.0, spd) / 3.6

        wps = sensing_info.distance_to_way_points
        d0 = math.sqrt(max(0.0, wps[0] ** 2 - tm ** 2)) if wps else 5.0

        # ---- 차체 방향 (도로 기준 +오른쪽) ----
        ma = sensing_info.moving_angle
        vel_head = ma if sensing_info.moving_forward else ((ma + 360) % 360 - 180)
        if abs(spd) < 3:
            heading = self.last_heading
        else:
            heading = vel_head if spd >= 0 else ((vel_head + 360) % 360 - 180)
            self.last_heading = heading

        # ---- 라인 계획 ----
        cl = self.centerline(angles, d0)
        obstacles = self.collect_obstacles(sensing_info, spd)
        s, ys, kc, blocked, has_obs = self.plan_line(cl, max(-lim, min(lim, tm)), heading, lim, obstacles)
        # 다음 틱에서 쓸 이전 계획 (이동거리만큼 당김)
        self.prev_plan = (s - v_ms * 0.1, ys)

        # ---- 조향 : Pure Pursuit ----
        look = min(30.0, max(8.0, 6.0 + 0.4 * v_ms))
        ty_off = float(np.interp(look, s, ys))
        cx, cy, ch = self.center_xy(cl, look)
        tx = float(cx) - ty_off * math.sin(float(ch))
        ty = float(cy) + ty_off * math.cos(float(ch))
        dx, dy = tx, ty - tm
        h = math.radians(heading)
        lx = dx * math.cos(h) + dy * math.sin(h)
        ly = -dx * math.sin(h) + dy * math.cos(h)
        ld = max(1.0, math.hypot(lx, ly))
        alpha = math.atan2(ly, lx)
        wheel = math.degrees(math.atan2(2.0 * self.WHEEL_BASE * math.sin(alpha), ld))
        steer = max(-1.0, min(1.0, wheel / self.max_wheel_deg(spd)))

        # ---- 속도 ----
        v_target, a_need = self.speed_target(s, ys, kc, angles, d0, road_half, spd)
        if blocked:
            # [수정] 피할 공간이 없을 때 즉시 35km/h 로 떨어뜨리지 않고,
            #        막힌 지점까지 남은 거리로 서서히 감속
            bd = max(0.0, self.block_s - 8.0)
            v_block = math.sqrt((30.0 / 3.6) ** 2 + 2.0 * self.A_BRAKE * bd) * 3.6
            v_target = min(v_target, v_block)
            a_need = max(a_need, ((v_ms ** 2) - (30.0 / 3.6) ** 2) / (2.0 * max(1.0, bd)))
        for opp in sensing_info.opponent_cars_info:
            if 0 < opp['dist'] < 15.0 and abs(opp['to_middle'] - tm) < 2.6 and abs(ys[2] - opp['to_middle']) < 2.6:
                v_target = min(v_target, opp['speed'] + (opp['dist'] - 8.0) * 2.0)
        if abs(tm) > lim + 0.5:
            # 라인 허용 폭을 넘어 바깥으로 밀리는 중 -> 도로 폭에 비례해 감속
            v_target = min(v_target, 25.0 + 4.0 * road_half)

        err = v_target - spd
        if err > 2.0:
            throttle, brake = 1.0, 0.0                       # 직선: 가차없이 풀가속
        elif err > -3.0:
            throttle, brake = 0.5, 0.0
        else:
            throttle, brake = 0.0, min(1.0, 0.3 + (-err) * 0.04)
        # 핸들을 크게 꺾은 상태에서는 가속을 제한 (타이어 그립을 조향에 사용)
        if spd > 40 and abs(steer) > 0.35 and throttle > 0.5:
            throttle = 0.5

        # ---- 막힘 감지 & 복구 ----
        if self.state == 0:
            if self.has_moved and abs(spd) < 4 and throttle > 0.3:
                self.stuck_ticks += 1
            elif sensing_info.collided and abs(spd) < 15:
                self.stuck_ticks += 2
            else:
                self.stuck_ticks = max(0, self.stuck_ticks - 1)
            if spd > 25:
                self.recover_try = 0
            if self.stuck_ticks >= 8:
                self.state, self.state_ticks, self.stuck_ticks = 1, 0, 0
                self.recover_try += 1
                want = steer if abs(steer) > 0.1 else (-1.0 if tm > 0 else 1.0)
                self.reverse_steer = -1.0 if want > 0 else 1.0
                self.prev_plan = None

        if self.state == 1:
            self.state_ticks += 1
            steer, throttle, brake = self.reverse_steer, -0.8, 0.0
            if self.state_ticks >= 10 + 5 * min(self.recover_try, 3) or (spd < -14 and self.state_ticks > 6):
                self.state, self.state_ticks = 2, 0
        elif self.state == 2:
            self.state_ticks += 1
            throttle, brake = 0.0, 1.0
            if spd > -1.5 or self.state_ticks > 10:
                self.state, self.state_ticks = 0, 0

        # ---- 역주행 ----
        if self.state == 0 and self.has_moved:
            if abs(heading) > 100 and spd > 3:
                self.wrong_way_ticks += 1
            else:
                self.wrong_way_ticks = 0
            if self.wrong_way_ticks > 5:
                steer = 1.0 if heading < 0 else -1.0
                throttle, brake = 0.6, 0.0

        if not self.has_moved and abs(spd) < 5:
            steer = 0.0

        car_controls.steering = float(steer)
        car_controls.throttle = float(throttle)
        car_controls.brake = float(brake)

        if self.is_debug:
            print("[MyCar] steer:{:.2f} thr:{:.2f} brk:{:.2f} v_target:{:.0f} line@{:.0f}m:{:+.2f} state:{}"
                  .format(car_controls.steering, car_controls.throttle, car_controls.brake,
                          v_target, look, ty_off, self.state))

        #
        # Editing area ends
        # ==========================================================#
        return car_controls


    # ============================
    # If you have NOT changed the <settings.json> file
    # ===> player_name = ""
    #
    # If you changed the <settings.json> file
    # ===> player_name = "My car name" (specified in the json file)  ex) Car1
    # ============================
    def set_player_name(self):
        player_name = ""
        return player_name


if __name__ == '__main__':
    print("[MyCar] Start Bot! (PYTHON)")

    client = DrivingClient()
    return_code = client.run()

    print("[MyCar] End Bot! (PYTHON)")

    exit(return_code)
