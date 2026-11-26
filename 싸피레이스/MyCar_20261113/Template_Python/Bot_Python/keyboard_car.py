"""
키보드로 차를 직접 조종하는 클라이언트 (로컬 연습/대결용, 제출용 아님)

  python keyboard_car.py wasd     -> W/S 가속·브레이크(후진), A/D 조향
  python keyboard_car.py arrows   -> ↑/↓ 가속·브레이크(후진), ←/→ 조향

  - 실행한 순서대로 비어 있는 차(Car1 -> Car2)를 맡는다.
  - 연결되면 차를 세워 두고 기다리다가 F8 을 누르는 순간 출발한다.
    (클라이언트가 연결된 뒤라 시뮬레이터 내장 F8 키보드 모드는 동작하지 않음)
  - 2인 플레이는 같은 폴더의 2인플레이.bat 을 더블클릭.
  - 키 입력은 창 포커스와 상관없이 읽는다.
  - 다른 터미널에서 봇(V2.py 등)을 실행하면 사람 vs 봇 대결도 된다.
"""
import sys
import time
import ctypes
from DrivingInterface.drive_controller import DrivingController, airsim

VK_F8 = 0x77

KEYMAPS = {
    "wasd":   {"up": 0x57, "down": 0x53, "left": 0x41, "right": 0x44},   # W S A D
    "arrows": {"up": 0x26, "down": 0x28, "left": 0x25, "right": 0x27},   # ↑ ↓ ← →
}

_user32 = ctypes.windll.user32


def key_down(vk):
    return bool(_user32.GetAsyncKeyState(vk) & 0x8000)


class KeyboardClient(DrivingController):
    def __init__(self, keymap):
        self.keys = KEYMAPS[keymap]
        self.keymap_name = keymap
        self.steer = 0.0
        super().set_enable_api_control(True)
        super().__init__()
        print("[Keyboard] {} -> {}".format(keymap.upper(), self.player_name))

    def run(self):
        # F8 을 누를 때까지 브레이크로 세워 두고 대기 -> 두 사람이 동시에 출발
        print("[Keyboard] {} 준비 완료. F8 을 누르면 출발합니다.".format(self.player_name))
        hold = airsim.CarControls()
        hold.throttle, hold.steering, hold.brake = 0.0, 0.0, 1.0
        while not key_down(VK_F8):
            self.client.setCarControls(hold, self.player_name)
            time.sleep(0.03)
        print("[Keyboard] {} 출발!".format(self.player_name))
        return super().run()

    def freeze_reset(self, client, time_stamp):
        # 원본은 속도가 1초간 똑같으면 시뮬레이터 전체를 reset 한다.
        # 사람이 멈춰 있을 때 경기가 초기화되지 않도록 끈다.
        self.freeze_time_stamp = 0

    def control_driving(self, car_controls, sensing_info):
        spd = sensing_info.speed
        up = key_down(self.keys["up"])
        down = key_down(self.keys["down"])
        left = key_down(self.keys["left"])
        right = key_down(self.keys["right"])

        # 조향: 누르는 동안 서서히 꺾이고, 떼면 서서히 복귀
        if left and not right:
            self.steer = max(-1.0, self.steer - 0.25)
        elif right and not left:
            self.steer = min(1.0, self.steer + 0.25)
        else:
            self.steer *= 0.4
            if abs(self.steer) < 0.05:
                self.steer = 0.0
        # 고속에서 핸들을 덜 꺾이게 해 스핀 방지
        cap = 1.0 if spd < 60 else max(0.35, 60.0 / spd)
        steering = max(-cap, min(cap, self.steer))

        throttle, brake = 0.0, 0.0
        if up and not down:
            throttle = 1.0
        elif down and not up:
            if spd > 2:
                brake = 1.0          # 전진 중이면 브레이크
            else:
                throttle = -0.7      # 멈춰 있으면 후진
        elif not up and not down and abs(spd) > 1:
            throttle = 0.0           # 아무것도 안 누르면 관성 주행

        car_controls.steering = float(steering)
        car_controls.throttle = float(throttle)
        car_controls.brake = float(brake)
        return car_controls

    def set_player_name(self):
        return ""


if __name__ == '__main__':
    keymap = sys.argv[1].lower() if len(sys.argv) > 1 else "wasd"
    if keymap not in KEYMAPS:
        print("사용법: python keyboard_car.py [wasd|arrows]")
        sys.exit(1)
    print("[Keyboard] Start ({})".format(keymap))
    client = KeyboardClient(keymap)
    return_code = client.run()
    print("[Keyboard] End")
    sys.exit(return_code)
