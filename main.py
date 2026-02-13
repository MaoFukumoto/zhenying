#!/usr/bin/env python
# -*- coding: utf-8 -*-

from __future__ import annotations

import os
import sys
import logging
import threading
from pathlib import Path
import webbrowser
import time
from typing import Optional, List
import math 

# OpenCV の HW トランスフォーム無効化（Windows 対策）
os.environ["OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS"] = "0"

# ------------------------------------------------------------
# ログ設定
# ------------------------------------------------------------
log = logging.getLogger(__name__)
logging.basicConfig(level=logging.INFO, format="[%(levelname)s] %(message)s")


# ------------------------------------------------------------
# lib フォルダを探して sys.path に追加
# ------------------------------------------------------------
def _add_repo_root_to_sys_path():
    """
    この main.py の位置から上に向かって lib/ を探し、
    見つかった階層を sys.path に追加する。
    """
    here = Path(__file__).resolve()
    p = here.parent
    for _ in range(10):
        lib_dir = p / "lib"
        if lib_dir.is_dir():
            # lib パッケージが入っているディレクトリ自体を sys.path に追加
            # 例: C:\Users\...\project\lib (中に lib\__init__.py がある)
            if str(lib_dir) not in sys.path:
                sys.path.insert(0, str(lib_dir))
                log.info("[BOOT] add lib root to sys.path: %s", lib_dir)
            return
        if p.parent == p:
            break
        p = p.parent
    log.warning("[BOOT] 上位階層に lib/ が見つかりません (__file__=%s)", here)


_add_repo_root_to_sys_path()

# ------------------------------------------------------------
# サードパーティ・自作ライブラリ import
# ------------------------------------------------------------
import tkinter as tk
from tkinter import ttk 
from remolink_agent_sdk import RemolinkAgent
from lib.toio_web_controller import ToioWebServerController
from lib.remolink_camera_manager import (
    CameraManager,
    CameraConfig,
    ShapeOverlayRenderer,
    Rect,  # 参照用に import だけしておく
)

# ------------------------------------------------------------
# カメラ設定
#   1〜3: ワイヤレスカメラ
#   4   : 有線俯瞰カメラ（常時ON）
# ------------------------------------------------------------
CAMERA_CONFIG_TABLE = {
    # 有線カメラ → Remolink カメラ1（常時ON）
    1: {
        "name": "wired",
        "device_index": 1,
        "stream_id": 1,
        "resolution": (640, 360),
        "fps": 20,
    },
    # 無線カメラ → Remolink カメラ2
    2: {
        "name": "wireless",
        "device_index": 2,
        "stream_id": 2,
        "resolution": (640, 360),
        "fps": 20,
    },
}

# ------------------------------------------------------------
# WebSocket から受け取った最新情報を保持するグローバル
#   → telemetry_loop() が 1秒ごとにまとめて Remolink に送る
# ------------------------------------------------------------
latest_toio_bat: Optional[int] = None      # 0..100    # ワイヤレス3 → Remolink カメラ4
latest_m5_bat: Optional[int] = None        # 0..100
latest_esp_distance: Optional[int] = None  # mm
latest_pose_text: str = ""                 # "x, y, theta" or "NA" or ""
latest_pose_valid: bool = False            # pose が有効かどうか

last_pose_time = 0
lost_recovery_attempted = False

TELEMETRY_INTERVAL_SEC = 1.0               # まとめ送信の周期（秒）
# ------------------------------------------------------------
# toio マット座標（仕様書より）
# ------------------------------------------------------------
TOIO_MAT_COORDS = {
    1: {"start": (34, 35),  "end": (339, 250)},  # #01
    2: {"start": (34, 251), "end": (339, 466)},  # #02
    3: {"start": (34, 467), "end": (339, 682)},  # #03
    4: {"start": (34, 683), "end": (339, 898)},  # #04
    5: {"start": (340, 35), "end": (644, 250)},  # #05
    6: {"start": (340, 251),"end": (644, 466)},  # #06
    7: {"start": (340, 467),"end": (644, 682)},  # #07
    8: {"start": (340, 683),"end": (644, 898)},  # #08
    9: {"start": (645, 35), "end": (949, 250)},  # #09
    10:{"start": (645, 251),"end": (949, 466)},  # #10
    11:{"start": (645, 467),"end": (949, 682)},  # #11
    12:{"start": (645, 683),"end": (949, 898)},  # #12
}

# マットのペア（6組）
TOIO_MAT_PAIRS = {
    "01-02": (1, 2),
    "03-04": (3, 4),
    "05-06": (5, 6),
    "07-08": (7, 8),
    "09-10": (9, 10),
    "11-12": (11, 12),
}

# 余白（mm）→ピッチ換算：1mmあたり0.7ピッチ
MARGIN_MM_DEFAULT = 30.0
MM_TO_PITCH = 0.7

# 目的地オフセット（mm のデフォルト値）
OFFSET_GAP_MM_DEFAULT   = 65.0   # マット外周から内側への距離

# ------------------------------------------------------------
# 外周巡回（パトロール）状態管理
# ------------------------------------------------------------
patrol_active = False       # 巡回中か
patrol_paused = False       # 緊急停止で中断した状態か
patrol_goals = []           # ルート全目標
patrol_index = 0            # 何番目まで通過したか
PATROL_SEGMENT_SIZE = 4     # ★ 1セグメントあたりの waypoint 数（最大4点）
PATROL_MAX_SPEED = 15       # 巡回時 target_move の max_speed 初期値
PATROL_REACH_DIST = 30      # 目的地に到達し、次の目的地を目指す誤差。大きいほど内側を周回
# 現在選択中のマットペアと安全領域
active_mat_pair_label: str | None = None
safe_area: dict | None = None   # {x_min, y_min, x_max, y_max, margin_pitch}

# 安全停止フラグ（危険領域に入ったら True にして、その後の移動を禁止）
unsafe_stop_triggered: bool = False

# 障害物検知状態（ESP距離トリガー用）
State: int = 0

# ESP(障害物検知)用ミッションID
mission_id_2 = "mission_2_esp_alert"
mission_name_2 = "障害物検知"


# RemolinkAgent / Toio controller へのグローバル参照
agent: Optional[RemolinkAgent] = None
controller: Optional[ToioWebServerController] = None

# テレメトリ送信用スレッド停止フラグ
telemetry_stop_event: Optional[threading.Event] = None

def compute_safe_area(pair_label: str, margin_mm: float) -> dict | None:
    """
    マットペア（例 "01-02"）と余白(mm)から、安全に動ける領域を計算する。
    余白は 1mm あたり 0.7ピッチで座標系に変換して、四辺から削る。
    """
    if pair_label not in TOIO_MAT_PAIRS:
        return None

    mat_id_a, mat_id_b = TOIO_MAT_PAIRS[pair_label]
    m1 = TOIO_MAT_COORDS[mat_id_a]
    m2 = TOIO_MAT_COORDS[mat_id_b]

    # 全体の矩形（仕様書どおり：m1.start が左上、m2.end が右下）
    x_min_raw = m1["start"][0]
    y_min_raw = m1["start"][1]
    x_max_raw = m2["end"][0]
    y_max_raw = m2["end"][1]

    margin_pitch = margin_mm * MM_TO_PITCH

    x_min = x_min_raw + margin_pitch
    y_min = y_min_raw + margin_pitch
    x_max = x_max_raw - margin_pitch
    y_max = y_max_raw - margin_pitch

    if x_min >= x_max or y_min >= y_max:
        # 余白が大きすぎて領域が潰れた場合
        return None

    return {
        "pair": pair_label,
        "x_min": x_min,
        "y_min": y_min,
        "x_max": x_max,
        "y_max": y_max,
        "margin_pitch": margin_pitch,
    }

def build_outer_loop_goals(pair_label: str, gap_mm: float, curve_gain: float = 1.0) -> list[dict]:
    """
    マットペア外周に沿って巡回ルートを作る。
    - 位置は矩形＋角丸め（t）
    - angle は「次の点への方向」を自動計算
    """

    if pair_label not in TOIO_MAT_PAIRS:
        return []

    mat_id_a, mat_id_b = TOIO_MAT_PAIRS[pair_label]
    m1 = TOIO_MAT_COORDS[mat_id_a]
    m2 = TOIO_MAT_COORDS[mat_id_b]

    x_min = m1["start"][0]
    y_top = m1["start"][1]
    x_max = m2["end"][0]
    y_bot = m2["end"][1]

    gap = gap_mm * MM_TO_PITCH

    # 外周からの安全オフセット
    left   = x_min + gap
    right  = x_max - gap
    top    = y_top + gap
    bottom = y_bot - gap

    # コーナーの丸め量（大きいほどゆるいカーブ）
    t = gap * curve_gain   # ここを 1.2, 1.5 などに増やすともっと大きく丸くなります

    # まず「位置」だけ定義（角を丸めた八角形＋始点に戻る）
    pts = [
        # 左上コーナー
        {"x": left,      "y": top + t},    # 左辺寄り
        {"x": left + t,  "y": top},        # 上辺寄り

        # 上辺
        {"x": right - t, "y": top},

        # 右上コーナー
        {"x": right,     "y": top + t},

        # 右辺
        {"x": right,     "y": bottom - t},

        # 右下コーナー
        {"x": right - t, "y": bottom},

        # 下辺
        {"x": left + t,  "y": bottom},

        # 左下コーナー
        {"x": left,      "y": bottom - t},

        # 左辺 → スタート近くに戻る
        {"x": left,      "y": top + t},
    ]

    goals: list[dict] = []
    n = len(pts)

    for i, p in enumerate(pts):
        x = p["x"]
        y = p["y"]
        nx = pts[(i + 1) % n]["x"]
        ny = pts[(i + 1) % n]["y"]

        dx = nx - x
        dy = ny - y
        angle_rad = math.atan2(dy, dx)
        angle_deg = (math.degrees(angle_rad) + 360.0) % 360.0

        goals.append({
            "x": int(round(x)),
            "y": int(round(y)),
            "angle": int(round(angle_deg)),
        })

    return goals

def set_active_safe_area(pair_label: str, margin_mm: float) -> None:
    """
    グローバルな安全領域を更新する。
    """
    global active_mat_pair_label, safe_area, unsafe_stop_triggered

    active_mat_pair_label = pair_label
    safe_area = compute_safe_area(pair_label, margin_mm)
    unsafe_stop_triggered = False  # マット変更時に安全停止状態をリセット

    if safe_area is None:
        log.warning("[SAFE] マット %s の安全領域を計算できませんでした", pair_label)
    else:
        log.info(
            "[SAFE] マット %s 安全領域: x=%.1f..%.1f, y=%.1f..%.1f (margin=%.1f pitch)",
            pair_label,
            safe_area["x_min"],
            safe_area["x_max"],
            safe_area["y_min"],
            safe_area["y_max"],
            safe_area["margin_pitch"],
        )


def check_pose_loss_and_recover(app):
    """toio の位置がロストした場合、自動で再開を1回だけ試みる"""
    global last_pose_time, lost_recovery_attempted
    global patrol_active, patrol_paused

    now = time.time()

    # ロスト判定：1秒以上 pose が来ていない & 巡回中
    if patrol_active and (now - last_pose_time > 1.0):
        if not lost_recovery_attempted:
            print("[RECOVERY] pose lost → auto resume attempt.")
            lost_recovery_attempted = True
            # GUI の "停止位置から再開" と同じ動作
            app.on_patrol_resume()
        else:
            print("[RECOVERY] second loss → safe stop.")
            patrol_active = False
            patrol_paused = True
            try:
                if controller:
                    controller.stop()
            except:
                pass
    # 次回チェック予約（50ms）
    app.root.after(50, lambda: check_pose_loss_and_recover(app))


# ------------------------------------------------------------
# WebSocket メッセージ受信: 値を最新状態として保持
#   ※ send_message は「緊急（障害物系）」だけここで即時実行
#     それ以外は telemetry_loop() に任せる
# ------------------------------------------------------------
def _on_ws_client_message(data: dict):
    """
    ブラウザ(toioControl.html)→Python WSメッセージ受信。

    受信タイプ:
      - type=="battery"      : toio バッテリー
      - type=="pose"         : toio 位置 (x,y,theta)
      - type=="pose_na"      : toio 位置なし
      - type=="esp_battery"  : ESP(M5) バッテリー
      - type=="esp_distance" : ESP 距離センサ値
    """
    global latest_toio_bat, latest_m5_bat, latest_esp_distance
    global latest_pose_text, latest_pose_valid
    global State, agent, mission_id_2, mission_name_2, controller
    global PATROL_SEGMENT_SIZE
    global patrol_active, patrol_paused

    #print("[WS] recv:", data)

    try:
        t = data.get("type", "")
        # --- toio Battery ---
        if t == "battery":
            v = int(data.get("toio", 0))
            v = max(0, min(100, v))
            latest_toio_bat = v
            #print(f"[WS] toio battery = {v}%")

        # --- toio 位置 ---
        elif t == "pose":
            last_pose_time = time.time()
            x = int(data.get("x", 0))
            y = int(data.get("y", 0))
            th = int(data.get("theta", 0))
            latest_pose_text = f"{x}, {y}, {th}"
            latest_pose_valid = True
            #print(f"[WS] pose = {latest_pose_text}")

            # ★ 安全領域チェック
            global unsafe_stop_triggered, safe_area
            if safe_area is not None and not unsafe_stop_triggered:
                if (
                    x < safe_area["x_min"]
                    or x > safe_area["x_max"]
                    or y < safe_area["y_min"]
                    or y > safe_area["y_max"]
                ):
                    print(
                        f"[SAFE] 危険領域に侵入: pose=({x},{y}) "
                        f"safe=({safe_area['x_min']:.1f}..{safe_area['x_max']:.1f}, "
                        f"{safe_area['y_min']:.1f}..{safe_area['y_max']:.1f})"
                    )
                    unsafe_stop_triggered = True
                    patrol_active = False      # ★ 巡回フラグも落とす
                    patrol_paused = True       # ★ 「中断状態」にする

                    try:
                        if controller is not None:
                            controller.stop()
                            print("[SAFE] controller.stop() を送信しました")
                    except Exception as e:
                        print("[SAFE] controller.stop エラー:", e)
            global patrol_goals, patrol_index

            # ★ 安全停止中は絶対に新しい移動指令を出さない
            if (
                patrol_active
                and not unsafe_stop_triggered
                and patrol_goals
                and patrol_index < len(patrol_goals)
            ):
                gx = patrol_goals[patrol_index]["x"]
                gy = patrol_goals[patrol_index]["y"]
                dx = x - gx
                dy = y - gy
                dist = (dx*dx + dy*dy) ** 0.5

                # ★ この距離以内なら waypoint 到達と判断（必要に応じて 30〜35 などに調整）
                if dist < PATROL_REACH_DIST:
                    print(f"[PATROL] reached point {patrol_index+1}")

                    # 次の waypoint へ進める（無限ループ）
                    patrol_index += 1
                    if patrol_index >= len(patrol_goals):
                        patrol_index = 0

                    next_goal = patrol_goals[patrol_index]
                    print(f"[PATROL] send next target_move: idx={patrol_index+1}, goal={next_goal}")

                    if controller is not None:
                        try:
                            controller.target_move(
                                x=next_goal["x"],
                                y=next_goal["y"],
                                angle=next_goal["angle"],
                                move_type=1,             # 後退なし
                                max_speed=PATROL_MAX_SPEED,
                                speed_type=0,
                                timeout=120,
                            )
                        except Exception as e:
                            print("[PATROL] target_move error:", e)


                    # ★ 全部回り切ったら 1周完了 → 先頭に戻して無限ループ
                    if patrol_index >= len(patrol_goals):
                        print("[PATROL] 1周完了 → 次の周回を開始します")
                        patrol_index = 0  # 先頭に戻す

                        if patrol_active and controller is not None and patrol_goals:
                            # 最初のセグメントを再送して次の周回を開始
                            start = 0
                            end = min(PATROL_SEGMENT_SIZE, len(patrol_goals))
                            segment = patrol_goals[start:end]
                            print(f"[PATROL] start next loop segment: 1〜{end}")
                            controller.multi_goto(
                                goals=segment,
                                move_type=0,
                                max_speed=20,
                                speed_type=0,
                                timeout=120,
                            )

                    
        elif t == "pose_na":
            latest_pose_text = "NA"
            latest_pose_valid = False
            #print("[WS] pose = NA")

        # --- ESP Battery ---
        elif t == "esp_battery":
            level = data.get("level")
            try:
                level = int(level)
            except Exception:
                level = None
            if level is not None:
                latest_m5_bat = level
                #print(f"[WS] ESP battery = {level}%")

        # --- ESP 距離 ---
        elif t == "esp_distance":
            try:
                dist = int(data.get("distance"))
            except Exception:
                dist = None
            latest_esp_distance = dist
            #print(f"[WS] ESP distance = {dist}")

            # ★ 距離が閾値より近いときだけは「緊急」で単発送信（従来どおり）
            if dist is not None and dist < 90 and State == 0 and agent is not None:
                controller.stop()
                patrol_active = False
                patrol_paused = True
                State = 1
                print(f"[ESP障害物検知] dist={dist} → stop + mission")
                try:
                    if controller is not None:
                        controller.stop()
                except Exception as e:
                    print("[ESP] controller.stop error:", e)
                try:
                    result = agent.create_mission_item(
                        mission_id=mission_id_2,
                        mission_name=mission_name_2,
                    )
                    mission_item_id_2 = result["mission_item_id"]
                    agent.start_mission_item(mission_item_id_2)
                except Exception:
                    import traceback
                    print("ミッション開始エラー:")
                    traceback.print_exc()

        # 緊急以外はここでは send_message しない（telemetry_loop に任せる）

    except Exception as e:
        print(f"[WS message parse error] {e}")


# ------------------------------------------------------------
# まとめ送信用ループ（1秒ごと）
#   toio / ESP の最新情報を1つの JSON にまとめて send_message
# ------------------------------------------------------------
def telemetry_loop():
    global latest_toio_bat, latest_m5_bat, latest_esp_distance
    global latest_pose_text, latest_pose_valid
    global agent, telemetry_stop_event

    log.info("[TEL] telemetry loop start (interval=%.2f sec)", TELEMETRY_INTERVAL_SEC)

    if telemetry_stop_event is None:
        telemetry_local_stop = threading.Event()
    else:
        telemetry_local_stop = telemetry_stop_event

    while not telemetry_local_stop.is_set():
        start = time.monotonic()
        try:
            if agent is not None:
                # スナップショットをローカルにコピー
                toio_bat = latest_toio_bat
                m5_bat = latest_m5_bat
                esp_dist = latest_esp_distance
                pose_text = latest_pose_text
                pose_valid = latest_pose_valid

                # 何も情報が無ければ送らない
                if any(v is not None for v in (toio_bat, m5_bat, esp_dist)) or pose_text:
                    payload = {
                        "toio_battery": toio_bat,
                        "toio_pose_text": pose_text if pose_text else None,
                        "pose_valid": pose_valid,
                        "esp_battery": m5_bat,
                        "esp_distance": esp_dist,
                        "amr_battery_text": str(toio_bat) + ", " + str(m5_bat),
                    }
                    try:
                        # まとめメッセージ名は "Status" とした（必要に応じてRA側で受け取り）
                        result = agent.send_message("Status", payload)
                        log.debug("[TEL] Status sent payload=%s result=%s", payload, result)
                    except Exception:
                        log.exception("[TEL] Status send_message error")
        except Exception:
            log.exception("[TEL] telemetry loop body error")

        # インターバル待ち
        elapsed = time.monotonic() - start
        wait_sec = max(0.0, TELEMETRY_INTERVAL_SEC - elapsed)
        telemetry_local_stop.wait(wait_sec)

    log.info("[TEL] telemetry loop end")


# ------------------------------------------------------------
# メインアプリ
# ------------------------------------------------------------
class MainApp:
    def __init__(self) -> None:
        global agent, controller, telemetry_stop_event

        # Remolink 関連
        self.agent: RemolinkAgent = RemolinkAgent.create()
        agent = self.agent  # _on_ws_client_message / telemetry_loop から参照

        self._connected: bool = False

        # カメラ管理
        self.cam_mgr: Optional[CameraManager] = None
        self.overlay_renderer: ShapeOverlayRenderer = ShapeOverlayRenderer()
        self.camera_lock = threading.Lock()

        # Toio Web コントローラ
        self.toio = ToioWebServerController(host="localhost", ws_port=8765, http_port=8000)
        controller = self.toio
        self.toio.on_client_message = _on_ws_client_message

        # Tkinter GUI
        self.root = tk.Tk()
        self.root.title("RASDK Sample Controller")

        # ワイヤレスカメラ選択 (1〜3)
        self.wireless_var = tk.IntVar(value=1)  # デフォルト: 1

        # toio マット設定
        self.mat_pair_var = tk.StringVar(value="05-06")  # デフォルト
        self.margin_mm_var = tk.StringVar(value=str(MARGIN_MM_DEFAULT))

        # 目的地オフセット (mm)
        self.offset_gap_mm_var   = tk.StringVar(value=str(OFFSET_GAP_MM_DEFAULT))

        # Toio 目的地入力
        self.toio_x_var = tk.StringVar(value="200")
        self.toio_y_var = tk.StringVar(value="200")
        self.toio_angle_var = tk.StringVar(value="0")

        # ★ 外周パス調整用
        self.curve_gain_var   = tk.StringVar(value="1.0")  # t = gap * curve_gain
        self.patrol_speed_var = tk.StringVar(value="15")   # 巡回 max_speed

        # ステータス
        self.status_var = tk.StringVar(value="起動中...")

        # ★ バッテリー表示用（初期は NA）
        self.toio_bat_var = tk.StringVar(value="toio: NA")
        self.esp_bat_var  = tk.StringVar(value="ESP: NA")

        telemetry_stop_event = threading.Event()

        self._build_gui()
        check_pose_loss_and_recover(self)
        self.on_mat_setting_changed()
        # ★ バッテリー表示の自動更新を開始
        self._update_battery_labels()
        # ウィンドウを閉じるときの処理
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

    def on_patrol_start(self):
        global patrol_active, patrol_paused, patrol_goals, patrol_index, PATROL_MAX_SPEED
        global unsafe_stop_triggered, State 
        global lost_recovery_attempted
        lost_recovery_attempted = False
        # 外周オフセット gap (mm)
        try:
            gap = float(self.offset_gap_mm_var.get())
        except Exception:
            gap = OFFSET_GAP_MM_DEFAULT
            self.offset_gap_mm_var.set(str(gap))

        # カーブ係数
        try:
            curve_gain = float(self.curve_gain_var.get())
        except Exception:
            curve_gain = 1.0
            self.curve_gain_var.set("1.0")

        # 巡回速度
        try:
            speed = int(float(self.patrol_speed_var.get()))
        except Exception:
            speed = 20
            self.patrol_speed_var.set(str(speed))
        PATROL_MAX_SPEED = speed

        pair = self.mat_pair_var.get()

        patrol_goals = build_outer_loop_goals(pair, gap, curve_gain)
        patrol_index = 0
        patrol_active = True
        patrol_paused = False
        unsafe_stop_triggered = False  # ★ 巡回を新規開始するときに安全フラグも解除
        State = 0                     # ★ ESPミッション通知も再び有効化
        if not patrol_goals:
            self.set_status("外周コースを生成できませんでした")
            return

        # ★ 最初の目標だけ target_move で送る
        first = patrol_goals[patrol_index]
        self.toio.target_move(
            x=first["x"],
            y=first["y"],
            angle=first["angle"],
            move_type=1,          # 後退なし
            max_speed=PATROL_MAX_SPEED,
            speed_type=0,
            timeout=120,
        )

        self.set_status("外周巡回を開始しました")

    def on_patrol_stop(self):
        """外周巡回をユーザー操作で停止"""
        global patrol_active, patrol_paused

        patrol_active = False
        patrol_paused = True

        try:
            self.toio.stop()
        except Exception as e:
            log.exception("[TOIO] stop 送信エラー: %s", e)

        self.set_status("外周巡回を停止しました")


    def on_patrol_resume(self):
        global patrol_active, patrol_paused, patrol_goals, patrol_index, unsafe_stop_triggered, PATROL_MAX_SPEED, State
        global lost_recovery_attempted
        lost_recovery_attempted = False
        if not patrol_paused:
            self.set_status("中断された巡回はありません")
            return

        if not patrol_goals:
            self.set_status("巡回済みのため再開できません")
            return

        # 巡回速度を再取得（変更されているかもしれない）
        try:
            speed = int(float(self.patrol_speed_var.get()))
        except Exception:
            speed = 20
            self.patrol_speed_var.set(str(speed))
        PATROL_MAX_SPEED = speed

        unsafe_stop_triggered = False
        patrol_paused = False
        patrol_active = True
        State = 0   # ★ GUIからの再開時はミッション通知を再度有効にする
        # ★ 現在の waypoint を target_move で再指令
        goal = patrol_goals[patrol_index]
        self.toio.target_move(
            x=goal["x"],
            y=goal["y"],
            angle=goal["angle"],
            move_type=1,
            max_speed=PATROL_MAX_SPEED,
            speed_type=0,
            timeout=120,
        )

        self.set_status("外周巡回を再開しました")

    def _update_battery_labels(self) -> None:
        global latest_toio_bat, latest_m5_bat

        def format_and_apply(label, var, prefix, value):
            if value is None:
                var.set(f"{prefix}: NA")
                label.config(fg="gray")
            else:
                var.set(f"{prefix}: {value}%")
                # 50% を切ったら赤く
                label.config(fg="red" if value < 50 else "black")

        format_and_apply(self.lbl_toio_bat, self.toio_bat_var, "toio", latest_toio_bat)
        format_and_apply(self.lbl_esp_bat,  self.esp_bat_var,  "ESP",  latest_m5_bat)

        # 調整タブにもラベルを置いた場合は、ここで同じように label.config してあげる

        # 1秒ごとに更新
        self.root.after(1000, self._update_battery_labels)


    # --------------------------------------------------------
    # GUI 構築
    # --------------------------------------------------------
    def _build_gui(self) -> None:
        # ルートウィンドウのレイアウト
        self.root.rowconfigure(0, weight=1)
        self.root.columnconfigure(0, weight=1)

        # Notebook（タブ）
        notebook = ttk.Notebook(self.root)
        notebook.grid(row=0, column=0, sticky="nsew")

        tab_demo = tk.Frame(notebook)
        tab_tune = tk.Frame(notebook)

        # タブ名は短く「デモ」「調整」
        notebook.add(tab_demo, text="[Demoモード]")
        notebook.add(tab_tune, text="[調整モード]")

        # --------------- タブ1: デモ ---------------
        tab_demo.columnconfigure(0, weight=1)   # 左余白
        tab_demo.columnconfigure(1, weight=0)   # ボタン列
        tab_demo.columnconfigure(2, weight=1)   # 説明列
        row = 0
        # Bluetooth 接続案内 + URL ハイパーリンク
        lbl1 = tk.Label(tab_demo, text="bluetoothにてデバイスに接続する際は(")
        lbl1.grid(row=row, column=0, sticky="w")

        link = tk.Label(tab_demo, text="http://localhost:8000", fg="blue", cursor="hand2")
        link.grid(row=row, column=1, sticky="w")
        link.bind("<Button-1>", lambda e: webbrowser.open("http://localhost:8000"))

        lbl2 = tk.Label(tab_demo, text=") を開いて管理")
        lbl2.grid(row=row, column=2, sticky="w")
        row += 1  # Bluetooth の行の次の行

        bat_font = ("TkDefaultFont", 14, "bold")  # ★ 普通より少し大きめ

        self.lbl_toio_bat = tk.Label(tab_demo, textvariable=self.toio_bat_var, font=bat_font, fg="gray")
        self.lbl_toio_bat.grid(row=row, column=0, columnspan=1, sticky="w", pady=(5, 0))

        self.lbl_esp_bat = tk.Label(tab_demo, textvariable=self.esp_bat_var, font=bat_font, fg="gray")
        self.lbl_esp_bat.grid(row=row, column=1, columnspan=2, sticky="w", pady=(5, 0))
        row += 1




        # 外周巡回デモモード
        tk.Label(tab_demo, text="[外周巡回デモモード]").grid(
            row=row, column=0, columnspan=3, sticky="w", pady=(10, 0)
        )
        row += 1

        demo_btn_frame = tk.Frame(tab_demo)
        demo_btn_frame.grid(row=row, column=1, sticky="nw")
        demo_note_frame = tk.Frame(tab_demo)
        demo_note_frame.grid(row=row, column=2, columnspan=2, sticky="nw", padx=(10, 0))
        row += 1

        # ボタンは縦に
        tk.Button(demo_btn_frame, text="初期姿勢から開始", command=self.on_patrol_start, ).pack(anchor="w", pady=2)
        tk.Button(demo_btn_frame, text="一時停止", command=self.on_patrol_stop, ).pack(anchor="w", pady=2)
        tk.Button(demo_btn_frame, text="停止位置から再開", command=self.on_patrol_resume, ).pack(anchor="w", pady=2)

        # 右側に注意書き
        tk.Label(
            demo_note_frame,
            text="開始: 開始位置重要！初期姿勢(正面側に時計回り)で設置してから押すこと",
            justify="left",
            wraplength=260,
        ).pack(anchor="w")

        tk.Label(
            demo_note_frame,
            text="再開: 一時停止した位置から再開する際に使用。"
                 "動かしたら\"開始\"の位置で開始ボタンを押すこと",
            justify="left",
            wraplength=260,
        ).pack(anchor="w", pady=(4, 0))

        # --------------- タブ2: 調整 ---------------
        tab_tune.columnconfigure(0, weight=1)
        tab_tune.columnconfigure(1, weight=0)
        tab_tune.columnconfigure(2, weight=1)
        row = 0

        # toioマットキャリブレーション
        tk.Label(tab_tune, text="[toioマットキャリブレーション]").grid(
            row=row, column=0, columnspan=3, sticky="w", pady=(0, 5)
        )
        row += 1

        tk.Label(tab_tune, text="toioマットペア選択").grid(
            row=row, column=0, columnspan=3, sticky="w"
        )
        row += 1

        pair_frame = tk.Frame(tab_tune)
        pair_frame.grid(row=row, column=0, columnspan=3, sticky="w")
        row += 1

        for label in ("01-02", "03-04", "05-06", "07-08", "09-10", "11-12"):
            rb = tk.Radiobutton(
                pair_frame,
                text=label,
                value=label,
                variable=self.mat_pair_var,
                command=self.on_mat_setting_changed,
            )
            rb.pack(side="left", padx=(0, 5))

        tk.Label(tab_tune, text="余白 (mm)").grid(row=row, column=0, sticky="e", pady=(5, 0))
        tk.Entry(tab_tune, textvariable=self.margin_mm_var, width=6).grid(
            row=row, column=1, sticky="w", pady=(5, 0)
        )
        row += 1

        # 外周パス設定
        tk.Label(tab_tune, text="[外周パス設定]").grid(
            row=row, column=0, columnspan=3, sticky="w", pady=(10, 0)
        )
        row += 1

        tk.Label(tab_tune, text="外周オフセット gap (mm)").grid(row=row, column=0, sticky="e")
        tk.Entry(tab_tune, textvariable=self.offset_gap_mm_var, width=6).grid(
            row=row, column=1, sticky="w"
        )
        row += 1

        tk.Label(tab_tune, text="カーブ係数 t/gap").grid(row=row, column=0, sticky="e")
        tk.Entry(tab_tune, textvariable=self.curve_gain_var, width=6).grid(
            row=row, column=1, sticky="w"
        )
        row += 1

        tk.Label(tab_tune, text="巡回 max_speed").grid(row=row, column=0, sticky="e")
        tk.Entry(tab_tune, textvariable=self.patrol_speed_var, width=6).grid(
            row=row, column=1, sticky="w"
        )
        row += 1

        # 安全領域の簡易表示
        self.safe_info_var = tk.StringVar(value="")
        tk.Label(tab_tune, textvariable=self.safe_info_var).grid(
            row=row, column=0, columnspan=3, sticky="w", pady=(5, 0)
        )
        row += 1

        # デバッグ用
        tk.Label(tab_tune, text="[デバッグ用]").grid(
            row=row, column=0, columnspan=3, sticky="w", pady=(10, 0)
        )
        row += 1

        spin_btn = tk.Button(tab_tune, text="Single spin", command=self.on_single_spin)
        spin_btn.grid(row=row, column=0, pady=5, sticky="w")
        row += 1

        tk.Label(tab_tune, text="目的地 X:").grid(row=row, column=0, sticky="e")
        tk.Entry(tab_tune, textvariable=self.toio_x_var, width=8).grid(
            row=row, column=1, sticky="w"
        )
        row += 1

        tk.Label(tab_tune, text="目的地 Y:").grid(row=row, column=0, sticky="e")
        tk.Entry(tab_tune, textvariable=self.toio_y_var, width=8).grid(
            row=row, column=1, sticky="w"
        )
        row += 1

        tk.Label(tab_tune, text="目的地 Angle:").grid(row=row, column=0, sticky="e")
        tk.Entry(tab_tune, textvariable=self.toio_angle_var, width=8).grid(
            row=row, column=1, sticky="w"
        )
        row += 1

        goto_btn = tk.Button(tab_tune, text="目的地まで移動", command=self.on_toio_goto)
        goto_btn.grid(row=row, column=0, columnspan=2, pady=5, sticky="w")
        row += 1

        # 外周巡回デモモード（調整タブ側にも配置）
        tk.Label(tab_tune, text="[外周巡回デモモード]").grid(
            row=row, column=0, columnspan=3, sticky="w", pady=(10, 0)
        )
        row += 1

        demo2_btn_frame = tk.Frame(tab_tune)
        demo2_btn_frame.grid(row=row, column=0, sticky="nw")
        demo2_note_frame = tk.Frame(tab_tune)
        demo2_note_frame.grid(row=row, column=1, columnspan=2, sticky="nw", padx=(10, 0))
        demo2_btn_frame.grid(row=row, column=1, sticky="n")
        demo2_note_frame.grid(row=row, column=2, sticky="nw")
        row += 1

        tk.Button(demo2_btn_frame, text="初期姿勢から開始", command=self.on_patrol_start, ).pack(anchor="w", pady=2)
        tk.Button(demo2_btn_frame, text="一時停止", command=self.on_patrol_stop, ).pack(anchor="w", pady=2)
        tk.Button(demo2_btn_frame, text="停止位置から再開", command=self.on_patrol_resume, ).pack(anchor="w", pady=2)


        tk.Label(
            demo2_note_frame,
            text="開始: 開始位置重要！初期姿勢(正面側に時計回り)で設置してから押すこと",
            justify="left",
            wraplength=260,
        ).pack(anchor="w")

        tk.Label(
            demo2_note_frame,
            text="再開: 一時停止した位置から再開する際に使用。"
                 "動かしたら\"開始\"の位置で開始ボタンを押すこと",
            justify="left",
            wraplength=260,
        ).pack(anchor="w", pady=(4, 0))

        # ステータス（ログ） - ウィンドウ最下部に共通配置
        status_label = tk.Label(self.root, textvariable=self.status_var, anchor="w")
        status_label.grid(row=1, column=0, sticky="we", pady=(8, 0))


    # --------------------------------------------------------
    # ステータス更新（どのスレッドから呼んでもOK）
    # --------------------------------------------------------
    def set_status(self, text: str) -> None:
        def _update():
            self.status_var.set(text)

        self.root.after(0, _update)


    def on_reset_safe_stop(self) -> None:
        """
        安全停止フラグを手動で解除する。
        危険領域内にいると再びすぐ停止するので、位置を確認したうえで使用すること。
        """
        global unsafe_stop_triggered
        unsafe_stop_triggered = False
        self.set_status("安全停止フラグを解除しました（位置に注意してください）")

    # --------------------------------------------------------
    # Remolink 接続 & 初期カメラ起動 + テレメトリループ起動
    # --------------------------------------------------------
    def start_remolink_in_background(self) -> None:
        def worker():
            log.info("[REMOLINK] connecting...")
            try:
                self.agent.connect()
                self._connected = True
                log.info("[REMOLINK] connected.")
                self.set_status("Remolink 接続済み")
            except Exception:
                log.exception("[REMOLINK] 接続に失敗しました")
                self.set_status("Remolink 接続エラー")
                return

            # メッセージコールバック登録
            self.agent.on_message(self.on_recv_message)

            # 初期カメラ構成: 有線(4) + 選択ワイヤレス(1〜3)
            try:
                #self._rebuild_cameras(active_wireless=self.wireless_var.get())
                self._start_all_cameras_simple()
            except Exception:
                log.exception("[CAM] 初期カメラ起動に失敗しました")

            # forever ループ
            def forever_loop():
                log.info("[REMOLINK] forever loop start.")
                try:
                    self.agent.forever()
                except Exception:
                    log.exception("[REMOLINK] forever loop で例外")
                finally:
                    log.info("[REMOLINK] forever loop end.")

            threading.Thread(target=forever_loop, daemon=True).start()

            # まとめ送信ループを開始
            threading.Thread(target=telemetry_loop, daemon=True).start()

        threading.Thread(target=worker, daemon=True).start()

    def _rebuild_cameras(self, active_wireless: int) -> None:
        """
        有線カメラ1本 + 無線カメラ1本の合計2系統だけを送信する。
        active_wireless の値は現在は無視し、常に CAMERA_CONFIG_TABLE[1] と [2] を使う。
        （将来、無線カメラの切り替えロジックを入れる場合に拡張余地を残す）
        """
        if not self._connected:
            log.warning("[CAM] Remolink 未接続のためカメラを起動しません")
            return

        log.info("[CAM] カメラ構成再構築 (2系統: wired=1, wireless=2)")

        with self.camera_lock:
            # 既存カメラ停止
            if self.cam_mgr is not None:
                try:
                    self.cam_mgr.stop_all()
                except Exception:
                    log.exception("[CAM] stop_all 中に例外")
                self.cam_mgr = None

            configs: List[CameraConfig] = []

            # 有線カメラ1系統
            wired_cfg = CAMERA_CONFIG_TABLE[1]
            configs.append(
                CameraConfig(
                    name=wired_cfg["name"],
                    device_index=wired_cfg["device_index"],
                    stream_id=wired_cfg["stream_id"],
                    resolution=wired_cfg["resolution"],
                    fps=wired_cfg["fps"],
                )
            )

            # 無線カメラ1系統
            wireless_cfg = CAMERA_CONFIG_TABLE[2]
            configs.append(
                CameraConfig(
                    name=wireless_cfg["name"],
                    device_index=wireless_cfg["device_index"],
                    stream_id=wireless_cfg["stream_id"],
                    resolution=wireless_cfg["resolution"],
                    fps=wireless_cfg["fps"],
                )
            )

            self.cam_mgr = CameraManager(
                agent=self.agent,
                configs=configs,
                overlay_renderer=self.overlay_renderer,
            )
            self.cam_mgr.start_all()

    def on_mat_setting_changed(self) -> None:
        """
        マットペアまたは余白(mm)が変更されたときに呼び出し。
        グローバルな安全領域を更新する。
        """
        pair_label = self.mat_pair_var.get()
        try:
            margin_mm = float(self.margin_mm_var.get())
        except ValueError:
            margin_mm = MARGIN_MM_DEFAULT
            self.margin_mm_var.set(str(margin_mm))

        set_active_safe_area(pair_label, margin_mm)

        if safe_area is None:
            self.safe_info_var.set("安全領域: 計算できませんでした")
        else:
            self.safe_info_var.set(
                "安全領域 x={:.0f}..{:.0f}, y={:.0f}..{:.0f} (margin={:.1f}pitch)".format(
                    safe_area["x_min"],
                    safe_area["x_max"],
                    safe_area["y_min"],
                    safe_area["y_max"],
                    safe_area["margin_pitch"],
                )
            )


    # --------------------------------------------------------
    # Remolink メッセージ受信
    # --------------------------------------------------------
    def on_recv_message(self, message: dict, complete) -> None:
        global unsafe_stop_triggered

        try:
            action_name = message.get("actionName")
        except Exception:
            action_name = None

        if action_name == "AMRMoveA":
            if unsafe_stop_triggered:
                log.warning("[SAFE] 安全停止中のため AMRMoveA を無視します")
                return
            print("AMRMoveA")
            route_goals = [
                {"x": 222, "y": 171, "angle": 90},
            ]
            try:
                self.toio.multi_goto(
                    goals=route_goals,
                    max_speed=15,
                    move_type=2,
                    speed_type=3,
                    timeout=30,
                )
            except Exception as e:
                log.exception("[TOIO] AMRMoveA multi_goto 送信エラー: %s", e)

        if action_name == "Restart_cruise":
            self.on_patrol_resume()

        if action_name == "Stop_cruise":
            self.on_patrol_stop()

        # 必要なら complete() 側で応答を書く

    # --------------------------------------------------------
    # GUI イベントハンドラ
    # --------------------------------------------------------
    def on_single_spin(self) -> None:
        try:
            self.toio.spin(speed=40, duration_ms=800)
            self.set_status("Single spin 実行中")
        except Exception as e:
            log.exception("[TOIO] spin 送信エラー: %s", e)
            self.set_status("Single spin 送信エラー")

    def on_toio_goto(self) -> None:
        global unsafe_stop_triggered
        if unsafe_stop_triggered:
            self.set_status("安全停止中のため移動できません（マットから落下の危険あり）")
            return
        try:
            x = int(self.toio_x_var.get())
            y = int(self.toio_y_var.get())
            angle = int(self.toio_angle_var.get())
        except ValueError:
            self.set_status("x, y, angle には整数を入力してください")
            return

        try:
            self.toio.target_move(x=x, y=y, angle=angle)
            self.set_status(f"toio 移動コマンド送信 (x={x}, y={y}, angle={angle})")
        except Exception as e:
            log.exception("[TOIO] target_move 送信エラー: %s", e)
            self.set_status("toio 移動コマンド送信エラー")

    def on_wireless_camera_changed(self) -> None:
        """
        ラジオボタンで「優先表示したいワイヤレスカメラ(1〜3)」が変わったとき:
          - Python 側のカメラストリーム構成は変更しない（常に1〜4を送信）
          - Remolink へ ChangeCamera メッセージだけ送る
        """
        cam_num = int(self.wireless_var.get())
        self.set_status(f"ワイヤレスカメラ {cam_num} を優先表示に変更中.")

        def worker():
            # ※シンプルモードなので CameraManager の再構築は行わない
            try:
                payload = {"camera": cam_num}
                result = self.agent.send_message("ChangeCamera", payload)
                log.info("[REMOLINK] ChangeCamera payload=%s result=%s", payload, result)
                self.set_status(f"ワイヤレスカメラ {cam_num} を優先表示にしました")
            except Exception:
                log.exception("[REMOLINK] ChangeCamera メッセージ送信失敗")
                self.set_status("ChangeCamera メッセージ送信エラー")

        threading.Thread(target=worker, daemon=True).start()

    def _start_all_cameras_simple(self) -> None:
        """
        シンプル版:
          CAMERA_CONFIG_TABLE に定義されたカメラ(1〜4)を
          すべて送信対象として起動する。
        カメラが実際には存在しない device_index については、
        FrameCapturer 生成時の例外によりスキップされる。
        """
        if not self._connected:
            log.warning("[CAM] Remolink 未接続のためカメラを起動しません")
            return

        log.info("[CAM] シンプルモード: 全カメラを起動します (count=%d)", len(CAMERA_CONFIG_TABLE))

        with self.camera_lock:
            # 既存カメラ停止
            if self.cam_mgr is not None:
                try:
                    self.cam_mgr.stop_all()
                except Exception:
                    log.exception("[CAM] stop_all 中に例外")
                self.cam_mgr = None

            configs: List[CameraConfig] = []

            # CAMERA_CONFIG_TABLE に登録されているものを ID 昇順で全部使う
            for cam_id in sorted(CAMERA_CONFIG_TABLE.keys()):
                cfg = CAMERA_CONFIG_TABLE[cam_id]
                configs.append(
                    CameraConfig(
                        name=cfg["name"],
                        device_index=cfg["device_index"],
                        stream_id=cfg["stream_id"],
                        resolution=cfg["resolution"],
                        fps=cfg["fps"],
                    )
                )

            self.cam_mgr = CameraManager(
                agent=self.agent,
                configs=configs,
                overlay_renderer=self.overlay_renderer,
            )
            self.cam_mgr.start_all()

    # --------------------------------------------------------
    # 終了処理
    # --------------------------------------------------------
    def shutdown(self) -> None:
        global telemetry_stop_event

        log.info("[APP] シャットダウン開始")
        try:
            if telemetry_stop_event is not None:
                telemetry_stop_event.set()
        except Exception:
            log.exception("[APP] telemetry_stop_event.set 中に例外")

        try:
            if self.cam_mgr is not None:
                self.cam_mgr.stop_all()
        except Exception:
            log.exception("[APP] cam_mgr.stop_all 中に例外")

        try:
            self.agent.destroy()
        except Exception:
            log.exception("[APP] agent.destroy 中に例外")

        try:
            self.toio.close()
        except Exception:
            log.exception("[APP] toio.close 中に例例")

        log.info("[APP] シャットダウン完了")

    def on_close(self) -> None:
        self.set_status("シャットダウン中...")
        try:
            self.shutdown()
        finally:
            self.root.destroy()

    # --------------------------------------------------------
    # 実行
    # --------------------------------------------------------
    def run(self) -> None:
        self.set_status("Remolink 接続中...")
        self.start_remolink_in_background()
        self.root.mainloop()


# ------------------------------------------------------------
# main
# ------------------------------------------------------------
def main():
    app = MainApp()
    app.run()


if __name__ == "__main__":
    main()
