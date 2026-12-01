# -*- coding: utf-8 -*-
"""
Yauyih SC-HG1-485 模擬器（Modbus RTU）

用途：沒有實體硬體時，搭配 com0com 虛擬序列埠，與網頁工具做交叉驗證。
      網頁工具與本模擬器各自依照手冊實作，沒有共用程式碼，所以兩邊對得上才代表雙方都照手冊做。

依據文件：
  WUMC-SCHG1485-4  SC-HG1-485 用户手册（通訊規格、位址表、回應時間）
  WUMC-HGS-7       HG-S 系列用户手册（出廠值、外部輸入輸出、顯示位數）
  WUME-HGT-9       HG-T series User's Manual（出廠值、顯示位數）

需求：Python 3.9 以上、pyserial（py -m pip install pyserial）、tkinter（Windows 版 Python 內建）
執行：
  圖形介面    py hg_sim.py
  無介面      py hg_sim.py --headless --port COM11 --baud 19200 --parity E --station 1 --models SSSSSTTTTTTTTTT

com0com 用法：建立一對虛擬埠（例如 COM10 與 COM11），模擬器開 COM11，網頁工具開 COM10。

程式結構：
  第一部分  手冊資料表（位址、屬性、出廠值）
  第二部分  模擬模型（控制器、通訊單元）
  第三部分  Modbus RTU 伺服端（封包切割、功能碼處理、例外回應）
  第四部分  序列埠執行緒
  第五部分  圖形介面（tkinter）
  第六部分  命令列進入點

刻意不做的部分：Modbus ASCII、MEWTOCOL-COM（網頁工具只使用 RTU）。
受光波形的 4 個受光量在 32 位元項目內的排列：預設第 0 點在最低位元組（依手冊表格推論，待實機確認）。
"""

import argparse
import math
import random
import struct
import sys
import threading
import time
import queue

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

APP_TITLE = "Yauyih SC-HG1-485 Simulator"
APP_VERSION = "2026/12/01"

# =============================================================================
# 第一部分：手冊資料表
# 位址一律寫成手冊上的 4xxxxx 編號，程式內再換算成指令用的 0 起算位址（減 400001）。
# =============================================================================

def reg(number):
    """手冊的保持暫存器編號（4xxxxx）換算成指令位址。"""
    return number - 400001

# 通訊單元本身的區域（SC-HG1-485 手冊 7-1 到 7-5）
UNIT_GT_FIRST, UNIT_GT_LAST = reg(400001), reg(400003)            # GT 用通訊區域 0000h 到 0002h
MEAS_FIRST, MEAS_LAST = reg(400101), reg(400130)                  # 測量值 0064h 到 0081h
OUT_FIRST, OUT_LAST = reg(400131), reg(400133)                    # 外部輸出 0082h 到 0084h
IN_FIRST, IN_LAST = reg(400134), reg(400136)                      # 外部輸入 0085h 到 0087h
STATUS_REG = reg(400137)                                          # 狀態暫存器 0088h
TARGET_REG = reg(401001)                                          # 存取對象控制器 03E8h

COIL_GT_FIRST, COIL_GT_LAST = 0x0000, 0x002F                      # 000001 到 000048
COIL_OUT_FIRST, COIL_OUT_LAST = 0x00A0, 0x00CF                    # 000161 到 000208
COIL_IN_FIRST, COIL_IN_LAST = 0x00D0, 0x00FF                      # 000209 到 000256

MODEL_CODE = 0x7023        # 手冊 5-4-10：SC-HG1-485 的機型代碼寫作 7023（以十六進位傳送，待實機確認）

# 設定值項目：(手冊編號, 名稱, 屬性)。每個項目都是 32 位元，佔兩個暫存器，低字組在前。
# 屬性：R 唯讀、W 唯寫（命令）、RW 可讀寫。
COMMON_ITEMS = [
    (401003, "STATUS", "R"), (401011, "CTRL_RESET", "W"), (401013, "INIT", "W"),
    (401033, "JUDGE_V", "R"), (401035, "NORM_V", "R"), (401037, "CALC", "R"), (401039, "HEAD_V", "R"),
    (401041, "LO_SET", "RW"), (401043, "HI_SET", "RW"), (401049, "HYSTER", "RW"),
    (401053, "OUTPUT", "RW"), (401057, "OUT_STATE", "R"), (401059, "IN_STATE", "R"),
    (401061, "LOAD", "W"), (401063, "SAVE", "W"), (401065, "LOCK", "RW"), (401067, "ECO", "RW"),
    (401069, "PP_MAX", "R"), (401071, "PP_MIN", "R"),
    (401129, "PRESET", "RW"), (401131, "PR_VAL", "RW"), (401133, "PR_OBJ", "RW"), (401135, "PR_SAVE", "RW"),
    (401137, "LABEL1", "RW"), (401139, "LABEL2", "RW"),
    (401141, "SPEED", "RW"), (401143, "DIRECT", "RW"), (401145, "DELAY", "RW"), (401147, "TEACH", "RW"),
    (401149, "ALL_IN", "RW"), (401151, "EXT_IN", "RW"), (401153, "EXT_OUT", "RW"),
    (401155, "ANALOG", "RW"), (401157, "ANA_HI", "RW"), (401159, "ANA_LO", "RW"), (401161, "DIGIT", "RW"),
    (401163, "CAL_SEL", "RW"), (401165, "CL_SET1", "W"), (401167, "AJ_VAL2", "RW"), (401169, "CL_SET2", "W"),
    (401171, "TOL", "RW"), (401173, "SET1", "W"), (401175, "SET2", "W"), (401177, "SET3", "W"),
    (401321, "ABNORMAL", "R"), (401325, "NOTICE", "R"),
]

HGS_ONLY_ITEMS = [
    (401513, "LEVER", "RW"), (401515, "PRS_CHK", "RW"), (401517, "PRS_SET", "RW"), (401519, "CAT_CHK", "RW"),
    (401521, "HOLD", "RW"), (401523, "SLF_LV", "RW"), (401525, "DLY_WD", "RW"), (401527, "DLY_TIM", "RW"),
    (401529, "APPLI", "RW"), (401531, "CPY_SEL", "RW"), (401533, "CPY_EXE", "W"), (401535, "CPY_LOCK", "RW"),
    (401537, "BNK_DAT", "RW"), (401539, "DISP", "RW"), (401541, "SUM_REC", "R"), (401543, "MAX_VAL", "R"),
    (401545, "MAX_REC", "R"), (401547, "OVR_NUM", "R"), (401549, "CON_CHK", "RW"),
]

HGT_ONLY_ITEMS = [
    (401179, "SAMPLI", "RW"), (401181, "AO_SEL", "RW"), (401183, "OUT_DLY", "RW"), (401185, "OD_TIME", "RW"),
    (401187, "AJ_VAL1", "RW"), (401323, "ATTENTION", "R"),
    (402537, "OP_MODE", "RW"), (402541, "EDGE1", "RW"), (402543, "EDGE2", "RW"), (402545, "SEN_ADJ", "RW"),
    (402547, "JDG_LVL", "RW"), (402549, "JDG_FIL", "RW"), (402551, "BW_SAVE", "RW"), (402553, "INTF_PR", "RW"),
    (402555, "ALM_CND", "RW"), (402561, "STA_CHK", "RW"), (402563, "STA_THR", "RW"), (402565, "HOLD", "RW"),
    (402573, "TB_THRS", "RW"), (402575, "TB_CNT", "RW"), (402581, "APPLI", "RW"), (402583, "CPY_SEL", "RW"),
    (402587, "CPY_EXE", "W"), (402589, "CPY_LOCK", "RW"), (402591, "BNK_DAT", "RW"), (402593, "DISP", "RW"),
    (402595, "RUN_TIM", "R"), (402597, "HD_TIME", "R"), (402607, "CON_CHK", "RW"), (402609, "KEYLOC", "RW"),
    (402611, "DIR_CHK", "RW"), (402613, "INS_DIR", "R"),
    (402729, "AXIS_START", "W"), (402731, "AXIS_STATE", "R"), (402733, "BW_REG", "W"),
    (402735, "BW_STATE", "R"), (402737, "AXIS_END", "W"),
    # 受光波形讀取（手冊 7-7）與邊緣資料讀取、測量值翻轉
    (402761, "WAVE_SET", "RW"),
] + [(402763 + 2 * k, "WAVE_%02d" % k, "R") for k in range(64)] + [
    (402891, "WAVE_INFO", "R"), (402893, "WAVE_HEAD", "R"), (402895, "WAVE_EDGE", "R"),
    (402913, "EDGE_SET", "RW"), (402915, "EDGE_INFO", "R"), (402917, "EDGE_HEAD", "R"), (402919, "EDGE_POS", "R"),
    (403015, "REVERS", "RW"),
]

# 可設定範圍（只列列舉型與有明確範圍的項目；其餘數值項目使用 -1999999 到 1999999）
RANGES_COMMON = {
    "OUTPUT": (0, 1), "LOCK": (0, 1), "ECO": (0, 1), "PRESET": (0, 1), "PR_OBJ": (0, 1), "PR_SAVE": (0, 1),
    "DIRECT": (0, 1), "DELAY": (1, 1000), "TEACH": (0, 2), "ALL_IN": (0, 1), "ANALOG": (0, 1),
    "HYSTER": (0, 1999999), "LOAD": (1, 3), "SAVE": (1, 3),
}
RANGES_HGS = {"SPEED": (0, 5), "EXT_IN": (0, 3), "EXT_OUT": (0, 3), "DIGIT": (0, 3), "CAL_SEL": (0, 1),
              "LEVER": (1, 1000), "BNK_DAT": (0, 2), "DISP": (0, 5), "APPLI": (0, 8)}
RANGES_HGT = {"SPEED": (0, 10), "EXT_IN": (0, 4), "EXT_OUT": (0, 4), "DIGIT": (1, 3), "CAL_SEL": (0, 2),
              "SAMPLI": (0, 1), "AO_SEL": (0, 1), "OUT_DLY": (0, 3), "OD_TIME": (1, 9999),
              "JDG_LVL": (10, 90), "JDG_FIL": (3, 50), "STA_CHK": (0, 3), "STA_THR": (50, 95),
              "TB_THRS": (1000, 200000), "TB_CNT": (5, 23), "BNK_DAT": (0, 2), "DISP": (0, 6), "REVERS": (0, 1)}

# 出廠值（原始整數，單位為控制器最小解析度）。
# 有手冊依據的：HG-S 見 WUMC-HGS-7 5-1-3，HG-T 見 WUME-HGT-9 6.2；
# 手冊沒寫的項目給 0 或合理值，只為了讓模擬能動，不代表實機。
DEFAULTS_HGS = {
    "LO_SET": 10000, "HI_SET": 50000, "HYSTER": 30, "TOL": 1000, "PR_VAL": 0, "SPEED": 3, "DIGIT": 0,
    "DELAY": 1000, "LEVER": 10, "EXT_IN": 0, "EXT_OUT": 0, "ANA_HI": 100000, "ANA_LO": 0,
    "PRS_CHK": 1, "PRS_SET": 100000, "HOLD": 0x0100, "SLF_LV": 5000, "DLY_WD": 100, "DLY_TIM": 1000,
    "BNK_DAT": 1, "LABEL1": 0x20202020, "LABEL2": 0x00002020,
}
DEFAULTS_HGT = {
    "LO_SET": 1000, "HI_SET": 5000, "HYSTER": 3, "TOL": 100, "PR_VAL": 0, "SPEED": 5, "DIGIT": 1,
    "DELAY": 1000, "EXT_IN": 0, "EXT_OUT": 0, "ANA_HI": 10000, "ANA_LO": 0, "OP_MODE": 0,
    "JDG_LVL": 25, "JDG_FIL": 9, "STA_THR": 80, "OD_TIME": 10, "HOLD": 0x0100, "TB_THRS": 1000, "TB_CNT": 5,
    "BNK_DAT": 1, "LABEL1": 0x20202020, "LABEL2": 0x00002020,
}

# 每個機型的測量值單位（mm）：HG-S 設定範圍 ±199.9999 mm 推得 0.0001 mm；HG-T 顯示解析度 1 µm 推得 0.001 mm。
UNIT_MM = {"HG-S": 0.0001, "HG-T": 0.001}

# 特殊測量值（SC-HG1-485 手冊 7-3）
SPECIAL_VALUES = {"": None, "+OVER": 9500000, "-OVER": -9500000, "ALARM": 9999999, "------": -9999999}

# HG-T 光軸狀態（手冊 7-8，bit15 到 bit13）
AXIS_STATES = {0: "調整開始後", 1: "已校準", 2: "受光器偏 TOP", 3: "受光器偏 BOTTOM",
               4: "光軸完全錯位", 5: "光量過多", 6: "光量過少", 7: "遮光物或髒污"}
WAVE_TYPES = (0x00, 0x10, 0x11)      # 基準波形、光軸調整中波形、測量波形

# 外部輸入的功能（依 EXT_IN 設定）
INPUT_FUNCTIONS = {
    0: ("PRESET", "RESET", "TRIGGER"),
    1: ("BANK_A", "BANK_B", "PRESET"),
    2: ("BANK_A", "BANK_B", "RESET"),
    3: ("BANK_A", "BANK_B", "TRIGGER"),
    4: ("PRESET", "TRIGGER", "LASER_OFF"),     # 僅 HG-T
}


def build_item_table(model):
    """回傳 {指令位址: (名稱, 屬性, 半字組 0 或 1)}，涵蓋該機型所有有記載的設定項目的兩個字組。"""
    items = COMMON_ITEMS + (HGS_ONLY_ITEMS if model == "HG-S" else HGT_ONLY_ITEMS)
    table = {}
    for number, name, attr in items:
        base = reg(number)
        table[base] = (name, attr, 0)
        table[base + 1] = (name, attr, 1)
    return table


ITEM_TABLES = {"HG-S": build_item_table("HG-S"), "HG-T": build_item_table("HG-T")}


def to_s32(value):
    value &= 0xFFFFFFFF
    return value - 0x100000000 if value & 0x80000000 else value


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc & 0xFFFF


class ModbusError(Exception):
    """要回例外碼的錯誤。code：1 功能碼、2 位址、3 資料值、4 裝置。"""
    def __init__(self, code, reason=""):
        Exception.__init__(self, reason)
        self.code = code
        self.reason = reason


class SilentDrop(Exception):
    """碰到手冊未記載的位址，且設定為「不回應」時使用。"""


# =============================================================================
# 第二部分：模擬模型
# =============================================================================

class Controller:
    """一台 HG-SC 或 HG-TC 控制器。"""

    def __init__(self, index, model):
        self.index = index
        self.lock = threading.RLock()
        self.set_model(model)

    def set_model(self, model):
        with self.lock:
            self.model = model
            self.settings = {}
            defaults = DEFAULTS_HGS if model == "HG-S" else DEFAULTS_HGT
            for _number, name, _attr in COMMON_ITEMS + (HGS_ONLY_ITEMS if model == "HG-S" else HGT_ONLY_ITEMS):
                self.settings[name] = defaults.get(name, 0)
            self.banks = {}
            # HG-T 受光波形與光軸調整的狀態
            self.wave_type = 0x00
            self.wave_snapshot = None          # 讀 402761 時保存的波形 {type, light, head, edge}
            self.wave_snapshot_now = None
            self.axis_mode = False
            self.axis_state = 1                # 預設為「已校準」
            self.bw_state = 0                  # 0 已登錄、1 登錄失敗、2 登錄中
            self.bw_done_at = 0.0
            self.edge_set_done = False
            self.reference_light = [self._base_light(x) for x in range(256)]
            self.mode = "wave"                     # wave 正弦波、fixed 固定值
            self.fixed_raw = 0
            self.special = ""                      # 特殊狀態：+OVER、-OVER、ALARM、------
            self.preset_offset = 0
            self.temp_special = ""                 # 復位等暫時狀態
            self.temp_until = 0.0
            self.sc_inputs = [0, 0, 0]             # 由 SC-HG1-485 寫入的輸入狀態
            self.input_on_at = [0.0, 0.0, 0.0]
            self.out_state = [0, 0, 0]
            self.judge_zone = "GO"                 # 遲滯判斷用的上次區域
            self.period = 4.0 + self.index * 0.7
            self.phase = random.random() * 6.28

    # ---- 測量值 ----

    # ---- HG-T 受光波形 ----

    @staticmethod
    def _base_light(x):
        """沒有遮光時的受光量：中間略高、兩端略低。"""
        return int(200 + 30 * math.sin(math.pi * (x + 8) / 272.0))

    def _edge_cell(self, now):
        """測量值換算成遮光邊緣所在的單元（HG-T 測量寬度 10 mm 分成 256 格，單位 0.001 mm）。"""
        cell = int(round(self.head_raw(now) * 0.001 / 10.0 * 256))
        return max(0, min(256, cell))

    def _light(self, now, kind):
        noise = lambda: random.randint(-3, 3)
        if kind == 0x00:
            return list(self.reference_light)
        if kind == 0x10:
            factor = {0: 0.9, 1: 1.0, 2: None, 3: None, 4: 0.02, 5: 1.4, 6: 0.3, 7: 1.0}[self.axis_state]
            light = []
            for x in range(256):
                base = self._base_light(x)
                if self.axis_state == 2:
                    value = base * (0.4 + 0.6 * x / 255.0)
                elif self.axis_state == 3:
                    value = base * (1.0 - 0.6 * x / 255.0)
                elif self.axis_state == 7 and 110 <= x <= 140:
                    value = 15
                else:
                    value = base * factor
                light.append(max(0, min(255, int(value) + noise())))
            return light
        edge = self._edge_cell(now)
        light = []
        for x in range(256):
            if x < edge - 1:
                value = 8
            elif x <= edge + 1:
                value = 8 + (self._base_light(x) - 8) * (x - edge + 2) / 4.0
            else:
                value = self._base_light(x)
            light.append(max(0, min(255, int(value) + noise())))
        return light

    def _snapshot(self, now):
        """讀取波形讀取設定時，把當下的波形存起來（手冊 7-7-2 步驟 2）。"""
        if self.wave_snapshot_now == now:
            return
        self.wave_snapshot_now = now
        if self.wave_type == 0x10 and not self.axis_mode:
            self.wave_snapshot = None          # 不在光軸調整模式，沒有光軸調整中波形
            return
        edge = self._edge_cell(now)
        self.wave_snapshot = {"type": self.wave_type, "light": self._light(now, self.wave_type),
                              "head": self.head_raw(now), "edge": edge}

    def _finish_registration(self, now):
        if self.bw_state == 2 and now >= self.bw_done_at:
            self.reference_light = self._light(now, 0x10)
            self.bw_state = 0
            self.axis_mode = False           # 手冊 7-8：執行登錄後光軸調整模式自動恢復
            self.wave_snapshot = None

    def _wave_item(self, name, now):
        self._finish_registration(now)
        if name == "WAVE_SET":
            self._snapshot(now)
            return self.wave_type | (0x0200 if self.wave_snapshot else 0)
        snap = self.wave_snapshot
        if name.startswith("WAVE_") and name[5:].isdigit():
            if not snap:
                return 0
            k = int(name[5:]) * 4
            light = snap["light"]
            return light[k] | (light[k + 1] << 8) | (light[k + 2] << 16) | (light[k + 3] << 24)
        if name == "WAVE_INFO":
            if not snap:
                return 0
            if snap["type"] == 0x00:
                return (247 << 8) | 8                  # 測量結束點、測量開始點
            if snap["type"] == 0x10:
                return self.axis_state << 13
            return ((1 << 15) | (1 << 13)) if 0 < snap["edge"] < 256 else 0     # 上升邊緣、單側邊緣有效
        if name == "WAVE_HEAD":
            return snap["head"] if snap else 0
        if name == "WAVE_EDGE":
            return (min(snap["edge"], 255) << 8) if snap and 0 < snap["edge"] < 256 else 0
        if name == "AXIS_STATE":
            return self.axis_state << 13
        if name == "BW_STATE":
            return self.bw_state
        if name == "EDGE_SET":
            return 0x0200 if self.edge_set_done else 0
        edge = self._edge_cell(now)
        if name == "EDGE_INFO":
            return ((1 << 15) | (1 << 13)) if 0 < edge < 256 else 0
        if name == "EDGE_HEAD":
            return self.head_raw(now)
        if name == "EDGE_POS":
            return (min(edge, 255) << 8) if 0 < edge < 256 else 0
        return 0

    def head_raw(self, now):
        if self.mode == "fixed":
            return int(self.fixed_raw)
        low, high = self.settings["LO_SET"], self.settings["HI_SET"]
        center = (low + high) / 2.0
        amplitude = (high - low) * 0.75 if high > low else 1000
        noise = (random.random() - 0.5) * amplitude * 0.02
        return int(center + amplitude * math.sin(2 * math.pi * now / self.period + self.phase) + noise)

    def current_special(self, now):
        if self.temp_special and now < self.temp_until:
            return self.temp_special
        self.temp_special = ""
        return self.special

    def judge_raw(self, now):
        """回傳 (原始值, 是否為特殊狀態)。特殊狀態時原始值就是手冊規定的特殊數值。
        同一個 now（同一個請求）只計算一次，確保 32 位元值的高低字組來自同一筆資料，
        就像實機每 1 ms 更新一次並保留最新值。"""
        cache = getattr(self, "_judge_cache", None)
        if cache is not None and cache[0] == now:
            return cache[1]
        result = self._judge_raw(now)
        self._judge_cache = (now, result)
        return result

    def _judge_raw(self, now):
        special = self.current_special(now)
        if special:
            return SPECIAL_VALUES[special], True
        value = self.head_raw(now)
        if self.settings.get("DIRECT", 0) == 1 and self.model == "HG-S":
            value = -value
        value += self.preset_offset
        return max(-1999999, min(1999999, value)), False

    def update_outputs(self, now):
        value, is_special = self.judge_raw(now)
        high, low = self.settings["HI_SET"], self.settings["LO_SET"]
        hyst = self.settings["HYSTER"]
        if is_special:
            zone = "ALARM"
        else:
            # 遲滯：離開 HIGH 或 LOW 區域時要多跨過遲滯量才回到 GO
            zone = self.judge_zone
            if value > high:
                zone = "HIGH"
            elif value < low:
                zone = "LOW"
            elif zone == "HIGH" and value <= high - hyst:
                zone = "GO"
            elif zone == "LOW" and value >= low + hyst:
                zone = "GO"
            elif zone not in ("HIGH", "LOW"):
                zone = "GO"
        self.judge_zone = zone
        mode = self.settings.get("EXT_OUT", 0)
        if mode == 0:            # 3 值：OUT1 HIGH、OUT2 GO、OUT3 LOW
            bits = [zone == "HIGH", zone == "GO", zone == "LOW"]
        else:                    # 2 值（其他模式以 2 值近似）：OUT1 上下限外、OUT2 GO、OUT3 警告
            bits = [zone in ("HIGH", "LOW"), zone == "GO", zone == "ALARM"]
        if self.settings.get("OUTPUT", 0) == 1:       # N.C.
            bits = [not b for b in bits]
        if zone == "ALARM" and mode == 0:
            bits = [False, False, False]
        self.out_state = [1 if b else 0 for b in bits]

    # ---- 外部輸入（由通訊寫入） ----

    def set_sc_input(self, n, state, now, log):
        self._judge_cache = None
        old = self.sc_inputs[n]
        self.sc_inputs[n] = 1 if state else 0
        if old == self.sc_inputs[n]:
            return
        function = INPUT_FUNCTIONS.get(self.settings.get("EXT_IN", 0), INPUT_FUNCTIONS[0])[n]
        if state:
            self.input_on_at[n] = now
            if function == "RESET":
                self.temp_special, self.temp_until = "------", now + 0.5
                log("ID%d 復位輸入" % self.index)
            elif function == "TRIGGER":
                log("ID%d 觸發輸入" % self.index)
            elif function in ("BANK_A", "BANK_B"):
                log("ID%d %s 輸入 ON" % (self.index, function))
            elif function == "LASER_OFF":
                log("ID%d 投光停止 ON" % self.index)
        else:
            duration = now - self.input_on_at[n]
            if function == "PRESET":
                # HG-S 手冊 5-3-3：預設最小 20 ms，按住 1.5 s 以上為預設解除
                if duration >= 1.5:
                    self.preset_offset = 0
                    self.settings["PRESET"] = 0
                    log("ID%d 預設解除（ON %.2f s）" % (self.index, duration))
                elif duration >= 0.02:
                    value, is_special = self.judge_raw(now)
                    if not is_special:
                        self.preset_offset += self.settings["PR_VAL"] - value
                        self.settings["PRESET"] = 1
                    log("ID%d 預設（ON %.0f ms）" % (self.index, duration * 1000))
                else:
                    log("ID%d 預設輸入太短（%.1f ms），不動作" % (self.index, duration * 1000))
            elif function == "LASER_OFF":
                log("ID%d 投光停止 OFF" % self.index)

    # ---- 設定值存取 ----

    def ranges(self):
        merged = dict(RANGES_COMMON)
        merged.update(RANGES_HGS if self.model == "HG-S" else RANGES_HGT)
        return merged

    def read_item(self, name, now):
        if name.startswith("WAVE_") or name in ("AXIS_STATE", "BW_STATE", "EDGE_SET", "EDGE_INFO", "EDGE_HEAD", "EDGE_POS"):
            return self._wave_item(name, now)
        if name in ("JUDGE_V", "NORM_V", "CALC", "PP_MAX", "PP_MIN"):
            return self.judge_raw(now)[0]
        if name == "HEAD_V":
            special = self.current_special(now)
            return SPECIAL_VALUES[special] if special else self.head_raw(now)
        if name == "OUT_STATE":
            self.update_outputs(now)
            return sum(bit << i for i, bit in enumerate(self.out_state))
        if name == "IN_STATE":
            return sum(bit << i for i, bit in enumerate(self.sc_inputs))
        return self.settings.get(name, 0)

    def write_item(self, name, value, now, log):
        """寫入一個 32 位元項目，回傳模擬的處理時間（秒）。"""
        self._judge_cache = None
        value = to_s32(value)
        low, high = self.ranges().get(name, (-1999999, 1999999))
        if name in ("LABEL1", "LABEL2", "HOLD", "CPY_SEL"):
            low, high = -0x80000000, 0x7FFFFFFF
        if name == "WAVE_SET":
            # 手冊 7-7-2：bit8 到 bit15 必須寫 01h，bit0 到 bit7 為波形種類
            if (value & 0xFF00) != 0x0100 or (value & 0xFF) not in WAVE_TYPES or (value >> 16) != 0:
                raise ModbusError(3, "波形讀取設定值不正確：%08Xh" % (value & 0xFFFFFFFF))
            self.wave_type = value & 0xFF
            self.wave_snapshot = None
            return 0.002
        if name == "EDGE_SET":
            if value != 0x0100:
                raise ModbusError(3, "邊緣資料讀取設定值必須是 0100h：%08Xh" % (value & 0xFFFFFFFF))
            self.edge_set_done = True
            return 0.002
        if name in ("SET1", "SET2", "SET3", "CL_SET1", "CL_SET2", "CPY_EXE",
                    "AXIS_START", "BW_REG", "AXIS_END"):
            low, high = 0, 0                       # 手冊：請指定「0」
        if name == "INIT":
            if value == 0:
                raise ModbusError(3, "INIT 不可指定 0")
            low, high = -0x80000000, 0x7FFFFFFF
        if name == "CTRL_RESET":
            if self.index != 0:
                raise ModbusError(3, "控制器復位僅限主機")
            low, high = -0x80000000, 0x7FFFFFFF
        if not (low <= value <= high):
            raise ModbusError(3, "%s 超出範圍 %d 到 %d：%d" % (name, low, high, value))
        save_time = 0.006 if self.model == "HG-S" else 0.018
        if name == "INIT":
            keep = (self.mode, self.fixed_raw, self.special)
            self.set_model(self.model)
            self.mode, self.fixed_raw, self.special = keep
            log("ID%d 設定值初始化" % self.index)
            return 0.075 if self.model == "HG-S" else 0.105
        if name == "CTRL_RESET":
            self.temp_special, self.temp_until = "------", now + 0.5
            log("ID%d 控制器復位" % self.index)
            return save_time
        if name in ("LOAD", "SAVE"):
            return self._bank(name, value, log)
        if name == "SET1" and self.settings.get("TEACH", 0) == 0:
            judge, is_special = self.judge_raw(now)
            if not is_special:
                tol = self.settings["TOL"]
                self.settings["HI_SET"], self.settings["LO_SET"] = judge + tol, judge - tol
            log("ID%d 1 點教導：HI %d、LO %d" % (self.index, self.settings["HI_SET"], self.settings["LO_SET"]))
            return save_time
        if name == "AXIS_START":
            self.axis_mode = True
            self.bw_state = 0
            log("ID%d 光軸調整開始（光軸狀態：%s）" % (self.index, AXIS_STATES[self.axis_state]))
            return save_time
        if name == "AXIS_END":
            self.axis_mode = False
            log("ID%d 光軸調整結束" % self.index)
            return save_time
        if name == "BW_REG":
            if not self.axis_mode or self.axis_state != 1:
                self.bw_state = 1
                log("ID%d 基準波形登錄失敗（%s）" % (self.index, "不在光軸調整模式" if not self.axis_mode else AXIS_STATES[self.axis_state]))
            else:
                self.bw_state = 2
                self.bw_done_at = now + 0.5
                log("ID%d 基準波形登錄中%s" % (self.index, "" if self.settings.get("BW_SAVE", 0) else "（BW.SAVE 為 OFF，不寫入 EEPROM）"))
            return save_time
        if name in ("SET1", "SET2", "SET3", "CL_SET1", "CL_SET2", "CPY_EXE"):
            log("ID%d 執行命令 %s（模擬器只記錄）" % (self.index, name))
            return save_time
        self.settings[name] = value
        if name == "PRESET" and value == 0:
            self.preset_offset = 0
        return save_time

    def _bank(self, name, number, log):
        select = self.settings.get("BNK_DAT", 1)
        if select == 0:
            names = [n for n in self.settings if n not in ("PRESET",)]
            seconds = 0.050 if self.model == "HG-S" else 0.085
        elif select == 1:
            names = ["HI_SET", "LO_SET"]
            seconds = 0.020
        else:
            names = ["HI_SET", "LO_SET", "PR_VAL"]
            seconds = 0.020
        if name == "SAVE":
            self.banks[number] = dict((n, self.settings[n]) for n in names)
            log("ID%d 存儲體 %d 儲存（%d 項）" % (self.index, number, len(names)))
        else:
            saved = self.banks.get(number)
            if saved:
                self.settings.update(saved)
            log("ID%d 存儲體 %d 載入%s" % (self.index, number, "" if saved else "（尚未儲存，維持原值）"))
        return seconds


class Unit:
    """SC-HG1-485 通訊單元與所連接的控制器。"""

    def __init__(self, models, log):
        self.lock = threading.RLock()
        self.log = log
        self.controllers = [Controller(i, m) for i, m in enumerate(models)]
        self.target = 0
        self.gt_words = [0, 0, 0]
        self.gt_coils = [0] * 48
        self.count_encoding = "N"          # N：bit8 到 bit11 等於台數；N-1：等於台數減 1（手冊寫法有歧義）
        self.undocumented = "exception"    # 碰到手冊未記載位址：exception 回例外 02、silent 不回應

    @property
    def count(self):
        return len(self.controllers)

    def set_models(self, models):
        with self.lock:
            old = self.controllers
            self.controllers = []
            for i, model in enumerate(models):
                if i < len(old) and old[i].model == model:
                    self.controllers.append(old[i])
                else:
                    self.controllers.append(Controller(i, model))
            if self.target >= len(self.controllers):
                self.target = 0

    # ---- 錯誤處理 ----

    def _undocumented(self, address):
        if self.undocumented == "silent":
            raise SilentDrop()
        raise ModbusError(2, "手冊未記載的位址 %04Xh" % address)

    # ---- 字組讀取 ----

    def status_word(self):
        field = self.count if self.count_encoding == "N" else self.count - 1
        return ((field & 0xF) << 8) | 0x0011         # SIDE 與 RDY 為 1

    def check_read(self, address):
        """在執行任何動作前，先確認這個位址可以讀。"""
        if UNIT_GT_FIRST <= address <= UNIT_GT_LAST or MEAS_FIRST <= address <= STATUS_REG or address == TARGET_REG:
            return
        info = ITEM_TABLES[self.controllers[self.target].model].get(address)
        if info is None:
            self._undocumented(address)
        if info[1] == "W":
            raise ModbusError(2, "%04Xh 是唯寫的命令項目" % address)

    def read_word(self, address, now):
        if UNIT_GT_FIRST <= address <= UNIT_GT_LAST:
            return self.gt_words[address - UNIT_GT_FIRST]
        if MEAS_FIRST <= address <= MEAS_LAST:
            index = (address - MEAS_FIRST) // 2
            if index >= self.count:
                return 0
            value = self.controllers[index].judge_raw(now)[0] & 0xFFFFFFFF
            return value & 0xFFFF if (address - MEAS_FIRST) % 2 == 0 else (value >> 16) & 0xFFFF
        if OUT_FIRST <= address <= OUT_LAST:
            word = 0
            for slot in range(5):
                index = (address - OUT_FIRST) * 5 + slot
                if index < self.count:
                    c = self.controllers[index]
                    c.update_outputs(now)
                    for n in range(3):
                        if c.out_state[n]:
                            word |= 1 << (slot * 3 + n)
            return word
        if IN_FIRST <= address <= IN_LAST:
            word = 0
            for slot in range(5):
                index = (address - IN_FIRST) * 5 + slot
                if index < self.count:
                    for n in range(3):
                        if self.controllers[index].sc_inputs[n]:
                            word |= 1 << (slot * 3 + n)
            return word
        if address == STATUS_REG:
            return self.status_word()
        if address == TARGET_REG:
            return self.target
        c = self.controllers[self.target]
        name, _attr, half = ITEM_TABLES[c.model][address]
        value = c.read_item(name, now) & 0xFFFFFFFF
        return value & 0xFFFF if half == 0 else (value >> 16) & 0xFFFF

    # ---- 字組寫入 ----

    def check_write(self, address, value):
        if UNIT_GT_FIRST <= address <= UNIT_GT_LAST or IN_FIRST <= address <= IN_LAST:
            return
        if address == TARGET_REG:
            if value >= self.count:
                # 手冊 7-6：寫入未連接的單元或大於 15 的值時會回錯誤（例外碼待實機確認，這裡用 03）
                raise ModbusError(3, "存取對象 %d 不存在（連接台數 %d）" % (value, self.count))
            return
        if MEAS_FIRST <= address <= STATUS_REG:
            raise ModbusError(2, "%04Xh 是唯讀區域" % address)
        info = ITEM_TABLES[self.controllers[self.target].model].get(address)
        if info is None:
            self._undocumented(address)
        if info[1] == "R":
            raise ModbusError(2, "%04Xh 是唯讀項目" % address)

    def write_words(self, start, values, now):
        """寫入連續字組。先全部檢查，再一次套用。回傳模擬的處理時間（秒）。"""
        target = self.target
        for i, value in enumerate(values):
            self.check_write(start + i, value)
            if start + i == TARGET_REG:
                target = value
        delay = 0.0
        pending = {}           # 設定項目：名稱 -> [低字組, 高字組]
        for i, value in enumerate(values):
            address = start + i
            if UNIT_GT_FIRST <= address <= UNIT_GT_LAST:
                self.gt_words[address - UNIT_GT_FIRST] = value
            elif IN_FIRST <= address <= IN_LAST:
                for slot in range(5):
                    index = (address - IN_FIRST) * 5 + slot
                    if index < self.count:
                        for n in range(3):
                            self.controllers[index].set_sc_input(n, (value >> (slot * 3 + n)) & 1, now, self.log)
            elif address == TARGET_REG:
                self.target = value
            else:
                c = self.controllers[self.target]
                name, _attr, half = ITEM_TABLES[c.model][address]
                if name not in pending:
                    current = c.settings.get(name, 0) & 0xFFFFFFFF
                    pending[name] = [current & 0xFFFF, (current >> 16) & 0xFFFF]
                pending[name][half] = value
        if pending:
            c = self.controllers[self.target]
            for name, (low, high) in pending.items():
                delay += c.write_item(name, (high << 16) | low, now, self.log)
        return delay

    # ---- 線圈 ----

    def check_coil_read(self, address):
        if COIL_GT_FIRST <= address <= COIL_GT_LAST or COIL_OUT_FIRST <= address <= COIL_IN_LAST:
            return
        self._undocumented(address)

    def read_coil(self, address, now):
        if COIL_GT_FIRST <= address <= COIL_GT_LAST:
            return self.gt_coils[address]
        word = self.read_word(OUT_FIRST + (address - COIL_OUT_FIRST) // 16, now)
        return (word >> ((address - COIL_OUT_FIRST) % 16)) & 1

    def check_coil_write(self, address):
        if COIL_GT_FIRST <= address <= COIL_GT_LAST:
            return
        if COIL_IN_FIRST <= address <= COIL_IN_LAST and (address - COIL_IN_FIRST) % 16 != 15:
            return
        if COIL_OUT_FIRST <= address <= COIL_OUT_LAST:
            raise ModbusError(2, "線圈 %04Xh 是唯讀的外部輸出" % address)
        self._undocumented(address)

    def write_coil(self, address, state, now):
        if COIL_GT_FIRST <= address <= COIL_GT_LAST:
            self.gt_coils[address] = 1 if state else 0
            return
        offset = address - COIL_IN_FIRST
        index = (offset // 16) * 5 + (offset % 16) // 3
        if index < self.count:
            self.controllers[index].set_sc_input((offset % 16) % 3, state, now, self.log)


# =============================================================================
# 第三部分：Modbus RTU 伺服端
# =============================================================================

class Faults:
    """故障注入設定，用來測試網頁工具的錯誤處理。"""
    def __init__(self):
        self.crc_error_percent = 0
        self.no_response_percent = 0
        self.extra_delay_ms = 0


class ModbusServer:
    def __init__(self, unit, station, log):
        self.unit = unit
        self.station = station
        self.log = log
        self.faults = Faults()
        self.listen_only = False
        self.counters = dict(bus=0, comm_error=0, exception=0, server=0, no_response=0, nak=0, busy=0, overrun=0)
        self.event_count = 0
        self.event_log = []

    @staticmethod
    def request_length(buffer):
        """依功能碼推算請求封包長度；資料不夠判斷時回傳 None。"""
        if len(buffer) < 2:
            return None
        fc = buffer[1]
        if fc in (0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x08):
            return 8
        if fc in (0x07, 0x0B, 0x0C, 0x11):
            return 4
        if fc in (0x0F, 0x10):
            return 9 + buffer[6] if len(buffer) >= 7 else None
        if fc == 0x16:
            return 10
        if fc == 0x17:
            return 13 + buffer[10] if len(buffer) >= 11 else None
        return None

    def _event(self, value):
        self.event_log.insert(0, value)
        del self.event_log[64:]

    def handle(self, frame):
        """處理一個 CRC 正確的封包。回傳 (回應位元組或 None, 回應前的延遲秒數)。"""
        self.counters["bus"] += 1
        address, fc = frame[0], frame[1]
        if address not in (0, self.station):
            return None, 0.0
        self.counters["server"] += 1
        self._event(0x80)
        broadcast = address == 0
        data = bytes(frame[2:-2])
        if self.listen_only and not (fc == 0x08 and data[:2] == b"\x00\x01"):
            self.counters["no_response"] += 1
            return None, 0.0
        now = time.monotonic()
        try:
            with self.unit.lock:
                payload, delay = self._dispatch(fc, data, now)
        except SilentDrop:
            self.counters["no_response"] += 1
            self.log("未記載位址：依設定不回應")
            return None, 0.0
        except ModbusError as error:
            self.counters["exception"] += 1
            self.log("例外 %02Xh：%s" % (error.code, error.reason))
            if broadcast:
                return None, 0.0
            return self._frame(bytes([self.station, fc | 0x80, error.code])), 0.0
        except Exception as error:      # 程式錯誤也以例外 04 回應，不讓執行緒停掉
            self.counters["exception"] += 1
            self.log("內部錯誤：%r" % error)
            return self._frame(bytes([self.station, fc | 0x80, 4])), 0.0
        if payload is None or broadcast:
            self.counters["no_response"] += 1
            return None, delay
        if fc != 0x0B:
            self.event_count = (self.event_count + 1) & 0xFFFF
        self._event(0x40)
        return self._frame(bytes([self.station, fc]) + payload), delay

    @staticmethod
    def _frame(body):
        return body + struct.pack("<H", crc16(body))

    def _dispatch(self, fc, data, now):
        unit = self.unit
        if fc == 0x01:
            start, qty = struct.unpack(">HH", data[:4])
            if not 1 <= qty <= 2000:
                raise ModbusError(3, "線圈數量 %d" % qty)
            for a in range(start, start + qty):
                unit.check_coil_read(a)
            out = bytearray((qty + 7) // 8)
            for i in range(qty):
                if unit.read_coil(start + i, now):
                    out[i // 8] |= 1 << (i % 8)
            return bytes([len(out)]) + bytes(out), 0.0
        if fc == 0x03:
            start, qty = struct.unpack(">HH", data[:4])
            if not 1 <= qty <= 125:
                raise ModbusError(3, "暫存器數量 %d" % qty)
            for a in range(start, start + qty):
                unit.check_read(a)
            values = [unit.read_word(a, now) for a in range(start, start + qty)]
            delay = 0.002 if start >= TARGET_REG else 0.0     # 設定值讀取要向控制器詢問（手冊 8-5 的 T1 加 T6）
            return bytes([qty * 2]) + b"".join(struct.pack(">H", v) for v in values), delay
        if fc == 0x05:
            addr, value = struct.unpack(">HH", data[:4])
            if value not in (0x0000, 0xFF00):
                raise ModbusError(3, "線圈值 %04Xh" % value)
            unit.check_coil_write(addr)
            unit.write_coil(addr, value == 0xFF00, now)
            return data[:4], 0.0
        if fc == 0x06:
            addr, value = struct.unpack(">HH", data[:4])
            delay = unit.write_words(addr, [value], now)
            return data[:4], delay
        if fc == 0x08:
            return self._diagnostics(data)
        if fc == 0x0B:
            return struct.pack(">HH", 0, self.event_count), 0.0
        if fc == 0x0C:
            body = struct.pack(">HHH", 0, self.event_count, self.counters["bus"] & 0xFFFF) + bytes(self.event_log)
            return bytes([len(body)]) + body, 0.0
        if fc == 0x0F:
            start, qty, count = struct.unpack(">HHB", data[:5])
            if not 1 <= qty <= 1968 or count != (qty + 7) // 8:
                raise ModbusError(3, "線圈數量 %d" % qty)
            for a in range(start, start + qty):
                unit.check_coil_write(a)
            for i in range(qty):
                unit.write_coil(start + i, (data[5 + i // 8] >> (i % 8)) & 1, now)
            return data[:4], 0.0
        if fc == 0x10:
            start, qty, count = struct.unpack(">HHB", data[:5])
            if not 1 <= qty <= 123 or count != qty * 2:
                raise ModbusError(3, "暫存器數量 %d" % qty)
            values = list(struct.unpack(">" + "H" * qty, data[5:5 + count]))
            delay = unit.write_words(start, values, now)
            return data[:4], delay
        if fc == 0x11:
            return bytes([3]) + struct.pack(">H", MODEL_CODE) + b"\x00", 0.0
        if fc == 0x16:
            addr, and_mask, or_mask = struct.unpack(">HHH", data[:6])
            unit.check_read(addr)
            current = unit.read_word(addr, now)
            value = (current & and_mask) | (or_mask & (~and_mask & 0xFFFF))
            delay = unit.write_words(addr, [value], now)
            return data[:6], delay
        if fc == 0x17:
            rs, rq, ws, wq, count = struct.unpack(">HHHHB", data[:9])
            if not 1 <= rq <= 125 or not 1 <= wq <= 121 or count != wq * 2:
                raise ModbusError(3, "數量不正確")
            values = list(struct.unpack(">" + "H" * wq, data[9:9 + count]))
            delay = unit.write_words(ws, values, now)          # Modbus 規格：先寫入，再讀取
            for a in range(rs, rs + rq):
                unit.check_read(a)
            result = [unit.read_word(a, now) for a in range(rs, rs + rq)]
            return bytes([rq * 2]) + b"".join(struct.pack(">H", v) for v in result), delay
        raise ModbusError(1, "不支援的功能碼 %02Xh" % fc)

    def _diagnostics(self, data):
        sub, value = struct.unpack(">HH", data[:4])
        echo = data[:4]
        c = self.counters
        if sub == 0x00:
            return echo, 0.0
        if sub == 0x01:
            self.listen_only = False
            if value == 0xFF00:
                self.event_log = []
            return echo, 0.0
        if sub == 0x04:
            self.listen_only = True
            return None, 0.0
        if sub == 0x0A:
            for key in c:
                c[key] = 0
            return echo, 0.0
        mapping = {0x0B: "bus", 0x0C: "comm_error", 0x0D: "exception", 0x0E: "server",
                   0x0F: "no_response", 0x10: "nak", 0x11: "busy", 0x12: "overrun"}
        if sub in mapping:
            return struct.pack(">HH", sub, c[mapping[sub]] & 0xFFFF), 0.0
        if sub == 0x14:
            c["overrun"] = 0
            return echo, 0.0
        raise ModbusError(1, "不支援的診斷子功能 %04Xh" % sub)


# =============================================================================
# 第四部分：序列埠執行緒
# =============================================================================

class SerialRunner(threading.Thread):
    """讀取序列埠、切割 RTU 封包、交給 ModbusServer、送出回應。"""

    def __init__(self, port, baud, parity, server, log, log_frames):
        threading.Thread.__init__(self, daemon=True)
        self.port_name, self.baud, self.parity = port, baud, parity
        self.server, self.log, self.log_frames = server, log, log_frames
        self.running = True
        self.ser = None
        # 3.5 個字元的靜默間隔；19200 以上手冊規定為 1.75 ms。Windows 計時器較粗，下限放寬為 3 ms。
        char_s = 11.0 / baud
        self.gap_s = max(0.003, 3.5 * char_s if baud <= 19200 else 0.00175)

    def stop(self):
        self.running = False

    def run(self):
        stop_bits = serial.STOPBITS_TWO if self.parity == "N" else serial.STOPBITS_ONE   # 手冊 5-1：NONE 時自動 2 位元
        try:
            self.ser = serial.Serial(self.port_name, self.baud, bytesize=8, parity=self.parity,
                                     stopbits=stop_bits, timeout=0)
        except Exception as error:
            self.log("無法開啟 %s：%s" % (self.port_name, error))
            self.running = False
            return
        self.log("已開啟 %s：%d bps，同位 %s，停止位元 %s，站號 %d" %
                 (self.port_name, self.baud, self.parity, "2" if self.parity == "N" else "1", self.server.station))
        buffer = bytearray()
        last_rx = time.monotonic()
        try:
            while self.running:
                chunk = self.ser.read(self.ser.in_waiting or 1)
                now = time.monotonic()
                if chunk:
                    buffer.extend(chunk)
                    last_rx = now
                    self._extract(buffer)
                    continue
                if buffer and now - last_rx >= self.gap_s:
                    # 靜默間隔到了還湊不出合法封包：當成雜訊丟掉
                    self.server.counters["comm_error"] += 1
                    self.log("丟棄無法辨識的 %d 個位元組：%s" % (len(buffer), bytes(buffer[:16]).hex(" ").upper()))
                    buffer.clear()
                time.sleep(0.0005)
        finally:
            try:
                self.ser.close()
            except Exception:
                pass
            self.log("序列埠已關閉")

    def _extract(self, buffer):
        while True:
            length = ModbusServer.request_length(buffer)
            if length is None or len(buffer) < length:
                return
            frame = bytes(buffer[:length])
            if crc16(frame[:-2]) != struct.unpack("<H", frame[-2:])[0]:
                # 長度對但 CRC 錯：可能是不完整或被干擾，丟掉第一個位元組重新對齊
                self.server.counters["comm_error"] += 1
                del buffer[:1]
                continue
            del buffer[:length]
            self._serve(frame)

    def _serve(self, frame):
        faults = self.server.faults
        response, delay = self.server.handle(frame)
        if self.log_frames():
            self.log("RX " + frame.hex(" ").upper())
        if response is None:
            return
        if faults.no_response_percent and random.random() * 100 < faults.no_response_percent:
            self.log("故障注入：不回應")
            return
        if faults.crc_error_percent and random.random() * 100 < faults.crc_error_percent:
            response = response[:-1] + bytes([response[-1] ^ 0x5A])
            self.log("故障注入：CRC 錯誤")
        wait = 0.0002 + delay + faults.extra_delay_ms / 1000.0     # 手冊 8 章：指令處理時間 0.2 ms
        time.sleep(wait)
        self.ser.write(response)
        if self.log_frames():
            self.log("TX " + response.hex(" ").upper())


# =============================================================================
# 第五部分：圖形介面
# =============================================================================

def format_mm(controller, raw, is_special, now):
    if is_special:
        return controller.current_special(now)
    unit = UNIT_MM[controller.model]
    return ("%.4f" if controller.model == "HG-S" else "%.3f") % (raw * unit)


def run_gui(args):
    import tkinter as tk
    from tkinter import ttk, messagebox

    log_queue = queue.Queue()

    def log(text):
        log_queue.put("[%s] %s" % (time.strftime("%H:%M:%S"), text))

    models = parse_models(args.models, args.count)
    unit = Unit(models, log)
    state = {"server": None, "runner": None}

    root = tk.Tk()
    root.title("%s  %s" % (APP_TITLE, APP_VERSION))
    root.geometry("1180x800")

    # ---- 通訊設定 ----
    top = ttk.LabelFrame(root, text="通訊設定（對應 SC-HG1-485 的旋鈕與指撥開關）")
    top.pack(fill="x", padx=8, pady=6)
    port_var = tk.StringVar(value=args.port or "")
    baud_var = tk.StringVar(value=str(args.baud))
    parity_var = tk.StringVar(value=args.parity)
    station_var = tk.StringVar(value=str(args.station))
    log_frames_var = tk.BooleanVar(value=False)

    ttk.Label(top, text="COM 埠").grid(row=0, column=0, padx=4, pady=5)
    port_box = ttk.Combobox(top, width=12, textvariable=port_var)
    port_box.grid(row=0, column=1, padx=4)

    def refresh_ports():
        names = [p.device for p in serial.tools.list_ports.comports()] if serial else []
        port_box["values"] = names
        if names and not port_var.get():
            port_var.set(names[0])

    ttk.Button(top, text="重新掃描", command=refresh_ports).grid(row=0, column=2, padx=4)
    ttk.Label(top, text="傳輸速率").grid(row=0, column=3, padx=4)
    ttk.Combobox(top, width=8, state="readonly", textvariable=baud_var,
                 values=["1200", "2400", "4800", "9600", "19200", "38400", "57600", "115200"]).grid(row=0, column=4)
    ttk.Label(top, text="同位檢查").grid(row=0, column=5, padx=4)
    ttk.Combobox(top, width=4, state="readonly", textvariable=parity_var, values=["E", "O", "N"]).grid(row=0, column=6)
    ttk.Label(top, text="（N 時停止位元自動為 2）").grid(row=0, column=7, padx=2)
    ttk.Label(top, text="站號 1 到 99").grid(row=0, column=8, padx=4)
    ttk.Spinbox(top, from_=1, to=99, width=4, textvariable=station_var).grid(row=0, column=9)
    start_button = ttk.Button(top, text="啟動模擬器")
    start_button.grid(row=0, column=10, padx=10)

    # ---- 控制器配置 ----
    cfg = ttk.LabelFrame(root, text="控制器配置（ID 0 為主機，依序自動分配）")
    cfg.pack(fill="x", padx=8, pady=4)
    count_var = tk.StringVar(value=str(len(models)))
    encoding_var = tk.StringVar(value="N")
    undoc_var = tk.StringVar(value="exception")
    row0 = ttk.Frame(cfg)
    row0.pack(fill="x", padx=4, pady=2)
    ttk.Label(row0, text="連接台數").pack(side="left")
    ttk.Spinbox(row0, from_=1, to=15, width=4, textvariable=count_var).pack(side="left", padx=4)
    ttk.Label(row0, text="狀態暫存器台數編碼").pack(side="left", padx=(16, 2))
    ttk.Combobox(row0, width=6, state="readonly", textvariable=encoding_var, values=["N", "N-1"]).pack(side="left")
    ttk.Label(row0, text="未記載位址的反應").pack(side="left", padx=(16, 2))
    ttk.Combobox(row0, width=10, state="readonly", textvariable=undoc_var, values=["exception", "silent"]).pack(side="left")
    model_vars = []
    grid = ttk.Frame(cfg)
    grid.pack(fill="x", padx=4, pady=3)
    for i in range(15):
        frame = ttk.Frame(grid)
        frame.grid(row=i // 8, column=i % 8, padx=4, pady=2, sticky="w")
        ttk.Label(frame, text="ID%d" % i).pack(side="left")
        var = tk.StringVar(value=models[i] if i < len(models) else "HG-S")
        ttk.Combobox(frame, width=5, state="readonly", values=["HG-S", "HG-T"], textvariable=var).pack(side="left")
        model_vars.append(var)

    def apply_config():
        try:
            count = int(count_var.get())
            if not 1 <= count <= 15:
                raise ValueError
        except ValueError:
            messagebox.showerror(APP_TITLE, "連接台數必須是 1 到 15")
            return
        unit.set_models([model_vars[i].get() for i in range(count)])
        unit.count_encoding = encoding_var.get()
        unit.undocumented = undoc_var.get()
        refresh_selector()
        log("套用配置：%d 台，%s" % (count, " ".join("%d:%s" % (c.index, c.model[-1]) for c in unit.controllers)))

    ttk.Button(row0, text="套用配置", command=apply_config).pack(side="left", padx=16)

    # ---- 站點資料 ----
    middle = ttk.Panedwindow(root, orient="horizontal")
    middle.pack(fill="both", expand=True, padx=8, pady=4)
    left = ttk.LabelFrame(middle, text="即時資料")
    right = ttk.LabelFrame(middle, text="測量值、特殊狀態與故障注入")
    middle.add(left, weight=3)
    middle.add(right, weight=2)
    columns = ("id", "model", "raw", "mm", "out", "in", "zone", "preset")
    headings = ("ID", "機型", "原始值", "mm", "OUT1 2 3", "IN1 2 3（通訊）", "判定", "預設偏移")
    tree = ttk.Treeview(left, columns=columns, show="headings", height=16)
    for column, heading, width in zip(columns, headings, (40, 60, 100, 100, 80, 110, 60, 80)):
        tree.heading(column, text=heading)
        tree.column(column, width=width, anchor="center")
    tree.pack(fill="both", expand=True, padx=4, pady=4)

    selector_var = tk.StringVar(value="0")
    mode_var = tk.StringVar(value="wave")
    fixed_var = tk.StringVar(value="0")
    special_var = tk.StringVar(value="")
    form = ttk.Frame(right)
    form.pack(fill="x", padx=6, pady=6)
    ttk.Label(form, text="ID").grid(row=0, column=0, sticky="w")
    selector = ttk.Combobox(form, width=5, state="readonly", textvariable=selector_var)
    selector.grid(row=0, column=1, sticky="w")
    ttk.Radiobutton(form, text="正弦波（在 LO 與 HI 之間擺動）", value="wave", variable=mode_var).grid(row=1, column=0, columnspan=3, sticky="w")
    ttk.Radiobutton(form, text="固定值（mm）", value="fixed", variable=mode_var).grid(row=2, column=0, sticky="w")
    ttk.Entry(form, width=12, textvariable=fixed_var).grid(row=2, column=1, sticky="w")
    ttk.Label(form, text="特殊狀態").grid(row=3, column=0, sticky="w")
    ttk.Combobox(form, width=8, state="readonly", textvariable=special_var,
                 values=["", "+OVER", "-OVER", "ALARM", "------"]).grid(row=3, column=1, sticky="w")

    def refresh_selector():
        selector["values"] = [str(i) for i in range(unit.count)]
        if int(selector_var.get() or 0) >= unit.count:
            selector_var.set("0")

    def apply_measure():
        try:
            c = unit.controllers[int(selector_var.get())]
            with unit.lock:
                c.mode = mode_var.get()
                if c.mode == "fixed":
                    c.fixed_raw = int(round(float(fixed_var.get()) / UNIT_MM[c.model]))
                c.special = special_var.get()
            log("ID%d：%s%s" % (c.index, "固定 %s mm" % fixed_var.get() if c.mode == "fixed" else "正弦波",
                                 "，特殊狀態 %s" % c.special if c.special else ""))
        except (ValueError, IndexError):
            messagebox.showerror(APP_TITLE, "請輸入正確的 mm 數值")

    axis_var = tk.StringVar(value="1 已校準")
    ttk.Label(form, text="光軸狀態（HG-T）").grid(row=4, column=0, sticky="w")
    ttk.Combobox(form, width=14, state="readonly", textvariable=axis_var,
                 values=["%d %s" % (code, text) for code, text in AXIS_STATES.items()]).grid(row=4, column=1, sticky="w")
    ttk.Button(form, text="套用到此 ID", command=lambda: (apply_measure(), apply_axis())).grid(row=5, column=0, columnspan=2, pady=6, sticky="w")

    def apply_axis():
        try:
            c = unit.controllers[int(selector_var.get())]
        except (ValueError, IndexError):
            return
        with unit.lock:
            c.axis_state = int(axis_var.get().split()[0])

    fault = ttk.LabelFrame(right, text="故障注入（測試網頁工具的錯誤處理）")
    fault.pack(fill="x", padx=6, pady=6)
    crc_var, drop_var, delay_var = tk.StringVar(value="0"), tk.StringVar(value="0"), tk.StringVar(value="0")
    ttk.Label(fault, text="CRC 錯誤 %").grid(row=0, column=0, sticky="w")
    ttk.Spinbox(fault, from_=0, to=100, width=5, textvariable=crc_var).grid(row=0, column=1)
    ttk.Label(fault, text="不回應 %").grid(row=1, column=0, sticky="w")
    ttk.Spinbox(fault, from_=0, to=100, width=5, textvariable=drop_var).grid(row=1, column=1)
    ttk.Label(fault, text="額外延遲 ms").grid(row=2, column=0, sticky="w")
    ttk.Spinbox(fault, from_=0, to=5000, width=5, textvariable=delay_var).grid(row=2, column=1)

    def apply_faults():
        server = state["server"]
        if server is None:
            return
        try:
            server.faults.crc_error_percent = float(crc_var.get())
            server.faults.no_response_percent = float(drop_var.get())
            server.faults.extra_delay_ms = float(delay_var.get())
        except ValueError:
            messagebox.showerror(APP_TITLE, "故障注入請輸入數字")

    ttk.Button(fault, text="套用", command=apply_faults).grid(row=3, column=0, pady=4, sticky="w")
    counter_label = ttk.Label(right, text="", justify="left")
    counter_label.pack(fill="x", padx=8, pady=4)

    # ---- 記錄 ----
    log_frame = ttk.LabelFrame(root, text="記錄")
    log_frame.pack(fill="both", padx=8, pady=5)
    ttk.Checkbutton(log_frame, text="記錄每個封包", variable=log_frames_var).pack(anchor="w", padx=4)
    # 工作執行緒不能直接讀 tkinter 變數（tkinter 不是執行緒安全的），改由主執行緒同步到一般旗標
    log_frames_flag = {"on": False}
    log_frames_var.trace_add("write", lambda *_args: log_frames_flag.update(on=bool(log_frames_var.get())))
    log_text = tk.Text(log_frame, height=9, wrap="none")
    log_text.pack(fill="both", expand=True, padx=4, pady=4)

    def toggle():
        runner = state["runner"]
        if runner and runner.is_alive():
            runner.stop()
            runner.join(1.0)
            state["runner"] = None
            start_button.config(text="啟動模擬器")
            return
        if serial is None:
            messagebox.showerror(APP_TITLE, "找不到 pyserial，請先執行：py -m pip install pyserial")
            return
        try:
            station = int(station_var.get())
            if not 1 <= station <= 99:
                raise ValueError
        except ValueError:
            messagebox.showerror(APP_TITLE, "站號必須是 1 到 99")
            return
        apply_config()
        server = ModbusServer(unit, station, log)
        state["server"] = server
        apply_faults()
        runner = SerialRunner(port_var.get().strip(), int(baud_var.get()), parity_var.get(), server, log,
                              lambda: log_frames_flag["on"])
        state["runner"] = runner
        runner.start()
        start_button.config(text="停止模擬器")

    start_button.config(command=toggle)

    def tick():
        now = time.monotonic()
        while True:
            try:
                line = log_queue.get_nowait()
            except queue.Empty:
                break
            log_text.insert("end", line + "\n")
            if int(log_text.index("end-1c").split(".")[0]) > 2000:
                log_text.delete("1.0", "500.0")
            log_text.see("end")
        with unit.lock:
            rows = []
            for c in unit.controllers:
                raw, is_special = c.judge_raw(now)
                c.update_outputs(now)
                rows.append((c.index, c.model, raw, format_mm(c, raw, is_special, now),
                             " ".join(str(b) for b in c.out_state), " ".join(str(b) for b in c.sc_inputs),
                             c.judge_zone, c.preset_offset))
        existing = tree.get_children()
        if len(existing) != len(rows):
            tree.delete(*existing)
            existing = [tree.insert("", "end", values=row) for row in rows]
        else:
            for item, row in zip(existing, rows):
                tree.item(item, values=row)
        server = state["server"]
        if server:
            c = server.counters
            counter_label.config(text="封包 %d　錯誤 %d　例外 %d　未回應 %d　存取對象 ID%d" %
                                 (c["bus"], c["comm_error"], c["exception"], c["no_response"], unit.target))
        root.after(200, tick)

    def on_close():
        runner = state["runner"]
        if runner:
            runner.stop()
        root.destroy()

    refresh_ports()
    refresh_selector()
    root.protocol("WM_DELETE_WINDOW", on_close)
    root.after(200, tick)
    root.mainloop()


# =============================================================================
# 第六部分：命令列進入點
# =============================================================================

def parse_models(text, count):
    """把 "SSSSSTTTTTTTTTT" 這種寫法換成機型清單。"""
    text = (text or "SSSSSTTTTTTTTTT").upper()
    models = ["HG-T" if ch == "T" else "HG-S" for ch in text if ch in "ST"]
    if count:
        models = (models + ["HG-S"] * 15)[:count]
    if not 1 <= len(models) <= 15:
        raise SystemExit("台數必須是 1 到 15")
    return models


def run_headless(args):
    def log(text):
        if not args.quiet:
            print("[%s] %s" % (time.strftime("%H:%M:%S"), text), flush=True)

    unit = Unit(parse_models(args.models, args.count), log)
    unit.count_encoding = args.count_encoding
    unit.undocumented = args.undocumented
    for spec in args.fixed or []:
        index, value = spec.split("=")
        c = unit.controllers[int(index)]
        c.mode, c.fixed_raw = "fixed", int(value)
    for spec in args.axis or []:
        index, value = spec.split("=")
        unit.controllers[int(index)].axis_state = int(value)
    for spec in args.special or []:
        index, value = spec.split("=")
        unit.controllers[int(index)].special = value
    for spec in args.set or []:
        target, assignment = spec.split(":")
        name, value = assignment.split("=")
        unit.controllers[int(target)].settings[name] = int(value, 0)
    server = ModbusServer(unit, args.station, log)
    server.faults.crc_error_percent = args.crc_error
    server.faults.no_response_percent = args.no_response
    runner = SerialRunner(args.port, args.baud, args.parity, server, log, lambda: args.log_frames)
    runner.start()
    try:
        while runner.is_alive():
            time.sleep(0.2)
    except KeyboardInterrupt:
        runner.stop()
        runner.join(1.0)


def main():
    parser = argparse.ArgumentParser(description=APP_TITLE)
    parser.add_argument("--headless", action="store_true", help="不開圖形介面")
    parser.add_argument("--port", default="", help="序列埠，例如 COM11")
    parser.add_argument("--baud", type=int, default=19200, help="傳輸速率，出廠值 19200")
    parser.add_argument("--parity", default="E", choices=["E", "O", "N"], help="同位檢查，出廠值 E")
    parser.add_argument("--station", type=int, default=1, help="站號 1 到 99")
    parser.add_argument("--models", default="SSSSSTTTTTTTTTT", help="每個 ID 的機型，S 或 T")
    parser.add_argument("--count", type=int, default=0, help="連接台數（0 代表依 --models 長度）")
    parser.add_argument("--count-encoding", default="N", choices=["N", "N-1"], help="狀態暫存器的台數編碼")
    parser.add_argument("--undocumented", default="exception", choices=["exception", "silent"],
                        help="碰到手冊未記載位址時的反應")
    parser.add_argument("--fixed", action="append", help="固定測量值（原始整數），例如 0=12345")
    parser.add_argument("--special", action="append", help="特殊狀態，例如 3=ALARM")
    parser.add_argument("--axis", action="append", help="HG-T 光軸狀態 0 到 7，例如 5=4（1 為已校準）")
    parser.add_argument("--set", action="append", help="設定值（原始整數），例如 9:EXT_OUT=4")
    parser.add_argument("--crc-error", type=float, default=0, help="故障注入：CRC 錯誤的百分比")
    parser.add_argument("--no-response", type=float, default=0, help="故障注入：不回應的百分比")
    parser.add_argument("--log-frames", action="store_true", help="記錄每個封包")
    parser.add_argument("--quiet", action="store_true", help="不輸出記錄")
    args = parser.parse_args()
    if args.headless:
        if not args.port:
            raise SystemExit("--headless 需要指定 --port")
        if serial is None:
            raise SystemExit("找不到 pyserial，請先執行：py -m pip install pyserial")
        run_headless(args)
    else:
        run_gui(args)


if __name__ == "__main__":
    main()
