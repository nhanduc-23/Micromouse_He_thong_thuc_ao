# -*- coding: utf-8 -*-
"""
@file    : core/config.py
@brief   : Cấu hình hằng số toán học, động học robot, ngưỡng cảm biến ToF
           và ánh xạ chân phần cứng STM32F411 (Chuyển đổi từ config.h)
"""

from dataclasses import dataclass


# 1. HẰNG SỐ TOÁN HỌC & ĐỘNG HỌC ROBOT

PI: float = 3.1415926535
RAD_TO_DEG: float = 180.0 / PI
DEG_TO_RAD: float = PI / 180.0

WHEEL_DIAMETER_MM: float = 34.0
WHEEL_TRACK_MM: float = 91.0
ENCODER_PPR: float = 7.0
GEAR_RATIO: float = 30.0

COUNTS_PER_REV: float = 825.0
WHEEL_CIRCUMFERENCE_MM: float = PI * WHEEL_DIAMETER_MM
MM_PER_COUNT: float = WHEEL_CIRCUMFERENCE_MM / COUNTS_PER_REV

FULL_CELL: float = 180.0
PWM_MAX_LIMIT: int = 1000

# Xung lùi căn chỉnh cơ học tỳ vách
DOCK_REVERSE_PWM: float = 220.0


# 2. NGƯỠNG CẢM BIẾN TOF CHUẨN HÓA TỪ SỐ LIỆU ĐO THỰC TẾ

WALL_FRONT_THRESHOLD: float = 135.0
WALL_DIAG_THRESHOLD: float = 168.0
WALL_OPENING_HIGH_THRESHOLD: float = 188.0

TARGET_DIAG_DIST: float = 110.0
MAX_WALL_ERROR_CLAMP: float = 45.0

# Mốc dừng ToF mắt thẳng: Trục bánh xe ở đúng tâm ô đo được 42-50mm
FRONT_TURN_TRIGGER_MAX_MM: float = 48.0
CRASH_DIST_LIMIT_MM: float = 32.0

# THÔNG SỐ CƠ KHÍ PHỤC VỤ CĂN TIM 2 VÁCH (DUAL-WALL DOCKING)
D_AXLE_TO_REAR_MM: float = 44.0
DOCK_RETURN_CENTER_MM: float = 40.0


# 3. ĐỊNH NGHĨA PHẦN CỨNG (PIN MAPPING - LƯU THÔNG TIN CHÂN STM32F411)

@dataclass(frozen=True)
class Pin:
    port: str
    pin: int

# Các chân điều khiển mạch cầu H TB6612FNG
MOTOR_STBY = Pin("GPIOA", 5)
MOTOR_AIN1 = Pin("GPIOB", 12)
MOTOR_AIN2 = Pin("GPIOB", 13)
MOTOR_BIN1 = Pin("GPIOB", 14)
MOTOR_BIN2 = Pin("GPIOB", 15)

# Các chân XSHUT cấp nguồn/đổi địa chỉ I2C cho 4 cảm biến laser VL53L0X (tên theo hướng nhìn)
XSHUT_FRONT_L = Pin("GPIOA", 3)
XSHUT_DIAG_L  = Pin("GPIOA", 4)
XSHUT_DIAG_R  = Pin("GPIOB", 0)
XSHUT_FRONT_R = Pin("GPIOB", 1)

# Bí danh chân XSHUT tương thích với tên gọi trong CubeMX (main.c)
XSHUT_L  = Pin("GPIOA", 3)
XSHUT_FL = Pin("GPIOA", 4)
XSHUT_FR = Pin("GPIOB", 0)
XSHUT_R  = Pin("GPIOB", 1)

# Các chân đọc xung vuông pha A/B từ Encoder 2 bánh xe
ENCODER_L_A = Pin("GPIOA", 0)
ENCODER_L_B = Pin("GPIOA", 1)
ENCODER_R_A = Pin("GPIOA", 6)
ENCODER_R_B = Pin("GPIOA", 7)

# Các chân xuất xung PWM điều tốc 2 động cơ
PWM_LEFT  = Pin("GPIOA", 9)
PWM_RIGHT = Pin("GPIOA", 8)

# Các chân ngoại vi giao tiếp người dùng & Bluetooth
LED_BOARD = Pin("GPIOC", 13)
BTN_MODE  = Pin("GPIOA", 2)
BT_TXD    = Pin("GPIOA", 11)
BT_RXD    = Pin("GPIOA", 12)
