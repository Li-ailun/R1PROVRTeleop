# R1 Pro Model Baselines

Established: 2026-09-14

本目录是 R1 Pro 当前模型的正式集中基准库。

所有模型均由原工程目录复制得到。
源目录没有移动、删除或替换。

---

## 01_fiveages_original_21d

来源：

fiveages_r1pro_legubiao_humble_21d_three_target_wbc

定位：

原始 FiveAges 21D 三目标 WBC 模型基准。

原始：

base_link -> torso_joint1

xyz = -0.032845 0 0.301

---

## 02_fiveages_collision_real_aligned

来源：

fiveages_r1pro_legubiao_humble_21d_three_target_wbc_collision

定位：

当前正式使用的 FiveAges collision 实机运动学对齐模型。

当前：

base_link -> torso_joint1

xyz = -0.079032 0 0.34865

该安装位置已经对齐 Galaxea E1 / 2025 实机模型。

已完成 collision 与 SDK E1 的 21D 主体运动学随机 FK 对比：

Body:
max position error = 0.000350 mm

Left link7:
max position error = 0.000350 mm

Right link7:
max position error = 0.002088 mm

该模型作为当前进入实机阶段的主要运动学基准。

---

## 03_galaxea_official_2025

来源：

official_galaxea

定位：

Galaxea 官方公开资产以及当前实机 mobiman 模型参考基准。

其中当前实机 mobiman R1_PRO 已验证与机器人安装版本一致。

---

## 04_galaxea_sdk_e1_non2026

来源：

r1pro_e1_non2026_model

定位：

当前 R1 Pro E1 / non-2026 实机 SDK 模型基准。

主要包含：

- r1pro_urdf/urdf/r1pro.urdf
- r1pro_urdf/meshes/
- teleop_reference/r1_pro_whole_body.urdf

用于官方 E1 / non-2026 几何和运动学参考。

---

## 当前关系

01_fiveages_original_21d
    原始 FiveAges 基准

02_fiveages_collision_real_aligned
    当前正式 WBC / 实机运动学基准

03_galaxea_official_2025
    Galaxea 官方 / mobiman 2025 基准

04_galaxea_sdk_e1_non2026
    SDK E1 / non-2026 基准

---

## Shared Environment

Path:

environment/

定位：

FiveAges WBC 各版本共享的环境资产基准。

后续以下控制工程统一引用该目录：

- 18D dual-target WBC
- 21D dual-target WBC
- 21D three-target WBC

该目录独立于具体机器人模型版本，与 01/02/03/04 四类模型基准同级。
