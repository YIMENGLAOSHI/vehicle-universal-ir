# Vehicle Dynamics v0.3 — 实施说明

状态：**SIMULATION_ONLY / 研究基线**。本模块不是生产控制器，不得直接连接真实车辆执行器，也不构成 ISO 26262 / ISO 21448 合规或安全认证。

## 模型范围

新增 `kernel/vehicle_dynamics.py`：平面单轨（bicycle）三自由度基线模型，状态为纵向速度 `vx_mps`、横向速度 `vy_mps`、横摆角速度 `yaw_rate_radps`。模型包含前后轴线性侧偏刚度、准静态纵向载荷转移、前后轴组合滑移摩擦圆约束、空气阻力和滚动阻力。

## 调用契约

```python
from vehicle_dynamics import single_track_derivatives
out = single_track_derivatives(
    params={
        "mass_kg": 1600.0, "yaw_inertia_kgm2": 2500.0,
        "lf_m": 1.2, "lr_m": 1.6, "cg_height_m": 0.55,
        "cornering_stiffness_front_n_per_rad": 80000.0,
        "cornering_stiffness_rear_n_per_rad": 85000.0,
        "friction_mu": 0.85,
    },
    state={"vx_mps": 20.0, "vy_mps": 0.0, "yaw_rate_radps": 0.0},
    control={"steering_rad": 0.0, "fx_front_n": 0.0, "fx_rear_n": 0.0},
)
```

输出包含状态导数、车体加速度、横摆力矩、前后轴法向载荷、轮胎力、饱和标志、摩擦利用率和模型范围标识。

## 关键公式与边界

纵向载荷转移近似：
```
Fz_front = m*g*lr/L - m*ax*h/L
Fz_rear  = m*g*lf/L + m*ax*h/L
```

组合滑移下每轴横向力受剩余摩擦圆约束：
```
|Fy_i| <= sqrt(max(0, (mu*Fz_i)^2 - Fx_i^2))
```

这是透明、可测试的研究基线，不包含 Pacejka/MF-Tyre、高频轮胎松弛、悬架/侧倾、载荷敏感轮胎、左右分离附着、ABS/ESC、制动热衰退或完整六自由度模型。低速侧偏角采用正则化，不适合停车/极低速精细操纵。

## 后续验证

1. ODE 积分步长收敛性；
2. 与可信参考模型及实车测量数据对照；
3. 独立校准集上的参数辨识；
4. 分离附着、弯道制动、转向不足/过度场景；
5. 参数不确定性传播与敏感性；
6. 时间戳过期、坐标系/符号错误、缺参、执行器饱和的故障注入。

验收只证明代码在给定假设下满足相应测试，不证明模型与真实车辆一致，更不证明整车安全。
