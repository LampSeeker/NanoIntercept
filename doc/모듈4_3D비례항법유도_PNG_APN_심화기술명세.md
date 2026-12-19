# [심화 기술 명세] 모듈 4: 3D 벡터 비례 항법 유도 (PNG / APN) 및 시선각속도($\dot{\boldsymbol{\lambda}}$) 기반 추격·회피 알고리즘

본 문서는 고속 이동체 자율 인식·추적 파이프라인의 핵심 판단 두뇌인 **모듈 4(유도 알고리즘, Guidance Law)**를 전문가 수준으로 해부한 기술 명세서입니다. 모듈 3(InEKF + KalmanNet)에서 출력된 3차원 상대 위치·속도·가속도 벡터를 입력받아, **3D 벡터 비례 항법(3D Vector PNG)**과 **증강 비례 항법(APN)**, **비전(카메라) 픽셀 각속도 기반 무거리(Range-Free) 유도**, **충돌 회피(Collision Avoidance) 유도**, 그리고 산출된 가속도 명령을 기체의 **목표 기울기 자세(Roll/Pitch/Yaw) 및 목표 각속도($\boldsymbol{\omega}_{\text{des}}$)**로 변환하는 물리 동역학 수식까지 상세히 기술합니다.

---

## 1. 유도 기하학의 핵심: 3D 시선 벡터($\mathbf{r}$)와 시선각속도 벡터($\boldsymbol{\Omega}_{\text{LOS}}$)

2차원 평면에서의 각도($\lambda$)를 3차원 공간(상하·좌우 동시 기동)으로 확장하려면 스칼라 각도 대신 **3차원 벡터 외적(Cross Product)**을 사용해야 연산 특이점(Gimbal Lock) 없이 깔끔하게 유도 명령을 뽑아낼 수 있습니다.

### ① 상대 위치 및 상대 속도 벡터 정의
* **상대 위치 벡터 ($\mathbf{r}$):** 내 기체($\mathbf{p}_{\text{self}}$)에서 목표물($\mathbf{p}_{\text{target}}$)을 가리키는 벡터입니다.
  $$\mathbf{r} = \mathbf{p}_{\text{target}} - \mathbf{p}_{\text{self}}, \quad R = \|\mathbf{r}\|, \quad \hat{\mathbf{u}}_r = \frac{\mathbf{r}}{R}$$
* **상대 속도 벡터 ($\mathbf{v}_{\text{rel}}$):** 목표물 속도($\mathbf{v}_{\text{target}}$)에서 내 기체 속도($\mathbf{v}_{\text{self}}$)를 뺀 벡터입니다.
  $$\mathbf{v}_{\text{rel}} = \mathbf{v}_{\text{target}} - \mathbf{v}_{\text{self}}$$
* **접근 속도 ($V_c$, Closing Velocity):** 두 물체가 서로 가까워지는 속도로, 상대 속도 벡터를 시선 단위 벡터($\hat{\mathbf{u}}_r$)에 정사영한 값의 부호를 반전시킵니다. ($V_c > 0$이면 접근 중, $V_c < 0$이면 멀어지는 중)
  $$V_c = -\dot{R} = -\left(\mathbf{v}_{\text{rel}} \cdot \hat{\mathbf{u}}_r\right)$$

### ② 3D 시선각속도 벡터 ($\boldsymbol{\Omega}_{\text{LOS}}$) 유도
시선 단위 벡터($\hat{\mathbf{u}}_r$)가 3차원 공간에서 어느 축을 중심으로 얼마나 빠르게 회전하고 있는지 나타내는 각속도 벡터는 상대 위치와 상대 속도의 외적으로 정확히 정의됩니다.

$$\boldsymbol{\Omega}_{\text{LOS}} = \frac{\mathbf{r} \times \mathbf{v}_{\text{rel}}}{\mathbf{r} \cdot \mathbf{r}} = \frac{\mathbf{r} \times \mathbf{v}_{\text{rel}}}{R^2}$$

* **기하학적 의미:** 만약 $\boldsymbol{\Omega}_{\text{LOS}} = \mathbf{0}$이라면, 상대 속도 벡터 $\mathbf{v}_{\text{rel}}$이 시선 벡터 $\mathbf{r}$과 완벽히 평행하다는 뜻이며, 이는 두 물체가 **충돌 코스(Collision Course)** 위에 있음을 보장합니다.

> **📌 섹션 1 용어 각주**
> * **시선 단위 벡터 ($\hat{\mathbf{u}}_r$, Line-of-Sight Unit Vector):** 내 기체에서 목표물을 바라보는 방향만을 나타내는 길이가 `1`인 3차원 방향 벡터입니다.
> * **접근 속도 ($V_c$, Closing Velocity):** 목표물과 내 기체 사이의 직선 거리($R$)가 1초당 줄어드는 속력($-\dot{R}$)을 의미합니다.
> * **외적 ($\mathbf{a} \times \mathbf{b}$, Cross Product):** 두 3차원 벡터 모두에 수직인 새로운 벡터를 생성하는 연산으로, 시선 벡터가 회전하는 축의 방향과 회전 각속도의 크기를 동시에 구할 때 사용합니다.

---

## 2. 3D 비례 항법(PNG) 및 증강 비례 항법(APN) 유도 법칙

시선각속도 벡터($\boldsymbol{\Omega}_{\text{LOS}}$)를 `0`으로 수렴시키기 위해 내 기체가 발생시켜야 할 **목표 가속도 명령 벡터($\mathbf{a}_{\text{cmd}}$)**를 계산하는 핵심 알고리즘입니다.

### ① 순수 비례 항법 (Pure PNG) vs 진비례 항법 (True PNG)
1. **진비례 항법 (TPNG, True Proportional Navigation):** 가속도 명령을 시선 벡터($\hat{\mathbf{u}}_r$)에 수직인 방향으로 가합니다.
   $$\mathbf{a}_{\text{TPNG}} = N \cdot V_c \cdot \left(\boldsymbol{\Omega}_{\text{LOS}} \times \hat{\mathbf{u}}_r\right)$$
2. **3D 벡터 비례 항법 (Vector PNG — 내 기체 속도 벡터 기준):** 내 기체의 현재 속도 단위 벡터($\hat{\mathbf{u}}_m = \mathbf{v}_{\text{self}} / \|\mathbf{v}_{\text{self}}\|$)에 수직인 방향으로 횡가속도를 발생시켜, 기체의 속력을 잃지 않고 선회(Turn)만을 통해 경로를 수정합니다.
   $$\mathbf{a}_{\text{PNG}} = N \cdot V_c \cdot \left(\boldsymbol{\Omega}_{\text{LOS}} \times \hat{\mathbf{u}}_m\right)$$
   *(여기서 $N$은 항법 상수로 보통 $3.0 \sim 5.0$을 사용합니다.)*

### ② 증강 비례 항법 (APN, Augmented Proportional Navigation)
목표물이 시속 100km로 직진하지 않고 급선회(가속도 $\mathbf{a}_{\text{target}}$)하며 회피 기동을 할 때, 목표물 가속도의 시선 수직 성분($\mathbf{a}_{t, \perp}$)을 예측하여 선제적으로 보상하는 최신 유도 법칙입니다.

$$\mathbf{a}_{t, \perp} = \mathbf{a}_{\text{target}} - \left(\mathbf{a}_{\text{target}} \cdot \hat{\mathbf{u}}_r\right)\hat{\mathbf{u}}_r$$

$$\mathbf{a}_{\text{APN}} = N \cdot V_c \cdot \left(\boldsymbol{\Omega}_{\text{LOS}} \times \hat{\mathbf{u}}_m\right) + \frac{N}{2} \mathbf{a}_{t, \perp}$$

* **ZEM (Zero-Effort Miss, 무노력 오차) 관점 해석:** 현재 상태에서 내가 아무런 조종을 하지 않고 그대로 직진할 때 목표물을 빗나가는 최단 거리 벡터를 **ZEM**이라고 합니다. APN은 목표물의 급선회 가속도까지 반영한 미래 ZEM을 매 순간 `0`으로 만드는 최적 제어 해(Optimal Control Solution)와 수학적으로 일치합니다.

> **📌 섹션 2 용어 각주**
> * **항법 상수 ($N$, Navigation Constant):** 시선각속도 변화에 대해 기체가 얼마나 민감하게 선회 가속도를 낼지 결정하는 무차원 비례 게인입니다. $N < 2$이면 목표물을 따라잡지 못하고, $N > 6$이면 센서 노이즈에 과민 반응하여 기체가 진동합니다.
> * **ZEM (Zero-Effort Miss, 무노력 오차):** 현재 시점 이후로 기체가 추가적인 회피나 추격 조종(가속)을 전혀 하지 않을 때, 목표물과 가장 가까이 스쳐 지나가는 최소 이탈 거리 벡터를 의미합니다.

---

## 3. 단일 카메라(비전) 각속도 기반 무거리(Range-Free) 유도 기법

단일 카메라 환경에서 거리($R$)나 접근 속도($V_c$) 추정치에 일시적 오차가 있더라도, **카메라 픽셀 위치 변화와 기체 IMU 자이로 각속도만을 결합**하면 시선각속도($\boldsymbol{\Omega}_{\text{LOS}}$)를 직접 측정해 정밀 유도를 수행할 수 있습니다.

1. **카메라 기준 시선 단위 벡터($\mathbf{b}_c$) 및 변화율($\dot{\mathbf{b}}_c$):** YOLO26이 추적한 중심 픽셀 $(u, v)$로부터 단위 벡터 $\mathbf{b}_c$를 구하고, 프레임 간 미분(또는 EKF 필터링)으로 화면 내 시선 변화율 $\dot{\mathbf{b}}_c$를 얻습니다.
2. **절대 시선각속도 복원 (자이로 각속도 합성):** 화면 속 목표물의 움직임에는 내 기체가 회전해서 생긴 겉보기 움직임($\boldsymbol{\omega}_{\text{self}} \times \mathbf{b}_w$)이 섞여 있습니다. 이를 더해 주면 순수 절대 시선각속도가 도출됩니다.
   $$\boldsymbol{\Omega}_{\text{LOS}} = \mathbf{b}_w \times \left(\dot{\mathbf{b}}_w + \boldsymbol{\omega}_{\text{self}} \times \mathbf{b}_w\right)$$
3. **고정 접근 속도 가정($\hat{V}_c$) 적용:** 거리를 모를 때는 예상 접근 속도 상수($\hat{V}_c$, 예: $30\text{ m/s}$)와 항법 상수 $N$을 결합한 유효 게인 $K_{\text{nav}} = N \cdot \hat{V}_c$를 사용하면 거리 센서 없이도 안정적인 비례 항법 유도가 작동합니다.

---

## 4. 충돌 회피(Collision Avoidance) 유도 법칙

추격과 반대로 시속 100km로 정면에서 다가오는 장애물이나 기체를 피해야 할 때는 **시선각속도($\boldsymbol{\Omega}_{\text{LOS}}$)를 `0`이 아닌 특정 목표 회전율 이상으로 밀어내어 ZEM(최소 이탈 거리)을 안전 반경($R_{\text{safe}}$) 밖으로 확보**합니다.

1. **충돌 위험 판별 (Time-to-Go, $t_{\text{go}}$ 및 ZEM 계산):**
   $$t_{\text{go}} = \frac{R}{V_c}, \quad \mathbf{ZEM} = \mathbf{r} + \mathbf{v}_{\text{rel}} \cdot t_{\text{go}}$$
   * $V_c > 0$이고 $\|\mathbf{ZEM}\| < R_{\text{safe}}$일 때 충돌 위험 상태로 진입합니다.
2. **회피 방향 단위 벡터 ($\hat{\mathbf{u}}_{\text{avoid}}$) 결정:**
   * 현재 ZEM 벡터 방향(이미 살짝 비켜나 있는 방향)으로 더 밀어주어 최소 에너지로 회피 경로를 생성합니다. (정면 충돌 코스로 $\|\mathbf{ZEM}\| \approx 0$일 경우 기체 우측 수평 방향을 기본 회피 축으로 선택)
   $$\hat{\mathbf{u}}_{\text{avoid}} = \frac{\mathbf{ZEM}}{\|\mathbf{ZEM}\|}$$
3. **회피 가속도 명령 ($\mathbf{a}_{\text{avoid}}$):** 남은 시간($t_{\text{go}}$) 동안 안전 반경 $R_{\text{safe}}$만큼 거리를 벌리기 위한 최소 필요 횡가속도를 산출합니다.
   $$\mathbf{a}_{\text{avoid}} = \frac{2 \left(R_{\text{safe}} - \|\mathbf{ZEM}\|\right)}{t_{\text{go}}^2} \hat{\mathbf{u}}_{\text{avoid}}$$

> **📌 섹션 3 & 4 용어 각주**
> * **Time-to-Go ($t_{\text{go}}$):** 현재 접근 속도($V_c$)가 유지된다고 가정할 때, 내 기체와 목표물(또는 장애물)이 최단 거리에 도달하기까지 남은 잔여 시간(초)입니다.
> * **안전 반경 ($R_{\text{safe}}$, Safety Margin):** 충돌 회피 시 기체 크기, 센서 노이즈, 돌풍 오차를 고려하여 목표물과 최소한으로 유지해야 하는 구형(Sphere) 안전 거리 임계값입니다.

---

## 5. 유도 가속도 명령($\mathbf{a}_{\text{cmd}}$) → 기체 목표 자세 및 각속도($\boldsymbol{\omega}_{\text{des}}$) 변환

멀티로터(드론)나 고정익 기체는 옆으로 바로 미끄러지지 않고 **기체를 기울여(Roll/Pitch) 추력 벡터의 방향을 꺾어야** 가속도 $\mathbf{a}_{\text{cmd}}$가 발생합니다. 모듈 4의 마지막 단계는 $\mathbf{a}_{\text{cmd}}$를 하위 제어기(모듈 5: INDI/PID)가 알아듣는 **목표 추력($T_{\text{des}}$)과 목표 각속도($\boldsymbol{\omega}_{\text{des}}$)**로 변환하는 것입니다.

1. **목표 총 추력 벡터 ($\mathbf{f}_{\text{des}}$) 계산:** 유도 가속도 $\mathbf{a}_{\text{cmd}}$에 중력 가속도 $\mathbf{g} = [0, 0, -9.81]^T$를 상쇄하기 위한 추력을 더합니다.
   $$\mathbf{f}_{\text{des}} = m \left(\mathbf{a}_{\text{cmd}} - \mathbf{g}\right), \quad T_{\text{des}} = \|\mathbf{f}_{\text{des}}\|$$
2. **목표 기체 동체 Z축 ($\hat{\mathbf{z}}_{b, \text{des}}$) 정렬:** 프로펠러 추력이 향해야 할 위쪽 방향 단위 벡터입니다.
   $$\hat{\mathbf{z}}_{b, \text{des}} = \frac{\mathbf{f}_{\text{des}}}{\|\mathbf{f}_{\text{des}}\|}$$
3. **목표 자세 회전 행렬 ($R_{\text{des}} \in SO(3)$) 구성 및 목표 각속도($\boldsymbol{\omega}_{\text{des}}$) 산출:**
   * 카메라가 목표물을 계속 바라보도록 목표 기수 방향(Heading, $\psi_{\text{des}}$)을 시선 벡터의 수평 투영 방향으로 설정하고, 외적을 통해 목표 동체 X축($\hat{\mathbf{x}}_{b, \text{des}}$)과 Y축($\hat{\mathbf{y}}_{b, \text{des}}$)을 직교 완성합니다.
   * 현재 기체 회전 행렬 $R_{\text{self}}$와 목표 회전 행렬 $R_{\text{des}}$ 사이의 자세 오차 벡터($\mathbf{e}_R$)를 리 대수 로그 사상(Vee 연산 $\vee$)으로 추출한 뒤, 자세 P게인($K_R$)을 곱해 하위 루프에 넘길 **목표 각속도($\boldsymbol{\omega}_{\text{des}}$)**를 출력합니다.
   $$\mathbf{e}_R = \frac{1}{2} \left(R_{\text{des}}^T R_{\text{self}} - R_{\text{self}}^T R_{\text{des}}\right)^\vee, \quad \boldsymbol{\omega}_{\text{des}} = -K_R \mathbf{e}_R$$

> **📌 섹션 5 용어 각주**
> * **추력 벡터링 (Thrust Vectoring / Attitude-to-Acceleration):** 프로펠러의 추력 방향이 항상 기체 동체의 위쪽($+\hat{\mathbf{z}}_b$)으로 고정된 멀티로터에서, 원하는 방향으로 수평 가속도를 내기 위해 기체 자체를 롤(Roll)·피치(Pitch) 각도로 기울이는 제어 원리입니다.
> * **Vee 연산 ($\vee$, Vee Map):** $3 \times 3$ 반대칭 행렬($[\mathbf{e}]_\times$)에서 3개의 독립적인 회전 오차 성분 $[e_x, e_y, e_z]^T$만 뽑아내어 3차원 벡터로 되돌리는 연산(Skew 연산의 역연산)입니다.

---

## 6. [모듈 4 구현 코드] 3D PNG / APN 유도 + 충돌 회피 + 목표 각속도($\boldsymbol{\omega}_{\text{des}}$) 변환기 (Python)

```python
import numpy as np


def vee_map(skew_mat: np.ndarray) -> np.ndarray:
    """3x3 반대칭 행렬 -> 3차원 오차 벡터 변환 (Skew의 역연산)"""
    return np.array([skew_mat[2, 1], skew_mat[0, 2], skew_mat[1, 0]])


class GuidanceController3D:
    """
    모듈 3(InEKF)의 3D 추정 상태를 입력받아:
    1) 3D 벡터 비례 항법(PNG) / 증강 비례 항법(APN) 추격 가속도 산출
    2) ZEM 기반 충돌 회피(Collision Avoidance) 가속도 산출
    3) 추력 벡터링을 통한 기체 목표 추력(T_des) 및 목표 각속도(omega_des) 변환
    """
    def __init__(self, nav_constant=4.0, max_accel=15.0, mass_kg=1.2, attitude_kp=6.0):
        self.N = nav_constant          # 항법 상수 (보통 3.0 ~ 5.0)
        self.a_max = max_accel         # 기체 최대 허용 횡가속도 (m/s^2)
        self.mass = mass_kg            # 기체 질량 (kg)
        self.k_R = attitude_kp         # 자세 오차 -> 목표 각속도 변환 게인
        self.gravity = np.array([0.0, 0.0, -9.81])

    def compute_pursuit_accel(self, self_pos, self_vel, target_pos, target_vel, target_accel=None):
        """3D 벡터 비례 항법(PNG) 및 증강 비례 항법(APN) 가속도 명령 계산"""
        r_vec = target_pos - self_pos
        dist = max(np.linalg.norm(r_vec), 1e-3)
        u_r = r_vec / dist  # 시선 단위 벡터 (LOS)

        v_rel = target_vel - self_vel
        v_closing = -np.dot(v_rel, u_r)  # 접근 속도 V_c

        # 3D 시선각속도 벡터 Omega_LOS = (r x v_rel) / R^2
        omega_los = np.cross(r_vec, v_rel) / (dist ** 2)

        # 기체 진행 방향 단위 벡터 (정지 상태에 가까우면 시선 벡터 사용)
        self_speed = np.linalg.norm(self_vel)
        u_m = self_vel / self_speed if self_speed > 0.5 else u_r

        # 1. 3D 비례 항법(PNG) 기본 횡가속도 명령
        a_cmd = self.N * max(v_closing, 1.0) * np.cross(omega_los, u_m)

        # 2. 목표물 가속도 추정치가 있을 경우 증강 비례 항법(APN) 항 추가
        if target_accel is not None:
            a_target_perp = target_accel - np.dot(target_accel, u_r) * u_r
            a_cmd += 0.5 * self.N * a_target_perp

        # 물리적 최대 가속도 한계 클리핑
        accel_norm = np.linalg.norm(a_cmd)
        if accel_norm > self.a_max:
            a_cmd = (a_cmd / accel_norm) * self.a_max

        return a_cmd, omega_los, v_closing

    def compute_collision_avoidance_accel(self, self_pos, self_vel, obs_pos, obs_vel, safe_radius=3.0):
        """ZEM(무노력 오차) 및 Time-to-Go 기반 충돌 회피 가속도 계산"""
        r_vec = obs_pos - self_pos
        dist = max(np.linalg.norm(r_vec), 1e-3)
        u_r = r_vec / dist

        v_rel = obs_vel - self_vel
        v_closing = -np.dot(v_rel, u_r)

        # 멀어지고 있으면 회피 불필요
        if v_closing <= 0.1:
            return np.zeros(3)

        t_go = dist / v_closing
        zem = r_vec + v_rel * t_go  # 무노력 최단 이탈 거리 벡터
        zem_dist = np.linalg.norm(zem)

        if zem_dist >= safe_radius:
            return np.zeros(3)

        # 정면 충돌(ZEM ~ 0)일 경우 우측 수평 방향을 기본 회피 축으로 설정
        if zem_dist < 1e-3:
            u_avoid = np.cross(u_r, np.array([0.0, 0.0, 1.0]))
            u_avoid /= max(np.linalg.norm(u_avoid), 1e-3)
        else:
            u_avoid = zem / zem_dist

        a_avoid = (2.0 * (safe_radius - zem_dist) / max(t_go ** 2, 0.05)) * u_avoid
        accel_norm = np.linalg.norm(a_avoid)
        if accel_norm > self.a_max:
            a_avoid = (a_avoid / accel_norm) * self.a_max
        return a_avoid

    def accel_to_attitude_rates(self, a_cmd, self_rot_world, target_los_vec):
        """
        유도 가속도 명령(a_cmd) -> 기체 목표 추력(T_des) 및 목표 각속도(omega_des) 변환
        (모듈 5 INDI/PID 하위 제어기의 직접 입력값 생성)
        """
        # 1. 중력 보상 포함 목표 추력 벡터 계산
        f_des = self.mass * (a_cmd - self.gravity)
        thrust_des = np.linalg.norm(f_des)
        z_b_des = f_des / max(thrust_des, 1e-5)

        # 2. 카메라가 목표물을 정면으로 주시하도록 기수 방향(Heading) 정렬
        heading_vec = np.array([target_los_vec[0], target_los_vec[1], 0.0])
        if np.linalg.norm(heading_vec) < 1e-3:
            heading_vec = self_rot_world[:, 0]
        x_c_des = heading_vec / np.linalg.norm(heading_vec)

        # 외적을 이용해 직교 좌표계(SO(3) 목표 회전 행렬 R_des) 완성
        y_b_des = np.cross(z_b_des, x_c_des)
        y_b_des /= max(np.linalg.norm(y_b_des), 1e-5)
        x_b_des = np.cross(y_b_des, z_b_des)

        R_des = np.column_stack((x_b_des, y_b_des, z_b_des))

        # 3. 리 대수(SO(3)) 자세 오차 벡터 e_R 추출 -> 목표 각속도 omega_des 산출
        err_mat = 0.5 * (R_des.T @ self_rot_world - self_rot_world.T @ R_des)
        e_R = vee_map(err_mat)
        omega_des = -self.k_R * e_R

        return thrust_des, omega_des, R_des


# --- 동작 검증 시뮬레이션 ---
if __name__ == "__main__":
    guidance = GuidanceController3D(nav_constant=4.0, max_accel=15.0, mass_kg=1.2)

    # 내 기체: 시속 54km(15 m/s)로 전진 중, 수평 자세
    self_pos = np.array([0.0, 0.0, 15.0])
    self_vel = np.array([15.0, 0.0, 0.0])
    self_rot = np.eye(3)

    # 목표물: 40m 전방에서 우측으로 시속 100km(27.8 m/s) 횡단 기동 중
    target_pos = np.array([40.0, 5.0, 18.0])
    target_vel = np.array([0.0, 27.8, 0.0])
    target_acc = np.array([0.0, 2.5, 0.0])  # 우측으로 가속 선회 중

    a_cmd, omega_los, v_c = guidance.compute_pursuit_accel(
        self_pos, self_vel, target_pos, target_vel, target_accel=target_acc
    )
    thrust_des, omega_des, _ = guidance.accel_to_attitude_rates(
        a_cmd, self_rot, target_pos - self_pos
    )

    print(f"접근 속도(V_c): {v_c:.2f} m/s | 시선각속도 크기: {np.linalg.norm(omega_los):.3f} rad/s")
    print(f"유도 가속도 명령(a_cmd): {np.round(a_cmd, 2)} m/s^2")
    print(f"목표 총 추력(T_des): {thrust_des:.2f} N | 목표 각속도(omega_des): {np.round(omega_des, 2)} rad/s")
```

> **📌 섹션 6 용어 각주**
> * **클리핑 / 포화 제한 (Clipping / Saturation):** 계산된 목표 가속도나 각속도가 기체 모터와 프로펠러가 낼 수 있는 물리적 한계치를 초과해 기체가 뒤집히는 것(Loss of Control)을 막기 위해, 방향은 유지하되 크기만 최대 허용치(`a_max`) 이내로 잘라내는 안전장치입니다.
