# [심화 기술 명세] 모듈 3: 3D 공간 변환, 자기운동 보상 및 InEKF + KalmanNet 상태 추정

본 문서는 고속 이동체 자율 인식·추적 파이프라인의 핵심 두뇌인 **모듈 3(3D 공간 변환 및 상태 추정)**을 전문가 수준으로 해부한 기술 명세서입니다. 단일 카메라(Monocular) 2D 픽셀 좌표를 지면 기준 3차원 절대 좌표계로 역투영하는 기하학 공식부터, **불변 확장 칼만 필터(InEKF)의 리 군($SE_2(3)$) 행렬 연산**, **방위각 전용(Bearing-Only) 거리 수렴**, **KalmanNet의 신경망 칼만 이득(Kalman Gain) 학습 구조**, 그리고 **지연 시간(Latency) 선행 예측 보상**까지 수식, 용어 각주, 실행 가능한 Python 코드로 정리했습니다.

---

## 1. 단일 카메라 3D 역투영 및 자기운동 보상 (Ego-Motion Compensation)

카메라가 장착된 내 기체(Observer)와 추적 대상(Target)이 서로 동시에 고속으로 움직일 때는 **카메라 좌표계(Camera Frame)**의 2D 픽셀 $(u, v)$를 지면에 고정된 **관성 절대 좌표계(World / Inertial Frame)**로 변환해야 합니다.

### ① 핀홀 카메라 모델 기반 정규화 시선 벡터(Bearing Vector) 생성
카메라 내부 파라미터 행렬(Intrinsic Matrix, $K$)의 초점 거리 $(f_x, f_y)$와 주점 $(c_x, c_y)$를 이용해 픽셀 좌표를 카메라 기준 3D 단위 방향 벡터($\mathbf{b}_c$)로 역투영합니다.

$$\mathbf{p}_{\text{norm}} = \begin{bmatrix} \frac{u - c_x}{f_x} \\ \frac{v - c_y}{f_y} \\ 1 \end{bmatrix}, \quad \mathbf{b}_c = \frac{\mathbf{p}_{\text{norm}}}{\|\mathbf{p}_{\text{norm}}\|}$$

* **초기 깊이($Z_0$) 근사:** 대상의 대략적인 실제 물리 크기($W_{\text{real}}$)를 알 경우, 바운딩 박스 픽셀 폭($w_{\text{px}}$)을 이용해 초기 깊이($Z_0 = f_x \cdot W_{\text{real}} / w_{\text{px}}$)를 초기화합니다.

### ② 좌표계 회전 변환 및 상대 속도 분리 (Ego-Motion Compensation)
내 기체의 IMU(자이로·가속도계)와 온보드 항법 필터(VIO)가 추정한 내 기체의 절대 위치($\mathbf{p}_{\text{self}}$), 절대 속도($\mathbf{v}_{\text{self}}$), 그리고 **기체 좌표계에서 절대 좌표계로 변환하는 3×3 회전 행렬($R_{\text{self}} \in SO(3)$)**을 결합합니다. (카메라와 기체 사이의 고정 장착 각도 회전 행렬은 $R_c^b$로 표기합니다.)

1. **절대 시선 벡터($\mathbf{b}_w$):** 내 기체가 롤(Roll)·피치(Pitch)·요(Yaw)로 급격히 기울어져도 지면 기준으로 대상이 어느 방향에 있는지 고정합니다.
   $$\mathbf{b}_w = R_{\text{self}} R_c^b \mathbf{b}_c$$
2. **절대 3D 위치 관측 모델:** 추정된 깊이 $d$를 곱해 절대 위치로 변환합니다.
   $$\mathbf{p}_{\text{target}} = \mathbf{p}_{\text{self}} + d \cdot \mathbf{b}_w$$
3. **타임스탬프 동기화 지연 보정 (Shutter-IMU Alignment):** 카메라 셔터 노출 시각($t_{\text{cam}}$)과 최신 IMU 시각($t_{\text{imu}}$) 사이에 $\delta t$만큼 차이가 날 경우, IMU 자이로 각속도($\boldsymbol{\omega}_{\text{self}}$)를 적분한 미소 회전 행렬 $\exp([\boldsymbol{\omega}_{\text{self}}\delta t]_\times)$를 곱해 셔터 순간의 정확한 자세로 되돌린 뒤 투영합니다.

> **📌 섹션 1 용어 각주**
> * **카메라 내부 파라미터 행렬 (Intrinsic Matrix, $K$):** 카메라 렌즈의 초점 거리($f_x, f_y$)와 이미지 센서 중심 주점($c_x, c_y$)을 담은 $3 \times 3$ 행렬로, 3D 공간의 점이 2D 픽셀로 맺히는 투영 비율을 결정합니다.
> * **특수 직교군 ($SO(3)$, Special Orthogonal Group):** 3차원 공간에서의 순수한 회전을 나타내는 $3 \times 3$ 직교 행렬들의 집합입니다. 행렬식($\det$)이 $+1$이며 역행렬이 전치행렬($R^{-1} = R^T$)과 같아 연산이 빠릅니다.
> * **반대칭 행렬 ($[\boldsymbol{\omega}]_\times$, Skew-Symmetric Matrix):** 3차원 벡터의 외적($\boldsymbol{\omega} \times \mathbf{v}$)을 행렬 곱셈($[\boldsymbol{\omega}]_\times \mathbf{v}$)으로 바꾸기 위해 만든 $3 \times 3$ 행렬입니다.

---

## 2. 불변 확장 칼만 필터 (InEKF, Invariant Extended Kalman Filter)

시속 100km로 급선회하는 기동체를 추적할 때 일반 EKF는 회전 각도 오차로 인해 야코비안 행렬이 왜곡되어 필터가 쉽게 발산합니다. **InEKF**는 리 군(Lie Group) 기하학을 도입해 **오차 동역학이 현재 기체의 위치나 자세와 무관하게 일정한(Invariant) 선형 형태를 유지**하도록 만듭니다.

### ① 상태 변수의 행렬 리 군($SE_2(3)$) 표현
대상(또는 기체)의 자세 회전 행렬 $R \in SO(3)$, 속도 $\mathbf{v} \in \mathbb{R}^3$, 위치 $\mathbf{p} \in \mathbb{R}^3$를 1차원 벡터로 나열하지 않고, 하나의 **$5 \times 5$ 확장 특수 유클리드 행렬($\mathcal{X}_t \in SE_2(3)$)**로 통합합니다.

$$\mathcal{X}_t = \begin{bmatrix} R_t & \mathbf{v}_t & \mathbf{p}_t \\ \mathbf{0}_{1\times 3} & 1 & 0 \\ \mathbf{0}_{1\times 3} & 0 & 1 \end{bmatrix} \in \mathbb{R}^{5\times 5}$$

### ② 우불변 오차(Right-Invariant Error) 정의 및 로그 선형성
일반 EKF는 오차를 단순 뺄셈($\mathbf{e} = \mathbf{x} - \hat{\mathbf{x}}$)으로 정의하지만, InEKF는 행렬 곱셈 기반의 **우불변 오차($\eta_t^r$)**를 정의하고 지수 사상(Exponential Map)을 통해 9차원 오차 벡터 $\boldsymbol{\xi}_t = [\delta \boldsymbol{\phi}^T, \delta \mathbf{v}^T, \delta \mathbf{p}^T]^T \in \mathbb{R}^9$로 매핑합니다.

$$\eta_t^r = \hat{\mathcal{X}}_t \mathcal{X}_t^{-1} = \exp_{\mathfrak{se}_2(3)}(\boldsymbol{\xi}_t) \approx I_5 + \boldsymbol{\xi}_t^\wedge$$

* **핵심 수학적 이점 (State-Independent Jacobian):** 이 오차 정의를 미분하면 오차 전파 방정식 $\dot{\boldsymbol{\xi}}_t = A_t \boldsymbol{\xi}_t + \mathbf{w}_t$의 상태 전이 행렬 $A_t$가 **추정 상태($\hat{R}_t, \hat{\mathbf{v}}_t, \hat{\mathbf{p}}_t$)에 전혀 의존하지 않는 상수 형태의 희소 행렬**로 고정됩니다.
  $$A = \begin{bmatrix} \mathbf{0}_{3\times 3} & \mathbf{0}_{3\times 3} & \mathbf{0}_{3\times 3} \\ [\mathbf{g}]_\times & \mathbf{0}_{3\times 3} & \mathbf{0}_{3\times 3} \\ \mathbf{0}_{3\times 3} & I_{3\times 3} & \mathbf{0}_{3\times 3} \end{bmatrix}$$
  *(여기서 $\mathbf{g} = [0, 0, -9.81]^T$는 중력 가속도 벡터입니다.)*
* 그 결과 매 프레임 복잡한 편미분 야코비안을 새로 계산할 필요가 없으며, 초기 자세나 위치가 크게 틀어진 상태에서도 수십 밀리초 만에 실제 궤적으로 정확하게 수렴합니다.

### ③ Bearing-Only(방위각 전용) 관측 모델과 거리 수렴 원리
단일 카메라가 대상의 실제 크기를 모르는 상태라도, 관측 모델 $h(\mathcal{X}_t)$를 **정규화 시선 벡터 잔차**로 정의하면 InEKF가 시차(Parallax)를 이용해 거리($\mathbf{p}_t$)와 속도($\mathbf{v}_t$)를 동시에 수렴시킵니다.

$$\mathbf{z}_t = \frac{\mathbf{p}_t - \mathbf{p}_{\text{self}, t}}{\|\mathbf{p}_t - \mathbf{p}_{\text{self}, t}\|} = \mathbf{b}_{w, t} + \boldsymbol{\nu}_t$$

관측 야코비안 $H_t$는 시선 벡터 $\mathbf{b}_w$에 수직인 평면으로의 투영 행렬($I_3 - \mathbf{b}_w \mathbf{b}_w^T$)을 거리 $d = \|\mathbf{p}_t - \mathbf{p}_{\text{self}, t}\|$로 나눈 형태로 도출되며, 내 기체가 가속·선회할 때마다 시선각 변화율로부터 거리 불확실성($P$)이 급격히 줄어듭니다.

> **📌 섹션 2 용어 각주**
> * **리 군 (Lie Group, $SE_2(3)$) & 리 대수 (Lie Algebra, $\mathfrak{se}_2(3)$):** 3차원 회전과 이동처럼 곡선 공간(다양체) 위에서 연속적으로 변하는 변환 행렬들의 집합을 '리 군'이라 하며, 이를 1차원 벡터 공간(접공간)으로 펼쳐서 선형 덧셈·미분이 가능하게 만든 공간을 '리 대수'라고 합니다.
> * **지수 사상 (Exponential Map, $\exp$) & 로그 사상 (Logarithm Map, $\log$):** 리 대수(9차원 오차 벡터 $\boldsymbol{\xi}$)를 리 군($5 \times 5$ 변환 행렬)으로 말아 올리는 연산이 지수 사상이고, 반대로 행렬 오차를 9차원 벡터로 펼치는 연산이 로그 사상입니다.
> * **시차 (Parallax):** 관측자(내 기체)가 위치를 이동함에 따라, 배경 대비 목표물이 보이는 시선 방향 각도가 변하는 현상으로, 단일 카메라로 3차원 거리를 역산하는 핵심 물리 원리입니다.

---

## 3. KalmanNet: 물리 모델 + 순환신경망(GRU) 하이브리드 추정기

고속 이동체가 급선회하거나 공기 저항·돌풍 같은 비선형 외력을 받으면, 등속/등가속 물리 모델의 프로세스 노이즈($Q$)와 센서 노이즈($R$)가 시시각각 변합니다. **KalmanNet**은 InEKF의 물리 방정식은 그대로 유지하면서 **가장 민감한 칼만 이득($K_t$) 계산만 초경량 순환신경망(GRU)으로 대체**합니다.

### ① KalmanNet의 4대 특징 입력 (Feature Inputs)
신경망이 현재 물리 모델의 오차 상태를 파악할 수 있도록, 매 스텝 다음 4가지 통계적 잔차 특징을 추출해 GRU에 입력합니다.
1. **관측 잔차 ($\Delta \tilde{\mathbf{y}}_t = \mathbf{z}_t - \hat{\mathbf{z}}_{t|t-1}$):** 현재 센서 측정값과 물리 모델 예측값의 차이
2. **관측 변화량 ($\Delta \mathbf{y}_t = \mathbf{z}_t - \mathbf{z}_{t-1}$):** 직전 프레임 대비 센서 측정값 자체의 급변 정도
3. **상태 보정 증분 ($\Delta \hat{\mathbf{x}}_{t-1} = \hat{\mathbf{x}}_{t-1|t-1} - \hat{\mathbf{x}}_{t-1|t-2}$):** 직전 스텝에서 칼만 필터가 상태를 얼마나 크게 수정했는지의 크기
4. **상태 전이 변화량 ($\Delta \tilde{\mathbf{x}}_{t-1} = \hat{\mathbf{x}}_{t-1|t-1} - \hat{\mathbf{x}}_{t-2|t-2}$):** 기체의 실제 속도·가속도 변화 추이

### ② GRU 내부 상태 기억과 칼만 이득($K_t$) 출력
* **잠재 상태(Hidden State, $\mathbf{h}_t$)의 역할:** 일반 칼만 필터에서 오차 공분산 행렬 $P_t$가 담당하던 "과거 오차의 누적 기억"을 **GRU의 은닉 상태 벡터 $\mathbf{h}_t$가 대신 학습하여 기억**합니다.
* **동적 가중치 조절:** 물체가 직진할 때는 $K_t$를 낮춰 YOLO 바운딩 박스 떨림(Jitter)을 부드럽게 걸러내고, 물체가 급선회해 $\Delta \tilde{\mathbf{y}}_t$가 급증하는 순간 $K_t$를 즉시 키워 센서 관측값을 90% 이상 빠르게 추종합니다. 또한 무거운 역행렬 연산($(H P H^T + R)^{-1}$)을 제거해 엣지 CPU/NPU에서도 수 밀리초 내에 실행됩니다.

---

## 4. 처리 지연 시간(Latency) 보상 선행 예측 알고리즘

카메라 셔터 노출부터 YOLO26 추론, 추적기를 거쳐 제어기에 도달하기까지 총 $\Delta t_{\text{latency}}$(예: `30~50ms`)의 지연이 발생합니다. 시속 100km($27.78\text{ m/s}$) 이동체는 `40ms` 동안 이미 `1.11m`를 앞서 나가므로, 추정된 현재 상태에 **등선회율(CTRV) 또는 등가속(CA) 운동 방정식**을 적분해 미래 좌표를 산출합니다.

$$\hat{\mathbf{p}}_{\text{future}}(t + \Delta t_{\text{latency}}) = \hat{\mathbf{p}}_{t|t} + \hat{\mathbf{v}}_{t|t} \Delta t_{\text{latency}} + \frac{1}{2} \hat{\mathbf{a}}_{t|t} (\Delta t_{\text{latency}})^2$$

> **📌 섹션 3 & 4 용어 각주**
> * **GRU (Gated Recurrent Unit):** 시계열 데이터의 장기·단기 패턴을 기억하기 위해 업데이트 게이트(Update Gate)와 리셋 게이트(Reset Gate)를 사용하는 경량 순환신경망 구조로, LSTM보다 파라미터 수가 적어 엣지 AI 실시간 연산에 적합합니다.
> * **혁신 / 잔차 (Innovation / Residual, $\Delta \tilde{\mathbf{y}}_t$):** 필터가 물리 법칙으로 예측한 값과 실제 센서로 들어온 측정값 사이의 차이를 뜻하며, 이 값이 클수록 현재 예측 모델에 예상치 못한 기동(급선회 등)이 발생했음을 의미합니다.

---

## 5. [모듈 3 구현 코드] 리 군($SE_2(3)$) InEKF + Bearing-Only 거리 수렴 + KalmanNet 골격 (Python)

NumPy 기반의 정식 **리 군($SE_2(3)$) 불변 확장 칼만 필터(InEKF)**와 **PyTorch 기반 KalmanNet 칼만 이득 예측기**의 핵심 구현 코드입니다.

```python
import numpy as np
from scipy.linalg import expm

# ==============================================================================
# 1. 리 군(Lie Group) SE_2(3) 유틸리티 함수 (지수 사상 & 반대칭 행렬)
# ==============================================================================
def skew(v: np.ndarray) -> np.ndarray:
    """3차원 벡터 -> 3x3 반대칭 행렬 [v]_x 변환"""
    return np.array([
        [0.0, -v[2], v[1]],
        [v[2], 0.0, -v[0]],
        [-v[1], v[0], 0.0]
    ])

def exp_se23(xi: np.ndarray) -> np.ndarray:
    """9차원 리 대수 오차 벡터 xi = [d_phi, dv, dp] -> 5x5 SE_2(3) 행렬 지수 사상"""
    xi_hat = np.zeros((5, 5))
    xi_hat[:3, :3] = skew(xi[:3])  # 회전 성분
    xi_hat[:3, 3] = xi[3:6]        # 속도 성분
    xi_hat[:3, 4] = xi[6:9]        # 위치 성분
    return expm(xi_hat)


# ==============================================================================
# 2. 불변 확장 칼만 필터 (Right-Invariant EKF on SE_2(3))
# ==============================================================================
class TargetInEKF:
    """
    단일 카메라 시선 벡터(Bearing) + 초기 깊이 + 자기운동 보상을 결합하여
    3차원 위치(p), 속도(v), 진행 자세(R) 및 지연 보상 미래 좌표를 추정하는 InEKF
    """
    def __init__(self, fx=600.0, fy=600.0, cx=320.0, cy=240.0, target_real_width=0.45):
        self.fx, self.fy = fx, fy
        self.cx, self.cy = cx, cy
        self.W_real = target_real_width

        # 5x5 SE_2(3) 상태 행렬 초기화 [R, v, p; 0, 1, 0; 0, 0, 1]
        self.X = np.eye(5)
        # 9x9 우불변 오차 공분산 행렬 P (회전 3, 속도 3, 위치 3)
        self.P = np.diag([0.1, 0.1, 0.1, 5.0, 5.0, 5.0, 2.0, 2.0, 2.0])
        # 상태 독립적 프로세스 노이즈 공분산 Q
        self.Q = np.diag([0.05, 0.05, 0.05, 1.5, 1.5, 1.5, 0.2, 0.2, 0.2])
        self.initialized = False

    def pixel_to_world_bearing_and_depth(self, uv, w_px, self_rot_world):
        """픽셀 좌표 -> 카메라 정규화 시선 벡터 -> 절대 좌표계 시선 벡터(b_w) 및 초기 깊이"""
        u, v = uv
        p_norm = np.array([(u - self.cx) / self.fx, (v - self.cy) / self.fy, 1.0])
        b_cam = p_norm / np.linalg.norm(p_norm)
        b_world = self_rot_world @ b_cam
        est_depth = (self.fx * self.W_real) / max(w_px, 1.0)
        return b_world, est_depth

    def predict(self, dt: float):
        """1단계: SE_2(3) 상태 전파 및 상태 독립적(State-Independent) 공분산 예측"""
        R = self.X[:3, :3]
        v = self.X[:3, 3]
        p = self.X[:3, 4]

        # 등속 물리 모델 전파 (필요시 추정 가속도 항 추가)
        p_pred = p + v * dt
        v_pred = v
        R_pred = R

        self.X[:3, :3] = R_pred
        self.X[:3, 3] = v_pred
        self.X[:3, 4] = p_pred

        # InEKF의 핵심: 상태(R, v, p)에 의존하지 않는 고정 선형 오차 전이 행렬 A
        A = np.zeros((9, 9))
        A[6:9, 3:6] = np.eye(3)  # dp_dot = dv
        Phi = np.eye(9) + A * dt

        self.P = Phi @ self.P @ Phi.T + self.Q * dt

    def update(self, uv, w_px, self_pos_world, self_rot_world, dt=0.02, latency_sec=0.035):
        """2단계: Bearing-Only 시선 벡터 + 깊이 관측 보정 및 지연 보상 선행 예측"""
        b_world, est_depth = self.pixel_to_world_bearing_and_depth(uv, w_px, self_rot_world)
        z_pos_world = self_pos_world + est_depth * b_world

        if not self.initialized:
            self.X[:3, 4] = z_pos_world
            self.initialized = True
            return z_pos_world, np.zeros(3)

        self.predict(dt)

        p_pred = self.X[:3, 4]
        rel_p = p_pred - self_pos_world
        dist = max(np.linalg.norm(rel_p), 1e-3)
        b_pred = rel_p / dist

        # 관측 잔차 (시선 단위 벡터 오차 3차원 + 깊이 보조 오차 1차원 = 4차원)
        res_bearing = b_world - b_pred
        res_depth = np.array([est_depth - dist])
        innovation = np.concatenate([res_bearing, res_depth])

        # 우불변 관측 야코비안 H (4 x 9): 시선 직교 투영 행렬 활용
        proj_perp = (np.eye(3) - np.outer(b_pred, b_pred)) / dist
        H = np.zeros((4, 9))
        H[:3, 6:9] = proj_perp
        H[3, 6:9] = b_pred

        # 관측 노이즈 R_cov (시선 각도 오차는 작고, 단일 카메라 깊이 오차는 크게 설정)
        R_cov = np.diag([0.005, 0.005, 0.005, max(0.5, 0.15 * dist)])

        S = H @ self.P @ H.T + R_cov
        K = self.P @ H.T @ np.linalg.inv(S)

        # 리 대수 오차 벡터 xi 계산 후 지수 사상(exp_se23)으로 상태 행렬 X 갱신
        xi = K @ innovation
        self.X = exp_se23(xi) @ self.X
        self.P = (np.eye(9) - K @ H) @ self.P

        # 3단계: 카메라~추론 지연 시간(latency_sec)만큼 미래 위치 선행 예측
        est_pos = self.X[:3, 4]
        est_vel = self.X[:3, 3]
        future_pos = est_pos + est_vel * latency_sec
        return future_pos, est_vel


# ==============================================================================
# 3. KalmanNet 경량 신경망 칼만 이득(Kalman Gain) 예측기 구조 (PyTorch)
# ==============================================================================
try:
    import torch
    import torch.nn as nn

    class KalmanNetGainEstimator(nn.Module):
        """
        급선회/돌풍 시 InEKF의 칼만 이득(K)을 실시간 동적 보정하는 초경량 GRU 신경망
        입력: [관측 잔차(4), 관측 변화량(4), 직전 상태 보정 증분(9)] = 17차원
        출력: 9 x 4 = 36차원 칼만 이득 행렬 K
        """
        def __init__(self, state_dim=9, obs_dim=4, hidden_dim=64):
            super().__init__()
            self.state_dim = state_dim
            self.obs_dim = obs_dim
            in_dim = obs_dim * 2 + state_dim

            self.fc_in = nn.Linear(in_dim, hidden_dim)
            self.gru = nn.GRUCell(hidden_dim, hidden_dim)
            self.fc_out = nn.Linear(hidden_dim, state_dim * obs_dim)
            self.h = None

        def reset_hidden(self, batch_size=1, device="cpu"):
            self.h = torch.zeros(batch_size, self.gru.hidden_size, device=device)

        def forward(self, innovation, delta_obs, prev_dx):
            if self.h is None:
                self.reset_hidden(innovation.size(0), innovation.device)
            feat = torch.cat([innovation, delta_obs, prev_dx], dim=-1)
            emb = torch.relu(self.fc_in(feat))
            self.h = self.gru(emb, self.h)
            K_flat = self.fc_out(self.h)
            return K_flat.view(-1, self.state_dim, self.obs_dim)
except ImportError:
    pass


# --- 동작 검증 시뮬레이션 ---
if __name__ == "__main__":
    inekf = TargetInEKF()
    yaw = np.deg2rad(15.0)
    R_self = np.array([
        [np.cos(yaw), -np.sin(yaw), 0.0],
        [np.sin(yaw),  np.cos(yaw), 0.0],
        [0.0,          0.0,         1.0]
    ])

    for step in range(5):
        self_pos = np.array([step * 0.3, 0.0, 10.0])
        uv = np.array([340.0 + step * 8.0, 235.0])
        w_px = 45.0 + step * 1.2

        future_p, est_v = inekf.update(uv, w_px, self_pos, R_self, dt=0.02, latency_sec=0.035)
        print(f"[Step {step+1}] 지연보상 3D 미래위치: {np.round(future_p, 2)} m | 추정속도: {np.round(est_v, 2)} m/s")
```

> **📌 섹션 5 용어 각주**
> * **직교 투영 행렬 ($I_3 - \mathbf{b}\mathbf{b}^T$):** 3차원 벡터에서 시선 방향($\mathbf{b}$) 성분을 제거하고, 시선에 수직인 2차원 접평면 방향의 오차 성분만 남겨주는 기하학 행렬입니다.
> * **희소 행렬 (Sparse Matrix):** 행렬의 원소 대부분이 `0`으로 채워져 있는 행렬로, 불필요한 곱셈 연산을 건너뛸 수 있어 임베디드 프로세서에서 매우 빠르게 계산됩니다.
