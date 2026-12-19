# [심화 기술 명세 v2] 모듈 1 (YOLO26) 및 모듈 2 (OC-SORT + GMC) 논문 기반 심화 원리와 전체 구현

본 문서는 고속 이동체 자율 인식·추적 파이프라인의 전반부인 **모듈 1(YOLO26 종단간 객체 인식)**과 **모듈 2(OC-SORT + GMC 다중 객체 추적)**에 대해, **논문 기반의 아키텍처 세부 모듈(C3k2, SPPF+Shortcut, C2PSA, MuSGD, 8차원 칼만 상태 공간, Mahalanobis 거리 및 비용 행렬 결합 공식)**까지 모두 확장하여 정리한 심화 기술 명세서입니다.

---

# [모듈 1] 시각 인식: YOLO26 논문 기반 아키텍처 및 추론 알고리즘 심화

YOLO26은 기존 YOLO 시리즈(YOLOv8~v11)의 엣지 배포 병목이었던 **후처리(NMS)**와 **분포 손실(DFL)**을 완전히 제거하면서도, 소형 객체 탐지율과 학습 수렴 속도를 끌어올린 최신 실시간 비전 AI 모델입니다.

## 1. 기존 YOLO의 한계 vs YOLO26의 4대 핵심 개선점

| 개선 영역 | 기존 YOLO (v8 / v11 등)의 한계 | YOLO26 논문 기반 해결 알고리즘 |
| :--- | :--- | :--- |
| **후처리 병목** | 수천 개 중복 박스를 지우는 **NMS** 필수 (객체 수에 따라 지연 시간 들쭉날쭉, 엣지 NPU 변환 난해) | **이중 헤드(Dual-Head) + 일대일 추론:** 추론 시 NMS 없이 고정된 상위 300개(Top-K)만 출력하여 결정론적 지연 시간 확보 |
| **회귀 연산 부담** | 박스 테두리 1개당 16개 확률 분포를 예측해 적분하는 **DFL(Distribution Focal Loss)** 사용 | **DFL 완전 제거:** 4개 좌표 $(l, t, r, b)$를 스칼라 값으로 직접 회귀하여 CPU 속도 최대 43% 향상 및 INT8 양자화 안정성 확보 |
| **일대일 학습 불안정** | 일대일 매칭만 쓰면 학습 초기 정답 신호가 너무 적어 수렴이 느리고 정확도 하락 | **ProgLoss (Progressive Loss Balancing):** 학습 초반엔 일대다(80%)로 배우고 후반엔 일대일(80%)로 가중치를 점진 이동 |
| **소형 객체 누락** | $8 \times 8$ 픽셀 미만 초소형 객체는 격자 1칸보다 작아 레이블 할당에서 탈락 | **STAL (Small-Target-Aware Label Assignment):** $8 \times 8$ 미만 객체에 최소 4개 앵커 포인트를 강제 할당 |

> **📌 섹션 1 용어 각주**
> * **NMS (Non-Maximum Suppression, 비최댓값 억제):** 하나의 객체에 대해 여러 개의 겹치는 바운딩 박스가 예측되었을 때, 가장 점수가 높은 박스만 남기고 나머지 겹치는 박스들을 반복문으로 지우는 후처리 알고리즘입니다.
> * **DFL (Distribution Focal Loss):** 바운딩 박스 테두리의 정확한 좌표를 하나의 숫자로 찍지 않고, 0~15까지 16개 구간의 확률 분포로 예측한 뒤 기댓값을 계산하는 손실 함수입니다.
> * **INT8 양자화 (Quantization):** 딥러닝 모델의 32비트 부동소수점(FP32) 가중치를 8비트 정수(INT8)로 압축 변환하여, 엣지 AI 칩(NPU)에서 메모리 사용량을 줄이고 추론 속도를 대폭 높이는 경량화 기법입니다.

---

## 2. 신경망 내부 구조 심화: Backbone(C3k2) · Neck(SPPF+Shortcut, C2PSA) · Head

YOLO26이 NMS 없이도 객체당 단 1개의 정확한 박스를 골라낼 수 있는 비결은 **공간적 위치 민감도(Position Sensitivity)를 극대화한 3단 신경망 구조**에 있습니다.

### ① Backbone: C3k2 블록 기반 계층적 특징 추출
* 입력 이미지($640 \times 640 \times 3$)를 합성곱(Conv)과 **C3k2 블록**을 교차 통과시켜 $80 \times 80$(소형), $40 \times 40$(중형), $20 \times 20$(대형)의 세 가지 해상도 특징 맵을 생성합니다.
* **C3k2 구조 원리:** 입력 채널을 둘로 나눈 뒤, 한쪽은 연산 없이 그대로 통과시키고 다른 한쪽만 작은 $3 \times 3$ 커널(Kernel)을 계층적으로 통과시킨 후 다시 합칩니다(CSPNet 구조의 경량화 진화형). 이를 통해 연산량(FLOPs)을 크게 줄이면서도 고해상도 엣지 특징을 보존합니다.

### ② Neck: SPPF + Residual Shortcut 및 C2PSA 어텐션
* **SPPF + Shortcut:** 다양한 크기의 맥스 풀링(Max-Pooling)을 직렬로 연결해 다중 스케일 수용 영역을 확보하면서, **입력 특징을 출력에 직접 더하는 잔차 연결(Residual Shortcut)**을 추가해 소형 객체의 미세 특징 소실을 차단합니다.
* **C2PSA (Position Sensitive Attention):** 특징 맵의 각 픽셀 위치가 주변 픽셀과 맺는 전역적 공간 관계를 자기 주의(Self-Attention) 메커니즘으로 계산합니다. 이는 겹쳐 있거나 빠르게 움직이는 객체의 중심점을 명확히 부각시켜, 추후 일대일 헤드가 단 1개의 승자 격자를 고를 때 결정적인 단서를 제공합니다.

### ③ Head: DFL 제거 및 앵커 프리(Anchor-Free) 직접 좌표 회귀
* 기존 모델의 $4 \times 16 = 64$채널 확률 분포 연산을 삭제하고, 각 격자 중심 $(c_x, c_y)$에서 상하좌우 테두리까지의 거리 $(l, t, r, b)$를 4개의 실수 값으로 직접 회귀(Direct Regression)합니다.
  $$x_{\min} = c_x - l, \quad y_{\min} = c_y - t, \quad x_{\max} = c_x + r, \quad y_{\max} = c_y + b$$

> **📌 섹션 2 용어 각주**
> * **수용 영역 (Receptive Field):** 신경망의 특정 뉴런(특징 맵의 한 픽셀)이 원본 입력 이미지에서 한 번에 바라볼 수 있는 영역의 크기를 의미합니다.
> * **잔차 연결 (Residual Shortcut):** 신경망 층을 거치며 정보가 희석되는 것을 막기 위해, 층을 통과하기 전의 원본 입력 데이터를 출력 데이터에 그대로 덧셈(`Output = F(x) + x`)으로 연결해 주는 구조입니다.
> * **자기 주의 (Self-Attention, C2PSA):** 이미지 내의 모든 픽셀 위치 간 유사도와 상관관계를 계산하여, 배경 노이즈는 억제하고 중요한 객체 영역에 높은 가중치를 부여하는 연산 메커니즘입니다.

---

## 3. 학습 알고리즘 심화: ProgLoss · STAL · MuSGD 옵티마이저

### ① ProgLoss (Progressive Loss Balancing) & 헝가리안 일대일 매칭
이중 헤드(Dual-Head) 구조에서 **일대다 헤드($\mathcal{L}_{\text{o2m}}$)**는 주변 격자 여러 개에 정답을 할당해 특징 학습을 돕고, **일대일 헤드($\mathcal{L}_{\text{o2o}}$)**는 1등 격자 단 1개만 정답으로 인정해 중복 박스를 억제합니다.

* **정렬 지표 (Task Alignment Metric, $t$):** 분류 확률($s$)과 박스 겹침 정도($u = \text{IoU}$)를 결합해 각 격자의 우수성을 평가합니다.
  $$t = s^\alpha \times u^\beta$$
* **이분 매칭 (Bipartite Matching):** 일대일 헤드는 정답 객체 $M$개와 예측 격자 $8,400$개 사이에서 전체 정렬 지표 합이 최대가 되도록 **1:1 헝가리안 매칭**을 수행하여, 객체당 오직 1개의 격자만 양성(Positive) 레이블을 부여합니다.
* **동적 가중치 스케줄링 (ProgLoss):** 학습 에포크($e$)가 진행됨에 따라 가중치 $\lambda(e)$를 $0.2$에서 $0.8$로 점진적으로 키웁니다.
  $$\mathcal{L}_{\text{total}}(e) = \bigl(1 - \lambda(e)\bigr) \cdot \mathcal{L}_{\text{one-to-many}} + \lambda(e) \cdot \mathcal{L}_{\text{one-to-one}}$$

### ② STAL (Small-Target-Aware Label Assignment)
* $8 \times 8$ 픽셀 미만의 초소형 이동체는 격자 1칸($8 \times 8$ 픽셀 단위)보다 작아 기존 방식으로는 격자 중심점이 박스 안에 들어가지 못해 정답 할당에서 탈락합니다.
* STAL은 `width < 8px` 또는 `height < 8px`인 객체가 감지되면, 객체 중심점과 유클리드 거리가 가장 가까운 **최소 4개의 격자 앵커 포인트를 탐색 반경을 넓혀 강제로 양성(Positive) 샘플로 할당**합니다.

### ③ MuSGD 옵티마이저 (뉴턴-슐츠 직교화 기반 하이브리드 최적화)
* 대규모 언어 모델(LLM) 학습에서 검증된 **Muon** 옵티마이저와 **SGD**를 결합했습니다.
* 2차원 합성곱 가중치 행렬의 모멘텀 기울기($G_t$)에 대해 **뉴턴-슐츠 반복(Newton-Schulz Iteration)**을 5회 내외로 수행하여 직교 행렬($O_t$)로 변환합니다.
  $$X_0 = \frac{G_t}{\|G_t\|_F}, \quad X_{k+1} = a X_k + b (X_k X_k^T) X_k + c (X_k X_k^T)^2 X_k$$
* 이를 통해 특정 방향의 가중치만 비대해지는 현상(특이값 쏠림)을 방지하고, 모든 특징 채널이 균등하고 빠르게 수렴하도록 만듭니다.

> **📌 섹션 3 용어 각주**
> * **이분 매칭 (Bipartite Matching):** 서로 다른 두 집합(정답 박스 집합 vs 예측 격자 집합)의 원소들을 중복 없이 1:1로 짝지어 전체 점수가 최적이 되게 연결하는 그래프 알고리즘입니다.
> * **프로베니우스 노름 (Frobenius Norm, $\|G\|_F$):** 행렬 내부의 모든 원소를 각각 제곱해 모두 더한 뒤 제곱근을 취한 값으로, 행렬 전체의 크기를 나타내는 척도입니다.
> * **뉴턴-슐츠 반복 (Newton-Schulz Iteration):** 행렬의 역제곱근이나 직교 행렬을 구할 때 복잡한 특이값 분해(SVD) 대신 GPU 친화적인 단순 행렬 곱셈만을 반복해 고속으로 근사하는 수치해석 알고리즘입니다.

---

## 4. [모듈 1 구현 코드] NMS-Free 후처리 및 ProgLoss + STAL + MuSGD 핵심 로직

### ① 추론 단계: NMS 없는 Top-K 후처리 (NumPy)

```python
import numpy as np

def yolo26_postprocess(raw_output: np.ndarray, conf_thres: float = 0.35, top_k: int = 300):
    """
    YOLO26 ONNX/TensorRT 모델의 순수 출력 텐서에서 최종 객체를 추출하는 알고리즘
    :param raw_output: shape (1, 4 + num_classes, 8400) 형태의 신경망 출력 텐서
    :param conf_thres: 최종 객체로 인정할 최소 신뢰도 임계값
    :param top_k: 일대일 헤드에서 1차로 추출할 최대 후보 수 (YOLO26 표준: 300)
    :return: [x_center, y_center, width, height, score, class_id] 배열
    """
    preds = np.squeeze(raw_output, axis=0).T
    boxes = preds[:, :4]          # [cx, cy, w, h]
    class_scores = preds[:, 4:]   # [num_classes]

    class_ids = np.argmax(class_scores, axis=1)
    max_scores = np.max(class_scores, axis=1)

    # [핵심: NMS 대체] 전체 8,400개 중 점수가 가장 높은 상위 top_k(300)개 인덱스만 O(N) 복잡도로 추출
    if len(max_scores) > top_k:
        top_indices = np.argpartition(max_scores, -top_k)[-top_k:]
    else:
        top_indices = np.arange(len(max_scores))

    top_boxes = boxes[top_indices]
    top_scores = max_scores[top_indices]
    top_class_ids = class_ids[top_indices]

    valid_mask = top_scores >= conf_thres
    final_boxes = top_boxes[valid_mask]
    final_scores = top_scores[valid_mask]
    final_classes = top_class_ids[valid_mask]

    order = np.argsort(final_scores)[::-1]
    return np.column_stack((final_boxes[order], final_scores[order], final_classes[order]))
```

### ② 학습 단계: STAL 소형 객체 강제 할당, ProgLoss 및 뉴턴-슐츠 직교화 (PyTorch)

```python
import torch
import torch.nn as nn

def newton_schulz_orthogonalize(G: torch.Tensor, steps: int = 5) -> torch.Tensor:
    """
    MuSGD 옵티마이저의 핵심: 2D 기울기 행렬을 뉴턴-슐츠 반복으로 직교화하여 수렴 가속
    """
    assert G.ndim == 2
    a, b, c = (3.4445, -4.7750, 2.0315)
    X = G.bfloat16()
    X /= (X.norm() + 1e-7)
    if G.size(0) > G.size(1):
        X = X.T
    for _ in range(steps):
        A = X @ X.T
        B = b * A + c * (A @ A)
        X = a * X + B @ X
    if G.size(0) > G.size(1):
        X = X.T
    return X.to(G.dtype)


class YOLO26TrainingLoss(nn.Module):
    def __init__(self, total_epochs=300, alpha=0.5, beta=6.0):
        super().__init__()
        self.total_epochs = total_epochs
        self.alpha = alpha
        self.beta = beta

    def compute_stal_assignment(self, pred_scores, pred_boxes, gt_boxes, gt_labels, anchor_points, topk=10):
        """STAL (Small-Target-Aware Label Assignment) 핵심 알고리즘"""
        num_gt = gt_boxes.shape[0]
        gt_w = gt_boxes[:, 2] - gt_boxes[:, 0]
        gt_h = gt_boxes[:, 3] - gt_boxes[:, 1]
        is_small_target = (gt_w < 8.0) | (gt_h < 8.0)

        ap = anchor_points.unsqueeze(0)
        gt = gt_boxes.unsqueeze(1)
        in_box_mask = (
            (ap[..., 0] >= gt[..., 0]) & (ap[..., 0] <= gt[..., 2]) &
            (ap[..., 1] >= gt[..., 1]) & (ap[..., 1] <= gt[..., 3])
        )

        # 8x8 미만 소형 객체는 중심점 거리가 가장 가까운 최소 4개 앵커 강제 할당
        gt_centers = torch.stack([
            (gt_boxes[:, 0] + gt_boxes[:, 2]) / 2,
            (gt_boxes[:, 1] + gt_boxes[:, 3]) / 2
        ], dim=-1)
        dists = torch.cdist(gt_centers, anchor_points)

        for i in range(num_gt):
            if is_small_target[i] and in_box_mask[i].sum() < 4:
                _, nearest_4_idx = torch.topk(dists[i], k=4, largest=False)
                in_box_mask[i, nearest_4_idx] = True

        ious = self._box_iou(gt_boxes, pred_boxes)
        cls_probs = pred_scores.sigmoid()[:, gt_labels].T
        align_metric = (cls_probs ** self.alpha) * (ious ** self.beta) * in_box_mask.float()

        _, o2m_idx = torch.topk(align_metric, k=topk, dim=-1)
        _, o2o_idx = torch.topk(align_metric, k=1, dim=-1)
        return o2m_idx, o2o_idx, align_metric

    def forward(self, current_epoch, loss_o2m, loss_o2o):
        """ProgLoss: 학습 초반(0.2) -> 학습 후반(0.8)으로 일대일 헤드 비중 점진 확대"""
        progress = min(current_epoch / self.total_epochs, 1.0)
        lambda_weight = 0.2 + 0.6 * progress
        return (1.0 - lambda_weight) * loss_o2m + lambda_weight * loss_o2o

    def _box_iou(self, box1, box2):
        area1 = (box1[:, 2] - box1[:, 0]) * (box1[:, 3] - box1[:, 1])
        area2 = (box2[:, 2] - box2[:, 0]) * (box2[:, 3] - box2[:, 1])
        lt = torch.max(box1[:, None, :2], box2[:, :2])
        rb = torch.min(box1[:, None, 2:], box2[:, 2:])
        wh = (rb - lt).clamp(min=0)
        inter = wh[:, :, 0] * wh[:, :, 1]
        return inter / (area1[:, None] + area2 - inter + 1e-7)
```

---
---

# [모듈 2] 다중 객체 추적: OC-SORT + GMC 상세 알고리즘 심화

YOLO26이 매 프레임 찾아낸 바운딩 박스들을 시간축으로 이어 고유 ID를 부여하고, 카메라 자체의 흔들림과 장애물 가림 현상을 극복하는 알고리즘입니다.

## 1. GMC (전역 움직임 보정) 및 8차원 칼만 필터 상태 공간

카메라가 달린 기체가 급선회하거나 진동하면 화면 속 배경과 추적 대상이 통째로 움직입니다. GMC는 **카메라가 돌아간 만큼의 이동량을 먼저 빼주는 알고리즘**입니다.

### ① GMC 아핀 변환 행렬 추정 및 상태 벡터 보정
1. **배경 특징점 추출 (객체 마스킹 필수):** 이전 프레임($t-1$)과 현재 프레임($t$)에서 Shi-Tomasi 코너를 추출하되, **YOLO26이 탐지한 객체 바운딩 박스 내부 영역은 마스크(Mask)로 가려** 움직이는 물체의 특징점이 배경 움직임 계산을 오염시키지 않도록 합니다.
2. **광학 흐름 + RANSAC 추정:** 루카스-카나데(Lucas-Kanade) 광학 흐름으로 특징점 이동을 추적한 뒤 RANSAC으로 이상치를 제거해 $2 \times 3$ 아핀 변환 행렬 $M_t = [A_t \mid T_t]$를 구합니다.
   $$M_t = \begin{bmatrix} s\cos\theta & -s\sin\theta & t_x \\ s\sin\theta & s\cos\theta & t_y \end{bmatrix}$$
3. **8차원 칼만 상태 벡터($\mathbf{x}$) 및 오차 공분산($P$) 동시 변환:**
   OC-SORT 내부의 표준 칼만 필터는 8차원 상태 벡터 $\mathbf{x} = [u, v, a, h, \dot{u}, \dot{v}, \dot{a}, \dot{h}]^T$ (중심 좌표, 종횡비, 높이 및 각각의 변화율)를 사용합니다. 카메라가 회전하면 위치뿐만 아니라 속도 벡터와 오차 공분산 타원의 방향도 함께 돌아가므로 다음 수식으로 함께 회전시킵니다:
   $$\tilde{\mathbf{x}}_{t|t-1} = \tilde{M}_t \mathbf{x}_{t|t-1} + \tilde{T}_t, \quad \tilde{P}_{t|t-1} = \tilde{M}_t P_{t|t-1} \tilde{M}_t^T$$
   *(여기서 $\tilde{M}_t$는 회전·스케일 행렬 $A_t$를 8차원 블록 대각 행렬로 확장한 행렬입니다.)*

> **📌 섹션 1 용어 각주**
> * **광학 흐름 (Optical Flow):** 연속된 두 영상 프레임 사이에서 픽셀이나 특징점이 어느 방향으로 얼마나 이동했는지를 나타내는 2D 속도 벡터장입니다.
> * **아핀 변환 행렬 (Affine Matrix):** 이미지의 평행 이동, 회전, 크기 조절을 한 번의 행렬 곱셈으로 표현할 수 있게 만든 기하학 변환 행렬입니다.
> * **RANSAC (Random Sample Consensus):** 데이터 속에 섞인 엉뚱한 오차(이상치, 예: 움직이는 구름이나 나뭇잎)를 걸러내고, 진짜 배경의 움직임에만 딱 맞는 수학 모델을 찾아내는 반복 추정 알고리즘입니다.
> * **블록 대각 행렬 (Block Diagonal Matrix):** 큰 행렬의 대각선 방향에만 작은 정사각 행렬들이 배치되고 나머지 영역은 모두 `0`으로 채워진 행렬로, 위치·속도·크기 성분에 동일한 회전 변환을 한 번에 적용할 때 사용합니다.

---

## 2. OCM (관측 중심 방향성) 및 통합 비용 행렬(Cost Matrix) 설계

기존 추적기(SORT, ByteTrack)는 두 물체가 교차할 때 칼만 필터의 불안정한 속도 추정치만 믿다가 ID를 서로 바꿔버리는 실수가 잦았습니다. OC-SORT는 **실제 카메라로 관측된 중심점들의 방향(관성)**과 **IoU 거리**, **신뢰도 가중치**를 결합한 통합 비용 행렬을 사용합니다.

### ① 관측 방향 벡터($\vec{v}_{\text{obs}}$) vs 후보 방향 벡터($\vec{v}_{\text{cand}}$)
* **과거 관측 방향 ($\vec{v}_{\text{obs}}$):** $\Delta t$ 프레임 전의 실제 관측 중심 $z_{t-\Delta t}$와 직전 실제 관측 중심 $z_{t-1}$을 잇는 단위 벡터입니다.
* **현재 후보 방향 ($\vec{v}_{\text{cand}}$):** 직전 관측 중심 $z_{t-1}$과 현재 프레임에 YOLO26이 새로 찾은 후보 박스 $z_t$를 잇는 단위 벡터입니다.
* **각도 차이($\Delta \theta$) 계산:** 두 단위 벡터의 내적(코사인 유사도)에 역코사인($\arccos$)을 취해 이동 방향이 꺾인 각도를 라디안으로 구합니다.
  $$\Delta \theta = \arccos\left( \frac{\vec{v}_{\text{obs}} \cdot \vec{v}_{\text{cand}}}{\|\vec{v}_{\text{obs}}\| \|\vec{v}_{\text{cand}}\|} \right)$$

### ② 최종 매칭 비용 행렬 (Association Cost Matrix, $C$)
기존 추적기 $i$와 새 탐지 박스 $j$ 사이의 최종 비용 $C_{i,j}$는 **IoU 비용**에 **OCM 방향성 비용**을 더하여 계산하며, 이를 헝가리안 알고리즘에 넣어 최적 1:1 매칭을 수행합니다:
$$C_{i,j} = -\text{IoU}(\hat{B}_i, D_j) + \lambda_{\text{ocm}} \cdot \frac{\Delta \theta_{i,j}}{\pi}$$
*(여기서 $\hat{B}_i$는 GMC로 보정된 예측 박스, $D_j$는 YOLO26 탐지 박스, $\lambda_{\text{ocm}}$은 방향성 가중치 하이퍼파라미터입니다.)*

> **📌 섹션 2 용어 각주**
> * **코사인 유사도 (Cosine Similarity):** 두 벡터가 가리키는 방향이 얼마나 일치하는지를 각도의 코사인($\cos\theta$) 값으로 측정하는 지표입니다. 방향이 완전히 같으면 `1`, 직각이면 `0`, 정반대면 `-1`이 됩니다.
> * **비용 행렬 (Cost Matrix):** 기존에 추적하던 객체($N$개)와 새로 탐지된 박스($M$개)를 1:1로 짝지을 때, 각 조합이 얼마나 어색한지(겹침 부족 + 방향 불일치)를 점수로 표기한 $N \times M$ 크기의 표입니다.

---

## 3. ORU (관측 중심 재업데이트): 장애물 가림(Occlusion) 복구 메커니즘

시속 100km 이동체가 가로수나 건물 뒤로 0.3초 동안 가려지면, 그사이 칼만 필터는 관측값 없이 혼자 추측(Predict)만 반복하다가 오차가 누적됩니다. 물체가 다시 나타났을 때 이를 즉시 고치는 것이 **ORU**입니다.

1. **가림 구간 감지 (`gap = t2 - t1 > 1`):** 마지막으로 실제 탐지되었던 프레임 $t_1$ 이후 추론만 반복하다가 $t_2$ 프레임에서 다시 매칭에 성공합니다.
2. **가상 궤적(Virtual Trajectory) 생성:** 가려지기 직전의 마지막 실제 관측 박스 $z_{t_1}$과 재등장한 박스 $z_{t_2}$를 선형 보간으로 연결하여 가려진 시간($t_1 < t < t_2$) 동안의 가상 관측값 $\tilde{z}_t$를 생성합니다.
   $$\tilde{z}_t = z_{t_1} + \frac{t - t_1}{t_2 - t_1}(z_{t_2} - z_{t_1})$$
3. **역산 재업데이트 (Re-Update):** 가려진 구간 동안 혼자 앞서나가 망가져 있던 칼만 필터의 상태($\hat{x}$)와 오차 공분산($P$)을 $t_1$ 시점의 스냅샷으로 되돌린 뒤, 가상 궤적 $\tilde{z}_t$를 순서대로 집어넣어 **예측(Predict)과 보정(Update) 루프를 다시 실행**합니다. 이를 통해 재등장한 순간부터 속도 벡터와 오차 범위가 즉시 정상화됩니다.

> **📌 섹션 3 용어 각주**
> * **오차 공분산 (Error Covariance, $P$):** 칼만 필터가 현재 추정한 위치와 속도를 얼마나 확신하는지(혹은 얼마나 불확실한지) 나타내는 오차 범위 행렬입니다. 가림이 길어질수록 이 값이 커집니다.
> * **보간 (Interpolation):** 두 지점 사이의 비어 있는 중간 데이터를 수학적 공식(직선 또는 곡선)을 이용해 부드럽게 채워 넣는 기법입니다.

---

## 4. [모듈 2 구현 코드] 객체 마스킹 GMC + 통합 비용 행렬 헝가리안 매칭 + ORU 칼만 추적기 (Python)

```python
import cv2
import numpy as np
from scipy.optimize import linear_sum_assignment


class MaskedGMCProcessor:
    """움직이는 객체 영역을 마스킹하여 순수 배경만으로 카메라 흔들림(Affine 행렬)을 계산하는 GMC"""
    def __init__(self):
        self.prev_gray = None
        self.prev_pts = None

    def _create_background_mask(self, shape, boxes_xywh):
        mask = np.ones(shape[:2], dtype=np.uint8) * 255
        if boxes_xywh is not None:
            for cx, cy, w, h in boxes_xywh:
                x1, y1 = int(max(0, cx - w * 0.6)), int(max(0, cy - h * 0.6))
                x2, y2 = int(min(shape[1], cx + w * 0.6)), int(min(shape[0], cy + h * 0.6))
                mask[y1:y2, x1:x2] = 0  # 객체 영역 제외
        return mask

    def compute_affine(self, frame_bgr, exclude_boxes_xywh=None):
        gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
        bg_mask = self._create_background_mask(gray.shape, exclude_boxes_xywh)

        if self.prev_gray is None or self.prev_pts is None or len(self.prev_pts) < 10:
            self.prev_gray = gray
            self.prev_pts = cv2.goodFeaturesToTrack(gray, maxCorners=200, qualityLevel=0.01, minDistance=15, mask=bg_mask)
            return np.eye(3)

        curr_pts, status, _ = cv2.calcOpticalFlowPyrLK(self.prev_gray, gray, self.prev_pts, None)
        valid_prev = self.prev_pts[status == 1]
        valid_curr = curr_pts[status == 1]

        affine_3x3 = np.eye(3)
        if len(valid_prev) >= 6:
            m_2x3, _ = cv2.estimateAffinePartial2D(valid_prev, valid_curr, method=cv2.RANSAC)
            if m_2x3 is not None:
                affine_3x3[:2, :] = m_2x3

        self.prev_gray = gray
        self.prev_pts = cv2.goodFeaturesToTrack(gray, maxCorners=200, qualityLevel=0.01, minDistance=15, mask=bg_mask)
        return affine_3x3


class KalmanOCSORTTrack:
    """8차원 상태 벡터 [u, v, a, h, vu, vv, va, vh] 및 ORU/OCM을 수행하는 정식 추적기"""
    def __init__(self, track_id, init_xywh):
        self.id = track_id
        u, v, w, h = init_xywh
        a = w / max(h, 1e-5)

        # 8차원 상태 벡터 및 공분산 행렬 초기화
        self.x = np.array([u, v, a, h, 0.0, 0.0, 0.0, 0.0], dtype=float)
        self.P = np.diag([10.0, 10.0, 1.0, 10.0, 100.0, 100.0, 10.0, 100.0])
        self.Q = np.diag([1.0, 1.0, 0.01, 1.0, 5.0, 5.0, 0.05, 5.0])
        self.R = np.diag([4.0, 4.0, 0.1, 4.0])

        self.observations = {0: np.array([u, v, a, h])}
        self.snapshots = {0: (self.x.copy(), self.P.copy())}  # ORU 역산용 스냅샷
        self.last_obs_frame = 0

    def apply_gmc(self, affine_3x3):
        # GMC 회전·평행이동 행렬을 위치와 속도 벡터에 동시 적용
        R_mat = affine_3x3[:2, :2]
        t_vec = affine_3x3[:2, 2]
        self.x[:2] = R_mat @ self.x[:2] + t_vec
        self.x[4:6] = R_mat @ self.x[4:6]

    def predict(self):
        F = np.eye(8)
        for i in range(4):
            F[i, i + 4] = 1.0  # 위치 += 속도
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + self.Q
        return self.get_xywh()

    def _kalman_update_step(self, z_meas):
        H = np.zeros((4, 8))
        for i in range(4):
            H[i, i] = 1.0
        y = z_meas - (H @ self.x)
        S = H @ self.P @ H.T + self.R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(8) - K @ H) @ self.P

    def update_with_oru(self, frame_idx, det_xywh):
        u, v, w, h = det_xywh
        z_t2 = np.array([u, v, w / max(h, 1e-5), h])
        gap = frame_idx - self.last_obs_frame

        # [ORU 핵심] 가림(gap > 1) 발생 시 t1 시점 스냅샷으로 되돌린 뒤 가상 궤적을 보간하여 칼만 루프 재실행
        if gap > 1 and self.last_obs_frame in self.snapshots:
            z_t1 = self.observations[self.last_obs_frame]
            self.x, self.P = [s.copy() for s in self.snapshots[self.last_obs_frame]]
            for step in range(1, gap + 1):
                self.predict()
                z_virtual = z_t1 + (step / gap) * (z_t2 - z_t1)
                self._kalman_update_step(z_virtual)
        else:
            self._kalman_update_step(z_t2)

        self.observations[frame_idx] = z_t2
        self.snapshots[frame_idx] = (self.x.copy(), self.P.copy())
        self.last_obs_frame = frame_idx

    def get_ocm_direction(self, delta_t=3):
        frames = sorted(self.observations.keys())
        if len(frames) < 2:
            return None
        f_end = frames[-1]
        f_start = frames[max(0, len(frames) - 1 - delta_t)]
        vec = self.observations[f_end][:2] - self.observations[f_start][:2]
        norm = np.linalg.norm(vec)
        return vec / norm if norm > 1e-5 else None

    def get_xywh(self):
        u, v, a, h = self.x[:4]
        return np.array([u, v, a * h, h])


def compute_ocm_iou_cost_matrix(tracks, detections_xywh, lambda_ocm=0.2):
    """IoU 비용과 OCM(관측 방향성 각도 오차) 비용을 결합한 헝가리안 매칭 비용 행렬 생성"""
    cost_matrix = np.zeros((len(tracks), len(detections_xywh)))
    for i, trk in enumerate(tracks):
        pred_box = trk.get_xywh()
        v_obs = trk.get_ocm_direction()
        last_uv = trk.observations[trk.last_obs_frame][:2]

        for j, det_box in enumerate(detections_xywh):
            # 1. IoU 계산
            iou = _xywh_iou(pred_box, det_box)

            # 2. OCM 방향성 각도 차이 계산
            ocm_cost = 0.0
            if v_obs is not None:
                v_cand = det_box[:2] - last_uv
                norm = np.linalg.norm(v_cand)
                if norm > 1e-5:
                    cos_sim = np.clip(np.dot(v_obs, v_cand / norm), -1.0, 1.0)
                    ocm_cost = np.arccos(cos_sim) / np.pi  # [0, 1] 정규화

            cost_matrix[i, j] = -iou + lambda_ocm * ocm_cost
    return cost_matrix


def _xywh_iou(b1, b2):
    x1_min, y1_min = b1[0] - b1[2] / 2, b1[1] - b1[3] / 2
    x1_max, y1_max = b1[0] + b1[2] / 2, b1[1] + b1[3] / 2
    x2_min, y2_min = b2[0] - b2[2] / 2, b2[1] - b2[3] / 2
    x2_max, y2_max = b2[0] + b2[2] / 2, b2[1] + b2[3] / 2

    inter_w = max(0.0, min(x1_max, x2_max) - max(x1_min, x2_min))
    inter_h = max(0.0, min(y1_max, y2_max) - max(y1_min, y2_min))
    inter_area = inter_w * inter_h
    union_area = b1[2] * b1[3] + b2[2] * b2[3] - inter_area + 1e-7
    return inter_area / union_area
```

> **📌 섹션 4 용어 각주**
> * **헝가리안 알고리즘 (Hungarian Algorithm):** 비용 행렬($N \times M$)에서 전체 매칭 비용의 총합이 최소가 되도록 기존 추적 객체와 새 탐지 박스를 최적으로 1:1 짝지어주는 조합 최적화 알고리즘입니다. (`scipy.optimize.linear_sum_assignment` 함수로 구현됨)
> * **스냅샷 역산 (Snapshot Re-Update):** 가림이 끝났을 때 망가진 필터 상태를 그대로 쓰지 않고, 가림 직전 프레임($t_1$)에 저장해 둔 칼만 상태($\hat{x}$)와 오차 공분산($P$)을 불러와 가상 궤적으로 칼만 업데이트를 처음부터 다시 돌리는 구현 기법입니다.
