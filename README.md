# TEST_Guidance

비행 시뮬레이션에서 여러 기체가 대형을 유지하고 장애물을 피하는 과정을 실험합니다. **SkyCarrier**는 Unreal Engine 5.8에서 동작하며, 별도의 C++ 학습기로 정책을 훈련하고 같은 코스를 게임 안에서 재현할 수 있습니다.

[SkyCarrier 설치와 조작](unreal/SkyCarrier/README.md) · [비행 비교 재생](unreal/SkyCarrier/Tests/policies/formation/replay.html) · [평가 데이터](unreal/SkyCarrier/Tests/policies/formation/holdout.csv) · [Python과 C++ 실험](doc/simulation.md)

![통신이 끊긴 같은 코스에서 새 정책은 장애물을 통과하고 기존 정책은 접촉하는 장면](unreal/SkyCarrier/Tests/policies/formation/comparison.png)

## 먼저 비행 기록 보기

저장소를 내려받은 뒤 아래 명령을 루트의 PowerShell에서 실행하면 브라우저에서 두 정책을 같은 시간축으로 비교할 수 있습니다. 재생 파일에는 비행 기록이 포함되어 있어 엔진이나 서버가 필요 없습니다.

```powershell
Start-Process .\unreal\SkyCarrier\Tests\policies\formation\replay.html
```

**통신 단절**과 **통신 복구** 버튼으로 두 구간을 비교해 보세요. 기본 시드 900000에서는 26.5초에 편대 통신이 끊기고 34.9초에 복구됩니다. 41초에는 한 기체가 이탈하고 남은 세 대가 빈자리를 채웁니다.

## Unreal에서 실행하기

Windows, Unreal Engine 5.8, Visual Studio C++ 게임 개발 도구가 필요합니다. 먼저 [설치 안내](unreal/SkyCarrier/README.md#처음-실행하기)에 따라 Cesium 플러그인을 설치하세요. 편대 실험에는 Cesium ion 토큰이 필요 없습니다.

```powershell
.\Start-SkyCarrier.cmd -FormationLab -FormationOutage
```

| 키 | 편대 학습장에서 하는 일 |
|---|---|
| 5 / 6 | 동일한 통신 단절을 새 정책 / 기존 정책으로 실행 |
| 7 / 8 / 9 | 새 정책에서 정상 통신 / 경고만 차단 / 전체 차단 비교 |
| Space / R | 일시정지·재개 / 같은 시드로 재시작 |
| N / H | 다음 시드 / 기본·확장 조건 전환 |

기본 게임은 `.\Start-SkyCarrier.cmd`로 실행합니다. 편대 실험과 게임의 3계층 학습 모델은 서로 별도로 동작합니다.

## 편대 실험 결과

같은 시드 512개를 기본·확장 조건에서 각각 평가했습니다. 일시 단절 실험에서는 통신 복구 후 평균 상대 위치 오차가 1초 연속 10m 미만이 되어야 재합류로 판정합니다.

| 일시 단절 실험 | 통과 횟수 | 평균 재합류 시간 | 최소 장애물 여유 |
|---|---:|---:|---:|
| 기존 협동 정책 | 454 / 1,024 | 2.81초 | −49.52m |
| 경고 기억과 회피 규칙을 적용한 초기 정책 | 1,024 / 1,024 | 3.01초 | 20.51m |
| 160세대 중 검증 손실이 가장 낮은 140세대 | 1,024 / 1,024 | 2.71초 | 17.62m |

음수는 장애물과 접촉했음을 뜻합니다. 접촉 후에도 비행을 기록하므로 실패한 코스에도 재합류 시간이 있습니다. 추가 학습으로 재합류가 빨라졌고 최소 여유는 줄었습니다. 이 실험은 고정된 V자 대형에서 편대 전체의 통신이 한 번 끊기는 상황을 다룹니다.

[시드별 기록](unreal/SkyCarrier/Tests/policies/formation/holdout-episodes.csv) · [학습 곡선 데이터](unreal/SkyCarrier/Tests/policies/formation/resilient-train.csv) · [판정 기준과 한계](unreal/SkyCarrier/README.md#통신-단절과-복구)

## 대형 선택과 자리 배정

`-FormationLab -FormationChoice`는 네 대가 세 관측 구역을 지나는 별도 39초 코스입니다. `1`은 규칙, `2`는 무작위 초기화 후 강화학습, `3`은 모방 후 강화학습입니다. 같은 하위 비행 제어기를 사용하고, 구간마다 V자·일렬·횡렬과 기체별 자리를 함께 선택합니다.

```powershell
.\Start-SkyCarrier.cmd -FormationLab -FormationChoice
```

[실험 방법과 교범 적용 범위](unreal/SkyCarrier/Tests/FormationChoice.md) · [브라우저 재생과 학습 곡선](unreal/SkyCarrier/Tests/policies/choice/replay.html) · [새 시드 평가](unreal/SkyCarrier/Tests/policies/choice/summary.csv)

## 분산 측량과 비행 기록

네 기체가 세 구역을 나눠 맡습니다. 12초에 카메라 하나가 고장 나면 담당을 다시 정하고, 23~35초에는 통신 없이 마지막 배정을 유지합니다. 두 차례 선회해 124초에 출발 지점 상공으로 복귀합니다.

```powershell
.\Start-SkyCarrier.cmd -FormationLab -SurveyTeam
```

`1` 분산 배정, `2` 첫 배정 고정, `3` 메시지 차단을 같은 시드에서 비교할 수 있습니다. 브라우저에서는 학습 전 정책도 볼 수 있습니다. 리플레이 파일을 로컬에 저장해 열면 외부 연결 없이 재생됩니다.

[비행 리플레이](unreal/SkyCarrier/Tests/policies/survey/replay.html) · [측량 결과와 비행 모델의 한계](unreal/SkyCarrier/Tests/SurveyTeam.md) · [급감속과 후진 검사](unreal/SkyCarrier/Tests/policies/survey/motion.csv) · [대형 선택 초기화 5회 비교](unreal/SkyCarrier/Tests/policies/choice/seeds.csv)

### 고도까지 고르는 3D 측량

위 코스는 목표 고도가 모두 같아 좌우 구역만 고릅니다. `-SurveyTerrain`은 구역마다 지면 높이와 폭이 다르고 기둥 위로 넘을 수 있는 코스입니다. 드론은 구역과 고도 45·80·125m를 함께 고릅니다.

```powershell
.\Start-SkyCarrier.cmd -FormationLab -SurveyTerrain
```

`1` 학습한 정책, `2` 촬영 식을 아는 규칙, `3` 고도 고정을 비교할 수 있습니다. 학습한 정책은 평가 비행 512회를 모두 통과했고 고도 고정보다 촬영 품질이 높았습니다. 규칙보다는 비용이 약 0.7% 높았습니다.

[실험 방법과 한계](unreal/SkyCarrier/Tests/SurveyTerrain.md) · [평가 결과](unreal/SkyCarrier/Tests/policies/terrain/summary.csv)

## 테스트와 재학습

다음 명령은 저장소 루트 기준입니다. C++ 회귀 테스트에는 Visual Studio와 Unreal의 Eigen 헤더가 필요합니다. 편대 학습기와 재생 보고서 생성에는 Visual Studio C++와 Python 3이 필요합니다.

```powershell
.\unreal\SkyCarrier\Tests\run.cmd
.\unreal\SkyCarrier\Tests\train_formation.cmd
```

재학습 결과는 `unreal/SkyCarrier/Intermediate/TrainingFormation/run/`에 저장됩니다. 게임에 포함된 가중치는 자동으로 바뀌지 않습니다.

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install numpy opencv-python
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
node --test tests/board_lab.test.cjs
```

ONNX 모델과 예제 영상은 별도 자료입니다. 파일이 없으면 관련 테스트는 건너뜁니다.

## 다른 실험과 문서

| 경로 | 내용 |
|---|---|
| [Python·C++ 시뮬레이션](doc/simulation.md) | 인식, 추적, 상태 추정, 6자유도 시뮬레이션, 계산 시간 비교 |
| [브라우저 데모](web/sky-carrier/README.md) | React Three Fiber와 Rapier로 만든 독립 실행 예제 |
| [XIAO ESP32-S3](firmware/xiao_esp32s3/README.md) | 보드 실험과 QEMU 부팅 확인 |
| [로컬 실행 환경](runtime/README.md) | Docker 실행과 외부 의존성 |
| [PX4 시뮬레이션](README_PX4_SIM.md) | Gazebo와 ROS 2 연동 환경 |

## 브랜치 운영

개발 기준 브랜치는 `develop`입니다. 기능 작업은 `develop`에서 `feature/*`를 만들어 진행하고 PR로 통합합니다. 배포 준비는 `release/*`, 배포된 버전의 긴급 수정은 `hotfix/*`에서 진행합니다. 배포 이력은 `main`에 보관합니다.
