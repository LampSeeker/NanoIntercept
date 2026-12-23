# TEST_Guidance 로컬 실행

Docker Desktop에서 Linux 컨테이너와 NVIDIA GPU를 사용할 수 있어야 합니다. 이 PC에 있던 recon-vggt-slam:latest와 px4io/px4-sitl-gazebo:v1.18.0 이미지를 사용합니다. 상위 폴더의 tools/models와 spear-spatial-rag/node_modules/three도 필요합니다. 다른 컴퓨터로 이 폴더만 복사하면 실행되지 않습니다.

Start-Lab.cmd를 더블클릭하면 기존 웹 시뮬레이터가 http://127.0.0.1:8767 에서 열립니다. MLflow는 http://127.0.0.1:5051 에서 TEST_Guidance 실험을 선택합니다.

이 폴더의 상위 TEST_Guidance에서 다음 명령을 실행합니다.

- docker compose build sim 으로 환경 이미지를 다시 만듭니다.
- docker compose up -d --wait 로 서비스를 시작합니다.
- docker compose exec -T sim python runtime/check.py 로 병 영상 30프레임의 CPU ONNX 추론 결과를 MLflow에 기록합니다.
- docker compose exec -T sim python -m unittest discover -s tests 로 테스트합니다.
- docker compose down 으로 종료합니다. 실험 기록은 runs 볼륨에 남습니다.

웹 시뮬레이션은 기존 합성 영상과 Python 물리를 사용합니다. 웹 실행은 자동으로 MLflow에 기록되지 않습니다. Gazebo는 별도의 헤드리스 빈 월드이며 PX4를 실행하지 않습니다. PyTorch에서 CUDA를 사용할 수 있습니다. 학습용 체크포인트와 데이터셋은 포함하지 않습니다.
