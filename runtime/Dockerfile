FROM recon-vggt-slam:latest
WORKDIR /workspace/TEST_Guidance
ENV PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1 YOLO_CONFIG_DIR=/tmp/ultralytics OMP_NUM_THREADS=2
RUN python -m pip install --no-cache-dir onnxruntime==1.22.1 ultralytics==8.4.42 mlflow==2.22.2 "sqlalchemy<2.1" "setuptools<81"
