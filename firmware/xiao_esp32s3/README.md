# XIAO ESP32-S3 기본 펌웨어

ESP-IDF로 C++20 예제를 빌드하고 Espressif QEMU에서 ESP32-S3 부팅을 확인한다. USB 장치에 쓰거나 연결할 필요가 없다. 게임 코드와 카메라, Grove Vision AI V2는 이 테스트에 포함하지 않는다.

## 실행

저장소 루트의 PowerShell에서 실행한다.

```powershell
.\Build-XIAO.cmd
```

WSL에서 직접 실행할 때는 아래 명령을 쓴다. 빌드만 필요하면 마지막 인수를 생략한다.

```bash
bash firmware/xiao_esp32s3/build.sh --test
```

WSL의 기본 SDK 위치는 `~/esp/esp-idf`다. 다른 경로를 사용할 때는 WSL에서 해당 SDK의 `export.sh`를 먼저 불러온다. 가상 부팅에는 ESP32-S3를 지원하는 Espressif판 `qemu-system-xtensa`가 필요하다.

경로에 공백이 있는 Windows 저장소에서도 빌드할 수 있도록 스크립트가 소스와 설정을 WSL의 `~/.cache/test-guidance/xiao-*`로 복사한다. 원본은 이 폴더에서 편집한다. 앞서 활성화한 SDK가 있다면 그 환경을 사용한다.

## 출력 읽기

- `build/xiao_selftest.bin`은 앱 이미지다. `build/selftest-flash.bin`은 부트로더와 파티션 테이블까지 넣고 8MB로 채운 가상 플래시다. 파일 크기가 8MB인 것은 패딩 때문이다.
- `build/size.txt`와 `build/size.json`은 링크 맵에서 집계한 정적 사용량이다. `build/xiao_selftest.elf`에는 디버그 정보도 들어 있다.
- `build/qemu.log`에는 가상 부팅과 5회 표본이 남는다. UART0이 기본 콘솔이며 USB Serial/JTAG에도 출력을 복제하도록 설정했다. PSRAM은 사용하지 않는다.

테스트는 합계 16, 1~5번 표본, 양수인 메모리 지표, 종료 문구를 확인한다. 앱이 끝나도 FreeRTOS는 계속 실행되므로 호스트에서 12초 후 가상 머신을 종료한다. 출력에 표시되는 스택 여유량은 메인 태스크에서 관측한 최솟값이다.

## float와 double 비교

`Build-XIAO.cmd`는 WSL의 호스트 C++ 컴파일러(`c++`)로도 실험을 빌드하고 실행한다. PC와 QEMU는 길이 8인 이동 구간 33개의 평균과 모분산을 계산한다. 원본을 직접 `float`로 변환한 결과와 기준값 10,000을 먼저 뺀 뒤 `float`로 변환한 결과를 같은 `double` 기준값과 비교한다. 기준값을 뺀 경우에는 평균을 출력할 때 `double`로 변환하고 기준값을 다시 더한다. 분산은 그대로 출력한다. 결과는 [precision.md](build/precision.md), 원시 출력은 [precision-host.log](build/precision-host.log)와 [qemu.log](build/qemu.log)에 기록된다.

| 통계량 | 직접 변환 최대 절대 오차 | 기준값 차감 후 최대 절대 오차 |
| --- | ---: | ---: |
| 이동평균 | 0.000953125 | 1.43 × 10⁻⁹ |
| 이동 모분산 | 4.66 × 10⁻⁶ | 1.10 × 10⁻¹¹ |

2026-12-22 실행에서 PC와 QEMU는 각 구간의 여섯 출력값이 모두 일치했다. 분산의 최대 상대 오차는 직접 변환 시 7.12%, 기준값 차감 후 약 0.0000169%였다.

QEMU의 메인 태스크 스택 최소 여유량은 실험 호출 전 2,444바이트, 반환 후 1,740바이트였다. 704바이트 차이에는 세 계산 경로와 결과 출력에서 발생한 스택 사용이 함께 반영된다.

## 3D 장면에서 가상 UART까지

저장소 루트의 PowerShell에서 `.\Start-Board3D.cmd`를 실행하고 [실험실](http://localhost:8765/)을 연다. 브라우저는 Three.js를 CDN에서 불러온다. WSL에서 시작한 서버가 준비되면 카드 종류를 선택하고 **프레임 촬영 및 전송**을 누른다.

브라우저의 가상 Vision V2는 3D 카메라 프레임의 중앙 픽셀을 색상 규칙으로 분류한다. 로컬 브리지는 이 결과를 줄바꿈으로 끝나는 메시지로 변환해 QEMU의 UART0으로 보낸다. ESP32-S3 펌웨어가 메시지를 읽어 응답하면 브리지가 그 응답을 화면에 표시한다. 실제 Grove의 모델 추론과 보드 통신 형식은 이 실험의 범위 밖이다.

`.\Start-Board3D.cmd --test`는 화면 없이 가상 UART를 검사한다. 분할 수신, 알 수 없는 입력, 길이 초과, 오류 뒤 정상 입력 복구를 확인한다. 브리지에서 응답 대기 시간이 초과되면 실행 스크립트를 다시 시작한다.
