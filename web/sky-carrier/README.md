# 상공 기지

React Three Fiber와 Rapier로 만든 독립 브라우저 게임 데모다. 비행하는 항모의 전경을 보거나 3인칭 시점에서 갑판을 탐색하고, 세 대의 가상 드론을 상대로 실드 훈련을 실행할 수 있다.

```powershell
npm.cmd --prefix web/sky-carrier ci
npm.cmd --prefix web/sky-carrier run dev
```

[로컬 데모](http://127.0.0.1:5173/)에서 **갑판 탐색**을 누른다. `W A S D`는 이동, `Shift`는 달리기, `Space`는 점프, `C`는 카메라 전환이다. 방향키로 항모의 방위와 고도를 바꾸고, `Q/R`로 감속하거나 가속한다. **훈련 시작**을 누르면 항모가 자동으로 실드를 가동한다. **자동 방어**를 끄고 `E`로 직접 가동할 수도 있다.

- React Three Fiber가 카메라와 월드를 렌더링한다. 기본 **성능 우선** 모드는 해상도 배율 1에서 직접 렌더링한다. 상단 버튼을 눌러 **화질 우선**으로 바꾸면 N8AO와 Bloom을 적용하고 화면 배율을 최대 1.5배로 늘린다.
- Rapier WASM이 플레이어 캡슐, 갑판과 난간의 충돌을 계산한다. 항모 기준 좌표계에서 갑판은 고정된다. 장면은 입력으로 갱신한 항모 방위와 위치를 지형과 카메라에 적용한다.
- 비행 화면 구성은 [Web Flight Simulator](https://github.com/dimartarmizi/web-flight-simulator)의 외부 시점과 계기를 참고했다. 지형은 좌표로부터 절차적으로 생성한다.
- **로컬 FBX 열기**로 보유한 원본 모델의 외형을 불러올 수 있다. 길이를 자동 정규화하고 기본 갑판 아래에 정렬한다. 충돌은 기본 갑판과 난간을 사용한다. 분리된 텍스처가 필요한 FBX는 텍스처가 빠질 수 있다.
- 기본 외형과 캐릭터는 절차적으로 생성했다. 항모 한 척을 탐색하는 수직 단면으로 구성했다.

`npm.cmd --prefix web/sky-carrier run build`로 배포 파일을 생성한다. WebGPU/TSL, ecctrl, BVH, KTX2/Draco는 이후 렌더러 전환이나 대형 에셋 도입이 필요할 때 검토할 수 있다.
