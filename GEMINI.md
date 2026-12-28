## Embedded C++ & Workflow Rules
- **Workflow**: 작업 시작 전 Superpowers의 계획(`writing-plans`)과 테스트(`test-driven-development`) 절차를 우선 따릅니다. 요구사항 구체화는 `brainstorming`, 원인 분석은 `systematic-debugging` 스킬을 사용합니다.
- **Minimalism (Ponytail)**: 불필요한 추상화 계층, 템플릿 남발, 동적 메모리 할당(`new`, `std::vector` 등의 무분별한 힙 할당)을 피하고 정적 할당과 단순한 구조체를 우선합니다. 구현 후 복잡도가 커지면 `ponytail-review`로 군더더기를 제거합니다.
- **Target Hardware**: 타겟 보드는 Grove Vision AI V2와 XIAO ESP32-S3입니다. 플랫폼 의존적 코드는 하드웨어 추상화 계층과 분리해 PC/WSL 단위 테스트가 가능하도록 유지합니다.
