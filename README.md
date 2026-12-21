# INU-ESE_Capstone_Project
2026 Fall – 2027 Spring Capstone Design Project (Team: 황제펭귄살리기프로젝트)

## 프로젝트 설명

내경 약 100 mm의 PVC 배관 내부를 주행하며 배관 구조를 매핑하고, 카메라와 초음파로 내부 이상과 균열을 검사하는 로봇 시스템을 개발합니다.

## 기존 방식과의 차별점

100 mm급 소구경 배관은 보통 내시경 카메라를 밀어 넣어 점검합니다. 이 프로젝트는 아래 항목을 다르게 하는 것을 목표로 합니다. 표의 오른쪽 열은 설계 목표이며, 실물로 검증한 결과가 아닙니다.

| 항목 | 밀어 넣는 내시경 | 이 프로젝트 (설계 목표) |
| --- | --- | --- |
| 진입 방식 | 사람이 케이블을 밀어 넣음 | 바퀴로 관벽을 눌러 스스로 주행 |
| 굴절부가 많고 긴 배관 | 굴절부를 지날수록 케이블 마찰이 쌓여 진입이 어려워질 수 있음 | 구동력이 로봇에 있어 굴절 수와 길이의 영향을 덜 받도록 설계 |
| 결함 위치 | 넣은 케이블 길이로 어림 | 엔코더·IMU·ToF로 배관 형상을 매핑해 위치를 기록 |
| 검사 범위 | 카메라로 보이는 표면 | 카메라 + 초음파 (초음파는 추가 목표) |

- 현재 상태 (2026-11 기준): 앞 모듈 v2는 내경 120 mm 엘보 통과를 계산으로 확인했고, 내경 100 mm 엘보는 통과하지 못합니다. 실물 주행 시험은 아직 하지 않았습니다. 근거: [앞 모듈 v2 실현성 점검](docs/강민수/2026-11-23-앞모듈_v2_실현성_부품점검.md)

## 디렉토리 구성

- [docs/](docs/README.md): 공통 문서와 개인별 조사 자료
- [drive/](drive/README.md): ESP 기반 주행부
- [ultrasonic/](ultrasonic/README.md): 초음파 회로와 실험
- [mapping/](mapping/README.md): ToF + 엔코더 기반 매핑
- [vision/](vision/README.md): 카메라를 이용한 파이프 내부 확인
- [mechanical/](mechanical/README.md): 3D 프린팅 부품과 차체 조립
- [simulation/](simulation/README.md): 시뮬레이션
- [drive/ESP_Code/](drive/ESP_Code/README.md): ESP 모터·엔코더 제어 코드

## 팀 구매리스트

- [부품 구매리스트 (Google Sheets)](https://docs.google.com/spreadsheets/d/1rxuYSLMK--G4ty3DGeyxCvcXskFucvNKcQyi4cNZg8w/edit?gid=0#gid=0): 시뮬레이션 모델과 회로를 구성할 때 부품 목록과 사양을 확인하는 참고 자료
