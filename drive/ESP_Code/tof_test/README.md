# TOF050C 한 개로 ESP32 거리 측정하기

구매 목록의 VL6180 모듈([TOF050C 판매 페이지](https://www.devicemart.co.kr/goods/view?no=15884122))을 기존 ESP32 DevKitC에서 단독 시험한다. 판매처 사진의 기판 표기는 `TOF050C-VL6180X`다. 적외선이 물체에 반사돼 돌아오는 시간을 센서가 거리로 환산하면 ESP32가 I²C로 결과를 읽는다.

## 1. 배선

판매처가 표기한 **0~2 cm**는 사각지대다. 1 cm 간격에서는 정상 응답이 와도 거리값을 신뢰하기 어렵다. [두 센서의 사각지대와 실물 시험 기록](../docs/TOF_BENCH.md)

USB와 모터 전원을 모두 끈 뒤 센서 **한 개만** 연결한다. 기판 인쇄를 보고 연결한다. 핀 헤더가 따로 들어 있으면 먼저 납땜해 접점을 고정한다.

| TOF050C 기판 표기 | ESP32 DevKitC | 역할 |
| --- | --- | --- |
| VIN 또는 VCC | 3V3 | 모듈 전원 |
| GND | GND | 공통 접지 |
| SDA | IO21 | I²C 데이터 |
| SCL | IO22 | I²C 클록 |
| INT, SHUT 등 나머지 두 핀 | 연결하지 않음 | 이번 시험은 소프트웨어로 측정 완료를 확인 |

위 배선은 [판매처의 DC 3~5 V 모듈](https://www.devicemart.co.kr/data/editor/goods/1/2025/11/15884122_17633407915323.jpg) 기준이다. GPIO21·22는 기존 모터와 인코더가 쓰는 GPIO와 겹치지 않는다. 모터 드라이버 전원은 끄고 USB로 ESP32에 전원을 공급한다. 세 모듈의 초기 I²C 주소가 모두 `0x29`이므로 한 개씩 바꿔 가며 시험한다. 전원을 끈 뒤 교체한다.

## 2. VS Code와 PlatformIO

1. VS Code에서 `drive/ESP_Code/tof_test` 폴더를 연다. `platformio.ini`와 `src/test_tof.cpp`가 보이면 된다. PlatformIO가 Pololu VL6180X 1.4.0을 설치한다.
2. 이전 모터 테스트의 시리얼 모니터가 열려 있으면 `Ctrl+C`로 닫는다. USB 데이터 케이블을 연결하고 PlatformIO의 **Build → Upload → Monitor**를 실행한다. COM 번호는 이번에 인식된 포트를 선택한다. 업로드하면 ESP32에서 실행 중인 모터 테스트 펌웨어가 ToF 테스트 펌웨어로 교체된다.
3. **115200 bps** 모니터에서 시작 메시지를 놓쳤다면 보드의 **EN** 버튼을 한 번 누른다. 아래는 출력 예시다.

```text
READY TOF050C address=0x29 model=0xB4
OK ToF_mm=51 distance_cm=5.1 status=0
ERR RANGE ToF_mm=NA distance_cm=NA status=7
```

0.5초마다 한 번 측정한다. `ToF_mm`는 센서가 빛의 왕복 시간으로 계산한 거리(mm)이고, `distance_cm`는 같은 값을 10으로 나눈 거리(cm)다. 빛의 비행 시간 자체는 출력하지 않는다. 측정 실패 시 두 값 모두 `NA`로 표시한다. `status=7`은 제한 시간 안에 유효한 측정 결과를 얻지 못했다는 뜻이다.

## 3. 거리 확인

센서 앞의 보호 필름이 있으면 제거한다. 센서의 광학창 앞면을 자의 0점으로 맞추고, 평평한 흰색 무광 종이를 센서와 마주 보게 놓는다. 실내에서 **30 mm → 50 mm → 80 mm → 30 mm** 순서로 옮긴다. 위치마다 종이를 고정한 뒤 10회 정도의 출력과 오류 횟수를 기록한다. `OK` 줄만 이용해 실제 거리와 비교하고, 처음 30 mm로 돌아왔을 때 값이 비슷한지 확인한다.

판매처의 최대 거리 표기는 0.5 m다. 이 시험은 기본 배율 1×로 시작한다. ST는 100 mm를 넘으면 반사율과 주변광의 영향을 받는다고 설명한다. [ST 데이터시트](https://www.st.com/resource/en/datasheet/vl6180x.pdf) · [Pololu 라이브러리](https://github.com/pololu/vl6180x-arduino)

| 출력 | 확인할 내용 |
| --- | --- |
| `ERR NO_ACK` | 전원을 끄고 전원·접지, SDA/SCL 순서와 핀 납땜을 확인한다. |
| `ERR MODEL_ID` | 주소는 응답했지만 모델 ID를 확인하지 못했다. `TOF200C`와 혼동했는지 확인한다. |
| `ERR I2C_INIT`, `ERR CONFIG`, `ERR I2C`, `ERR TIMEOUT` | 전원과 배선 접촉을 점검한다. 통신 문제가 발생하면 펌웨어가 초기화를 재시도한다. |
| `ERR RANGE` | 해당 샘플은 거리로 쓰지 않는다. 흰 종이를 50 mm에 두고 직사광과 광학창 가림을 확인한다. |

모터 시험으로 복귀할 때는 `motor_test` 폴더의 PlatformIO 프로젝트를 다시 업로드한다.
