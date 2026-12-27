# TOF200C (VL53L0X) 거리 시험

기존 ESP32 DevKitC와 TOF200C 한 개를 사용한다. TOF050C와 기본 I²C 주소가 `0x29`로 같으므로 기존 센서는 분리한다. 기판 뒷면에 인쇄된 **핀 이름**을 확인한다.

## 연결

판매처가 표기한 **0~3 cm**는 사각지대다. 1 cm 앞의 물체가 약 5 cm로 표시된 사례는 [두 센서의 사각지대와 실물 시험 기록](../docs/TOF_BENCH.md)에서 확인할 수 있다.

USB와 모터 전원을 끈 뒤 배선한다. 시험 중에는 모터 전원을 끄고 USB로 ESP32를 구동한다.

| TOF200C | ESP32 |
| --- | --- |
| VIN 또는 VCC | 3V3 |
| GND | GND |
| SDA | IO21 |
| SCL | IO22 |
| XSHUT, GPIO1/INT 등 나머지 핀 | 연결하지 않음 |

## 실행 및 확인

1. VS Code에서 `drive/ESP_Code/tof200c_test`를 연다. 기존 시리얼 모니터가 열려 있다면 해당 창에서 `Ctrl+C`로 연결을 해제한다.
2. PlatformIO의 **Upload → Monitor**를 실행한다. USB 연결 후 나타난 포트를 선택한다. 통신 속도는 115200 bps다. `tof_test`는 TOF050C용이며 서로 다른 펌웨어를 사용한다.
3. 광학창 앞면을 기준으로 실내에서 평평한 흰 종이를 **10 cm → 30 cm → 50 cm → 10 cm** 순서로 놓는다. 위치마다 5초씩 고정하고 10회 정도의 정상값과 오류 횟수를 기록한다. 가까이 돌아왔을 때 측정값이 처음과 비슷한지 확인한다. 최대 2 m는 표적과 조명 등 조건에 따라 달라지는 사양이다.

0.5초마다 센서가 계산한 거리(mm)와 이를 10으로 나눈 거리(cm)를 표시한다. 다음은 출력 예시다.

```text
READY TOF200C VL53L0X address=0x29 model=0xEE
OK ToF_mm=102 distance_cm=10.2 status=0
```

- `ERR I2C` 또는 `ERR INIT`은 전원·공통 접지·SDA·SCL과 납땜을 확인한다. 전원을 끄고 배선을 수정한 뒤 재연결한다.
- `ERR MODEL_ID`는 모델 ID가 예상한 `0xEE`와 다르다는 뜻이다. 기판의 `TOF200C-VL53L0X` 표기를 확인한다.
- `ERR RANGE`와 `ERR SENSOR`는 유효하지 않은 샘플이다. `NA`를 거리로 기록하지 않는다. 광학창 보호 필름을 확인하고 직사광을 피해 10 cm에서 다시 시험한다.

[판매처 모듈 사양](https://www.devicemart.co.kr/data/editor/goods/1/2025/11/15884121_17633408881464.jpg) · [ST VL53L0X](https://www.st.com/en/imaging-and-photonics-solutions/vl53l0x.html) · [Adafruit VL53L0X 라이브러리](https://github.com/adafruit/Adafruit_VL53L0X)
