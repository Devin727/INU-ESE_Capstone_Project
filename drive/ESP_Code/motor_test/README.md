# ESP32 모터 2채널 벤치 시험

VS Code의 PlatformIO에서 이 폴더를 열고 `motor_test` 환경을 빌드한다. 드라이버는 MDD3A이며 `test_motor.cpp`에서 GPIO를 지정한다. 모터를 고정하고 바퀴를 바닥에서 띄운 다음 시험한다.

| 모터 | 드라이버 A/B (GPIO) | 인코더 A/B (GPIO) |
| --- | --- | --- |
| M1 | 25 / 26 | 18 / 19 |
| M2 | 27 / 23 | 32 / 33 |

## 시리얼 명령 (115200 bps)

명령을 한 줄씩 입력하고 Enter를 누른다. `M1 30 2.5 30`은 1번 모터를 PWM 30%, 2.5초, 듀티 상한 30%로 구동한다. `M2 30 2.5 30`을 추가하면 각자 지정한 시간 동안 두 채널이 함께 동작한다. 채널을 생략하면 M1을 사용한다.

- `STOP` 또는 `S`로 두 모터를 정지한다. `stop`, `S`, `STOP now`도 인식한다. 잘못된 명령이나 입력 버퍼 초과도 두 출력을 끈다.
- 작동 시간은 **0.001~30초**다. `0`초는 오류로 처리하고 두 모터를 정지한다. 통신이 끊겨도 각 채널은 마지막 구동 명령의 지정 시간이 지나면 출력을 끈다. 원격 연결이 끊기는 즉시 정지하는 방식은 아니다.
- PWM은 -100~100%이며 음수는 역방향, `0`은 기본 20%다. 출력 상한 `0`은 기본 100%다. 실제 토크는 측정하지 않는다.
- `STATUS`는 출력과 인코더 상태, `ENC ON`과 `ENC OFF`는 0.5초 주기 인코더 출력, `HELP`는 입력법을 제공한다.
- `OK DONE`은 지정 시간 종료 후 정지 출력을 적용했다는 응답이다. 축의 실제 정지 여부는 인코더를 확인한다.

## PC 회귀 시험

모터와 ESP32 없이 시리얼 입력, 시간 경과, 인코더 및 출력 오류를 모의 시험한다. Visual Studio 개발자 PowerShell에서 이 폴더를 기준으로 실행한다.

```powershell
New-Item -ItemType Directory -Force .pio/native | Out-Null
cl /nologo /std:c++17 /EHsc /utf-8 /W4 /WX /D_CRT_SECURE_NO_WARNINGS /Itests /I../include tests/test_bench.cpp ../src/controller.cpp ../src/encoder.cpp ../src/motor.cpp ../src/speed_control.cpp /Fo.pio/native/ /Fe:.pio/native/bench_check.exe
./.pio/native/bench_check.exe
```
