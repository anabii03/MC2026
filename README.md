# 자전거 안전 시스템

Arduino UNO R3(ATmega328P, 16 MHz) 기반의 센서·액추에이터 통합 제어 프로젝트입니다.

모든 기능은 `millis()` 기반 논블로킹(Non-blocking) 구조와 하드웨어 타이머/인터럽트 분리를 통해 서로 간섭 없이 동시에 동작하도록 설계되었습니다.

## 1. 프로젝트 구조

```
project/
├── header/
│   ├── link.h          # 공통 라이브러리, 핀 매핑, 프로토콜 상수, 전체 모듈 init/update 선언
│   └── interrupt.h     # <avr/interrupt.h>, ISR 공유 volatile 변수, 디바운스 상수 선언
└── source/
    ├── main.cpp        # setup() 및 loop() 통합 진입점
    ├── distance.cpp    # DHT22 온습도 보정, HC-SR04 초음파 거리 측정, NeoPixel 16단계 표시
    ├── brightness.cpp  # CDS 조도센서 측정 및 단색 LED(Active Low) 제어
    ├── sound.cpp       # Timer1 서보모터(SG90) 각도 제어, Timer2 440Hz 부저 음량 제어
    ├── LR_motor.cpp    # 릴레이 + TB6612FNG DC 모터 3초 정·역회전 논블로킹 FSM
    ├── serial.cpp      # UART 9600bps 프로토콜 FSM 디코딩, 부팅 점검, 센서 조회 및 모드 전환
    └── interrupt.cpp   # TIMER2, PCINT20(SW3), PCINT2(SW4), INT0(SW1), INT1(SW2) ISR 전담

```

* `main.cpp`, `distance.cpp`, `brightness.cpp`는 `header/link.h`만 포함합니다.

* ISR 및 `volatile` 공유 변수를 다루는 `interrupt.cpp`, `sound.cpp`, `LR_motor.cpp`, `serial.cpp`만 `header/interrupt.h`를 포함합니다.

## 2. 주요 기능

### 2.1 부팅 자가 진단 (`serial_boot_check`)

* 전원 인가 또는 리셋 시 아래 하드웨어 상태를 일괄 점검합니다.

  * **DHT22 (`A4`)**: 안정화 대기 후 온습도 정상 측정 여부 (`NaN` 검사)

  * **HC-SR04 (`D11`/`D12`)**: `Echo` 핀 고착 여부 및 반사파 수신 여부

  * **CDS 조도센서 (`A1`)**: 단선·단락 경계(`0` 또는 `1023`) 이탈 여부

  * **스위치 1\~4 (`D2`, `D3`, `D4`, `D10`)**: `INPUT_PULLUP` 기준 비눌림(`HIGH`) 정상 여부

* 모든 항목이 정상이면 `System ON`, 하나라도 이상이 감지되면 `System Error`를 출력한 뒤 초기 `STATUS`와 볼륨 입력 모드(`input mode : ADC`)를 표시합니다.

### 2.2 온습도 보정 거리 측정 및 NeoPixel 표시 (`distance.cpp`)

* 2초 주기로 DHT22 온습도를 갱신하여 음속을 보정합니다.
  

  $$
  v = 331.3 + 0.606 \cdot T + 0.0124 \cdot H \text{ (m/s)}
  $$

* 100 ms 주기로 HC-SR04 거리를 측정해 최대 400 cm를 25 cm 단위 16단계로 매핑하고, 가까워질수록 NeoPixel 16 LED 링에 누적 점등합니다.

  * **초록색**: 15 \~ 11번 (원거리)

  * **하얀색 (W 채널)**: 10 \~ 5번 (중거리)

  * **빨간색**: 4 \~ 0번 (근거리)

* **타임아웃 / `0cm` 예외 처리**:

  * 직전 표시가 빨간불 구간(0 \~ 4번)이었으면 초근접 사각지대로 판별하여 **16개 LED 전부 빨간색 점등**을 유지합니다.

  * 직전 표시가 **초록불 구간(11 \~ 15번) 또는 소등 상태**였으면 측정 범위 초과로 판별하여 **전체 소등**합니다.

### 2.3 조도 연동 LED 제어 (`brightness.cpp`)

* 100 ms 주기로 CDS 조도센서(`A1`) ADC 값을 읽어 `300` 이하(어두움)이면 단색 LED(`A3`, Active Low)를 점등하고, `300` 초과이면 소등합니다.

### 2.4 듀얼 모드 음량 및 서보모터 제어 (`sound.cpp`)

* **가변저항(`ADC`) 모드**와 **시리얼(`Serial`) 모드**를 스위치 4(`D10`, `PCINT2`)로 전환합니다.

* **서보모터 (SG90, `D9`)**: Timer1 Fast PWM 모드 14(20 ms 주기, 500 \~ 2400 us)로 현재 볼륨(0 \~ 100%)을 0° \~ 180° 각도로 표시합니다.

* **수동 부저 (`A2`)**: Timer2 CTC 모드(440 Hz) 듀티비로 음량을 조절하며, 스위치 3(`D4`, `PCINT20`)을 누르고 있는 동안 즉시 출력됩니다(20 ms 채터링 보호).

### 2.5 릴레이 안전 연동 DC 모터 제어 (`LR_motor.cpp`)

* 스위치 1(`D2`, `INT0`) 입력 시 **정회전(CW) 3초**, 스위치 2(`D3`, `INT1`) 입력 시 **역회전(CCW) 3초** 동작합니다.

* 릴레이(`A5`, Active High) ON 후 20 ms 안정화 → 모터 구동 → 정지 후 50 ms 대기 → 릴레이 OFF 순서로 안전하게 전원을 제어하며, 회전 중 반대 방향 입력 시 100 ms 관성 정지 후 방향을 전환합니다.

## 3. UART 프로토콜 명세

### 3.1 통신 설정

* **인터페이스**: 하드웨어 UART0 (`D0 RX`, `D1 TX`)

* **설정**: `9600 bps`, `8 Data bits`, `No Parity`, `1 Stop bit` (`8N1`)

### 3.2 프레임 구조

* **기본 형식**: `<CMD|LEN|DATA>` 또는 `<|CMD|LEN|DATA|>`

  * `STX`: `'<'`

  * `ETX`: `'>'`

  * `구분자`: `'|'`

  * `LEN`: 문자열 `"0"` \~ `"16"` (내부에서 정수로 변환하여 `DATA` 실제 바이트 수와 엄격 대조)

* **길이 0 단축 형식**: `<1>`, `<|1|>`, `<1|0|0>`, `<|1|0|0|>`

### 3.3 명령어 목록

| 명령어 (`CMD`) | 입력 예시 | 설명 | 출력 예시 | 
| ----- | ----- | ----- | ----- | 
| `'1'` | `<1>`, `<1|0|0>`, `<|1|0|0|>` | 현재 볼륨 조회 | `volume : 50%` | 
| `'2'` | `<2>`, `<2|0|0>` | 현재 온도 조회 | `Temperature : 24.5 C` | 
| `'3'` | `<3>`, `<3|0|0>` | 현재 습도 조회 | `Humidity : 48.2%` | 
| `'4'` | `<4>`, `<4|0|0>` | 현재 거리 조회 | `distance : 120cm` | 
| `'5'` | `<5>`, `<5|0|0>` | 현재 조도 조회 | `CDS : 512` | 
| `'V'` / `'v'` | `<V|2|50>`, `<|V|3|100|>` | 시리얼 모드 볼륨 설정 (`"0"`\~`"100"`) | `volume : 50%` | 

### 3.4 오류 처리

* **길이 불일치 (부족/초과) 및 프레임 깨짐**: 지정한 `LEN`과 실제 `DATA` 바이트 수가 다르거나(예: `<|V|1|50|>`, `<|V|3|50|>`) 구문이 잘못된 경우 `RX error` 출력 후 FSM 초기화

* **볼륨 범위 초과**: `"100"` 초과 값 입력 시 `Invalid Volume (0~100)` 출력

* **입력 모드 불일치**: `ADC` 모드에서 `'V'` 명령 수신 시 `input mode : ADC (SW4 required)` 출력

* **미정의 명령어**: 등록되지 않은 `CMD` 수신 시 `Invalid Command : 0xXX` 출력

## 4. 하드웨어 회로 연결 표

### 4.1 Arduino UNO R3 핀 매핑

| UNO 핀 | `link.h` 상수명 | 연결 부품 | 동작 조건 / 리소스 | 
| ----- | ----- | ----- | ----- | 
| `D0` / `D1` | — | PC USB-UART (`RX`/`TX`) | 9600 bps, 8N1 (UART0) | 
| `D2` | `PIN_SW1` | 하단 우측 스위치 1 | `INPUT_PULLUP`, `INT0` (모터 정회전) | 
| `D3` | `PIN_SW2` | 하단 우측 스위치 2 | `INPUT_PULLUP`, `INT1` (모터 역회전) | 
| `D4` | `PIN_SW3` | 우측 스위치 | `INPUT_PULLUP`, `PCINT20` (부저 출력) | 
| `D5` | `PIN_MOTOR_PWMA` | TB6612FNG `PWMA` | Timer0 PWM 속도 제어 | 
| `D6` | `PIN_NEOPIXEL` | NeoPixel 16 LED 링 `IN` | `NEO_GRBW + NEO_KHZ800` | 
| `D7` | `PIN_MOTOR_AIN1` | TB6612FNG `AIN1` | 모터 방향 제어 1 | 
| `D8` | `PIN_MOTOR_AIN2` | TB6612FNG `AIN2` | 모터 방향 제어 2 | 
| `D9` | `PIN_SERVO` | SG90 서보모터 `Signal` | Timer1 `OC1A` Fast PWM (20 ms) | 
| `D10` | `PIN_SW4` | 좌측 스위치 | `INPUT_PULLUP`, `PCINT2` (모드 전환) | 
| `D11` | `PIN_ECHO` | HC-SR04 `Echo` | 초음파 수신 | 
| `D12` | `PIN_TRIG` | HC-SR04 `TRIG` | 초음파 송신 (10 us 펄스) | 
| `D13` | `PIN_MOTOR_STBY` | TB6612FNG `STBY` | 드라이버 활성화 | 
| `A0` | `PIN_POT` | 가변저항 와이퍼 | ADC 0 \~ 1023 (음량·서보) | 
| `A1` | `PIN_CDS` | CDS 조도센서 분압점 | `5V - CDS - A1 - 10kΩ - GND` | 
| `A2` | `PIN_BUZZER` | 수동 부저 `+` (`PC2`) | Timer2 CTC 440 Hz 음량 제어 | 
| `A3` | `PIN_LED` | 단색 LED 캐소드(`-`) | `5V - 330Ω - LED - A3` (Active Low) | 
| `A4` | `PIN_DHT` | DHT22 `S` | 온습도 데이터 | 
| `A5` | `PIN_RELAY` | 릴레이 모듈 `IN` | 트리거 점퍼 `H` (Active High) | 

### 4.2 전원 및 공통 GND 구성

* **UNO `5V`**: 가변저항, CDS, 단색 LED(`330 Ω`), DHT22, HC-SR04, NeoPixel, 릴레이 `DC+`, TB6612FNG `VCC`

* **외부 `+5V`**: SG90 서보모터 `VCC`, 릴레이 `COM` → 릴레이 `NO` → TB6612FNG `VM`

* **공통 `GND`**: 외부 전원 `GND`와 UNO `GND`를 반드시 하나로 묶어 모든 센서·구동부 기준 전위 통일

## 5. 빌드 및 실행 환경

* **보드**: Arduino UNO R3 (`ATmega328P`)

* **필수 라이브러리**:

  * `Adafruit NeoPixel`

  * `DHT sensor library` (Adafruit)

* **시리얼 모니터**: `9600 bps`