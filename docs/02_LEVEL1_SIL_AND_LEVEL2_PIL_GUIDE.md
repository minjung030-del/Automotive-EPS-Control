# Level 1 (C99 SIL) 설계 및 Level 2 (STM32 PIL/HIL) 확장 가이드

> 본 문서는 현재 완료된 **MIL(연속시간 MATLAB/Simulink 시뮬레이션)** 프로젝트를 **Level 2(STM32 보드 PIL/HIL)**까지 무리 없이 확장할 수 있도록, 먼저 **Level 1(하드웨어 독립 C99 제어기 + PC SIL 검증 환경)**을 어떻게 설계·구축해야 하는지, 그리고 그 위에 **Level 2(STM32 포팅 및 실시간 연동)**를 어떻게 올리는지 단계별로 정리한 실행 가이드입니다.

---

## 0. 전체 V-모델 확장 아키텍처

핵심 원칙은 **제어 알고리즘(`firmware/`)과 실행 환경(`sil/` 또는 `stm32/`)을 완전히 분리**하는 것입니다. Level 1에서 작성한 `eps_ctrl.c`를 **단 한 줄도 수정하지 않고** Level 2 STM32 프로젝트에 그대로 복사해 빌드할 수 있어야 합니다.

```text
[현재: Level 0 (MIL)]
  MATLAB/Simulink 연속시간(s-domain, ode45) 제어기 + 3차 선형 플랜트
        │
        ▼  (Tustin 1 kHz 이산화 + C99 포팅 + 안전/진단 인터페이스 추가)
[Level 1 (SIL)]
  PC 상에서 실제 C99 제어기(firmware/src/eps_ctrl.c) ↔ 3차 C 플랜트(RK4 0.1 ms) 검증
  - 연속 vs 이산 오차, 1-step(1 ms) MCU 연산 지연, 비선형 tanh 플랜트, Fail-safe 검증
        │
        ▼  (동일한 eps_ctrl.c를 STM32 CubeIDE 프로젝트로 복사)
[Level 2 (PIL / HIL)]
  STM32 MCU (1 ms TIM ISR / FreeRTOS Task + DWT WCET 측정)
      ▲                           │
      │ UART / CAN-FD (1 kHz)     ▼
  PC 실시간 Plant 시뮬레이터 (Python / Simulink)
```

---

## 1. Level 2 확장을 고려한 권장 폴더 구조

Level 1을 구축할 때부터 아래 디렉터리 구조를 잡아두면, Level 2에서 `firmware/` 폴더만 STM32 프로젝트로 공유(또는 서브모듈/복사)하면 됩니다.

```text
Automotive-EPS-Control/
├── firmware/                          # [Level 1 & Level 2 공용] 하드웨어 독립 C99 코어
│   ├── inc/
│   │   ├── eps_ctrl.h                 # 제어기 파라미터/상태/입출력/Fault 구조체 & API
│   │   └── eps_pil_proto.h            # Level 2 UART/CAN 공용 고정길이 바이너리 프레임 & CRC-16
│   └── src/
│       └── eps_ctrl.c                 # 1 kHz Tustin PI+Lead + Anti-windup + Fail-safe
├── sil/                               # [Level 1 전용] PC SIL 시뮬레이터 & 자동 검증
│   ├── eps_plant_sim.h / .c           # 3차 C-EPS 플랜트 (선형/비선형 tanh 선택, RK4 0.1 ms)
│   ├── sil_main.c                     # 6대 시나리오 + Fault 단위 테스트 + CSV 출력
│   ├── run_sil.py                     # GCC 자동 빌드 → 실행 → 연속 vs 이산 비교 그래프 생성
│   └── results/                       # SIL 정량 결과 CSV 및 비교 PNG
└── target_stm32/                      # [Level 2 추가 예정] STM32CubeIDE 보드 프로젝트
    ├── Core/                          # TIM 1 kHz ISR, UART/FDCAN DMA, DWT WCET 측정
    └── host_pil_runner.py             # PC Plant ↔ STM32 실시간 PIL/HIL 루프 스크립트
```

---

## 2. Level 1 구축 가이드 (1 kHz Tustin 이산화 + C99 SIL)

### 2.1 제어기 연속시간 → 이산시간 변환 (`Ts = 0.001 s`, `1 kHz`)

Stage 3-2 기준 제어기(`step3_bode_simulink.m`, `eps_multistep.m`)의 연속시간 구조는 다음과 같습니다.

- 파라미터: $K = 17.426434$, $\omega_i = 2.0\text{ rad/s}$, $\omega_z = 26/\sqrt{3} \approx 15.0111\text{ rad/s}$, $\omega_p = 26\sqrt{3} \approx 45.0333\text{ rad/s}$, $V_{\max} = 12.0\text{ V}$, $K_{aw} = 2.0\text{ s}^{-1}$
- 연속 방정식:
  $$e(t) = \theta_{\text{ref}}(t) - \theta_{\text{meas}}(t), \quad V(s) = \frac{1 + s/\omega_z}{1 + s/\omega_p} E(s)$$
  $$u_{\text{raw}}(t) = K\big(v(t) + x_I(t)\big), \quad u(t) = \text{sat}(u_{\text{raw}}(t), \pm V_{\max}), \quad \dot{x}_I = \omega_i v + \frac{K_{aw}}{K}(u - u_{\text{raw}})$$

**Tustin(쌍선형) 변환** $s = \frac{2}{T_s}\frac{1 - z^{-1}}{1 + z^{-1}}$ 을 적용하면 MCU에서 매 `1 ms`마다 아래 O(1) 연산만 수행하면 됩니다.

1. **Lead 보상기 계수 (초기화 시 1회 계산)**:
   $$b_0 = \frac{\omega_p(\omega_z T_s + 2)}{\omega_z(\omega_p T_s + 2)}, \quad b_1 = \frac{\omega_p(\omega_z T_s - 2)}{\omega_z(\omega_p T_s + 2)}, \quad a_1 = \frac{\omega_p T_s - 2}{\omega_p T_s + 2}$$
2. **매 1 ms 실행 수식 (`EPS_Ctrl_Step`)**:
   ```c
   e        = theta_ref - theta_meas;
   v        = b0 * e + b1 * e_prev - a1 * v_prev;
   xI_cand  = xI + 0.5f * wi * Ts * (v + v_prev);       // 사다리꼴 적분
   u_raw    = K * (v + xI_cand);
   u_cmd    = clampf(u_raw, -Vmax, +Vmax);              // +/- 12 V 포화
   xI_next  = xI_cand + (Kaw / K) * (u_cmd - u_raw) * Ts; // Back-calculation AW
   ```
   - 대수 루프(Algebraic Loop)가 없고 부동소수점 연산 약 15 FLOPs 수준이라 STM32 Cortex-M4/M7 FPU에서 **1 µs 미만**으로 실행됩니다.

### 2.2 Level 2 호환을 위한 C99 설계 규칙 (`firmware/`)
Level 1에서부터 아래 규칙을 지켜 작성해야 Level 2 보드 이식이 즉시 끝납니다.

1. **외부 의존성 제로**: `<stdint.h>`, `<stdbool.h>`, `<math.h>`만 사용 (`stdio.h`, `malloc`, OS API 금지).
2. **상태 구조체화**: 전역 변수 대신 `EPS_Ctrl_t` 구조체에 모든 상태(`e_prev`, `v_prev`, `x_int`, `fault_flags`, `state`)를 보관해 재진입성·단위테스트 용이성 확보.
3. **입출력 구조체 표준화**:
   - 입력(`EPS_CtrlInput_t`): `theta_ref_rad`, `theta_meas_rad`, `enable`, `fault_clear`
   - 출력(`EPS_CtrlOutput_t`): `v_cmd_v`, `v_unsat_v`, `err_rad`, `saturated`, `state`, `fault_flags`
4. **기초 Fail-safe / 진단 로직 내장**:
   - `NaN/Inf` 입력 감지 (`EPS_FAULT_NAN_INPUT`)
   - 조향각 센서·지령 물리 범위 이탈 감지 (`|theta| > 1.5 rad`, `EPS_FAULT_SENSOR_RANGE`)
   - 장시간 전압 포화 감시 (`sat_consec_ticks >= threshold`, `EPS_FAULT_SAT_TIMEOUT`)
   - Fault 발생 시 즉시 `v_cmd_v = 0.0f` 출력 및 내부 적분기 리셋 → `EPS_STATE_FAULT` 래치.

### 2.3 Level 1 SIL 검증 시나리오 체크리스트
PC에서 C 플랜트(3차 전기-기계 미분방정식, RK4 `0.1 ms` 서브스텝)와 `eps_ctrl.c`를 연결해 아래 6가지를 검증하고, 기존 MATLAB 연속 결과(`comparison_final.csv`)와 비교표로 정리합니다.

| # | 검증 시나리오 | 확인 목표 (PASS 기준) |
| :-: | :--- | :--- |
| 1 | **기준 Step (`0.20 rad`, 선형 플랜트)** | MATLAB 연속(`Tr=0.0602 s`, `Ts=0.2593 s`, `%OS=0.21%`, `10.46 V`) 대비 오차 최소화 확인 |
| 2 | **1-step MCU 연산 지연 (`1 ms` Delay)** | 실제 MCU의 ADC→ISR→PWM 1주기 지연 반영 시에도 `Ts ≤ 0.40 s`, `%OS ≤ 5%` 유지 확인 |
| 3 | **비선형 `tanh` 플랜트 직접 반영** | 선형화 근사 대신 `Tc*tanh(w/w0)`·`Tsat*tanh(th/th0)` 직접 적분 시에도 안정 추종 확인 |
| 4 | **대각도 포화 + Anti-windup (`0.50 rad`)** | `Kaw=0` vs `Kaw=2` 오버슈트 저감 재현 |
| 5 | **외란(`2.0 N·m`) · 100 Hz 노이즈 · 다단 추종** | 기존 Stage 3-2 정량 지표 재현 및 `Keq/Beq ±20%` 9조합 **9/9 PASS** |
| 6 | **Fail-safe 단위 테스트** | NaN, 센서 범위 초과, 장시간 포화 시 즉시 `0 V` 차단 및 `fault_clear` 복구 확인 |

---

## 3. Level 2 확장 가이드 (STM32 보드 PIL / HIL 구현)

Level 1 SIL이 전부 PASS하면, 실제 STM32 보드(예: NUCLEO-H753ZI / F401RE / F446RE 등)에 올려 **PIL(Processor-in-the-Loop)** 또는 **실시간 HIL(Hardware-in-the-Loop)**을 구성합니다.

### 3.1 하드웨어 구성 (가장 현실적이고 깔끔한 방식)
실제 자동차 EPS 모터 대신 **PC가 3차 C-EPS 물리 플랜트 역할**을 하고, **STM32가 실제 EPS ECU 역할**을 맡습니다.

```text
┌─────────────────────────────┐      UART (921,600 bps)      ┌──────────────────────────────┐
│  PC (Host Plant Simulator)  │ ───  or CAN-FD (1~2 Mbps) ──▶│  STM32 Board (EPS ECU)       │
│                             │  [seq, theta_ref, theta_meas]│  - TIM 1 kHz (1 ms) 주기 실행│
│  - 3차 C-EPS Plant (RK4)    │                              │  - firmware/src/eps_ctrl.c   │
│  - 노면 외란 / 100 Hz 노이즈│ ◀─────────────────────────── │  - DWT->CYCCNT WCET 측정     │
│  - SIL vs PIL 파형 비교 로깅│  [seq, v_cmd, exec_us, fault]│  - Fail-safe & Watchdog      │
└─────────────────────────────┘                              └──────────────────────────────┘
```

### 3.2 PC ↔ STM32 공용 바이너리 프로토콜 설계 (`eps_pil_proto.h`)
문자열(`printf`/`scanf`) 파싱은 지연과 지터가 크므로, Level 1에서부터 **고정 길이 Little-Endian 바이너리 프레임 + CRC-16/CCITT-FALSE**를 정의해 둡니다.

- **Host → STM32 명령 프레임 (20 Bytes)**:
  `[SOF 0xAA55 (2B)] [seq (2B)] [theta_ref (4B float)] [theta_meas (4B float)] [t_load (4B float)] [flags (2B)] [CRC16 (2B)]`
- **STM32 → Host 응답 프레임 (24 Bytes)**:
  `[SOF 0x55AA (2B)] [seq (2B)] [v_cmd (4B float)] [v_unsat (4B float)] [exec_time_us (4B uint32)] [fault_flags (4B)] [state (1B)] [saturated (1B)] [CRC16 (2B)]`

> **통신 속도 산정**: UART `921,600 bps` 기준 24 Bytes 전송 시간 ≈ `0.26 ms` → 왕복 전송 + MCU 연산(`~1 µs`) 합계가 `1 ms` 주기 내에 여유 있게 들어옵니다. CAN-FD(`2 Mbps`) 사용 시 더욱 여유롭습니다.

### 3.3 STM32 펌웨어 구현 단계 (STM32CubeIDE)

1. **파일 가져오기**: `firmware/inc/eps_ctrl.h`, `firmware/inc/eps_pil_proto.h`, `firmware/src/eps_ctrl.c`를 CubeIDE 프로젝트에 그대로 복사.
2. **주변장치 설정 (`.ioc`)**:
   - **FPU 활성화**: Single-precision FPU ON (`-mfpu=fpv4-sp-d16` 또는 `fpv5-d16`, `-mfloat-abi=hard`).
   - **통신**: UART DMA + IDLE 인터럽트(921,600 bps) 또는 FDCAN RX FIFO0 인터럽트.
   - **타이머**: `TIMx` `1 kHz (1 ms)` 주기 인터럽트(실시간 HIL 모드) 또는 프레임 수신 트리거(결정론적 PIL 스텝-락 모드).
3. **실행시간(WCET) 계측 (`DWT->CYCCNT`)**:
   ```c
   uint32_t t0 = DWT->CYCCNT;
   EPS_Ctrl_Step(&g_eps_ctrl, &in, &out);
   uint32_t cycles = DWT->CYCCNT - t0;
   resp.exec_time_us = cycles / (SystemCoreClock / 1000000U);
   ```
   - `CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;`로 초기화하면 나노초 정밀도로 제어기 실행 시간을 측정할 수 있습니다.
4. **통신 타임아웃 Watchdog (Fail-safe)**:
   - `1 ms` 타이머에서 최근 유효 프레임 수신 후 `10 ms` 이상 경과 시 `EPS_FAULT_COMM_TIMEOUT`을 세우고 출력을 즉시 `0 V`로 차단합니다.

### 3.4 Level 2 최종 검증 항목 (포트폴리오/면접 핵심 근거)

Level 2 완료 시 아래 4가지 데이터를 리포트와 README에 추가하면 전장 임베디드 직무에서 매우 강력한 차별화가 됩니다.

1. **MIL vs SIL vs PIL 파형 정합성**: 연속시간 MATLAB(MIL), PC C99(SIL), 실제 STM32(PIL) 출력 전압 및 조향각 오차가 `< 10⁻³ rad` 이내로 일치함을 그래프로 제시.
2. **MCU 실시간성 지표**: STM32에서의 `EPS_Ctrl_Step()` 평균 실행시간 및 **WCET(최악 실행시간)**, 1 ms 주기 대비 CPU 점유율(`< 1%`), 통신 왕복 지터 분포.
3. **Fault Injection 검증 로그**:
   - PC에서 의도적으로 센서 범위 초과(`2.0 rad`), CRC 손상 프레임, 통신 두절(`> 10 ms`)을 주입했을 때 STM32가 `1 ms` 이내에 `EPS_STATE_FAULT`로 천이하고 `v_cmd = 0 V`를 출력하는 파형.
4. **CAN-FD 확장(선택)**: 기존 RC카 프로젝트와 연계해 `0x20x` 계열 CAN-FD ID로 조향각 명령/피드백을 송수신하면 실제 차량 E/E 아키텍처와 동일한 구조를 재현할 수 있습니다.

---

## 4. 단계별 추천 작업 순서 요약

1. **Step A (Level 1 — 반나절~1일)**: `firmware/inc/eps_ctrl.h`, `firmware/src/eps_ctrl.c`, `sil/` 구축 → GCC로 빌드해 MIL vs SIL 정량 비교표·그래프 확보.
2. **Step B (Level 2 PIL — 1~2일)**: STM32 보드에 `eps_ctrl.c` 복사 + UART DMA 프레임 송수신 + `DWT->CYCCNT` WCET 측정 → PC Python 플랜트와 스텝-락 PIL 실행 후 SIL vs PIL 일치 검증.
3. **Step C (Level 2 고도화 — 선택)**: `1 ms` TIM ISR 실시간 HIL 전환 + 통신 타임아웃/센서 Fault Injection 시나리오 로그 확보 → README 및 면접 자료 반영.
