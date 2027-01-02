# 12V Automotive Column-Type EPS Steering Angle Control & Robustness Verification

> **12V 승용차 컬럼형 전동식 조향장치(C-EPS) 동역학 모델링 · Simulink 물리 플랜트 구축 · 제어기(근궤적 vs 보드선도) 비교 및 현실 제약 강인성 검증**  
> **개발 환경**: MATLAB / Simulink (SISO 원점 선형화 · Root Locus · Bode Plot · Nonlinear/Constraint Simulink Verification)  
> **일괄 재현**: [`run_all.m`](run_all.m) 단일 Batch 스크립트로 전 단계(Stage 1–4) 그래프 및 CSV 결과 자동 생성  
> **공식 최종 설계 보고서 (23p, 개인정보 마스킹 공개본)**: [`docs/최종설계보고서_Public.docx`](docs/최종설계보고서_Public.docx)

---

## 1. 프로젝트 개요 및 정량 설계 목표

차량의 전동화 및 ADAS·Steer-by-Wire 적용이 확대되면서, 전동식 조향장치(EPS)는 목표 조향각을 신속·정확하게 추종하는 동시에 **12 V 배터리 전압 포화**(`±12 V`), **노면 요철 충격 외란**(`2.0 N·m`), **고주파 센서 노이즈**(`100 Hz`), **기구부 강성·마찰 변동**(`±20%`)을 안정적으로 견뎌야 합니다.

본 프로젝트는 12 V 승용차 컬럼형 EPS(정격 ~500 W, 감속비 `N = 16.5`, 구속 최대 전류 `60 A` / 최대 보조토크 `54.45 N·m`)를 지배방정식에서 출발해 선형화·전달함수 유도 → Simulink 물리 플랜트 정합성 검증 → **근궤적(`PID+Lag`)** 및 **보드선도(`PI+Lead`)** 두 이론 설계 기법 구현 → 5대 현실 제약 조건 검증 및 동일 조건 종합 비교까지 전 과정을 재현 가능한 파이프라인으로 완성했습니다.

| 성능 지표 | 정량 설계 목표 | 현실적 규격 설정 근거 |
| :--- | :---: | :--- |
| **폐루프 안정성** | 모든 폐루프 극점 LHP 위치 | 고차 폐루프 시스템의 BIBO 안정성 보장 |
| **상승 시간 ($T_r$)** | $\le 0.15\text{ s}$ | 운전자가 조향 응답 지연을 체감하지 않는 반응성 |
| **정착 시간 ($T_s$, 2%)** | $\le 0.40\text{ s}$ | 차선 변경(0.20 rad) 직후 차체 거동 신속 안정화 |
| **최대 오버슈트 (%OS)** | $\le 5.0\%$ | 과조향(Oversteer) 방지 및 웜기어 충격 최소화 |
| **정상상태 오차 ($e_{ss}$)** | Step `0%` / Ramp $\le 2.0\%$ | 직진·선회 정밀도 및 연속 조향(0.50 rad/s) 추종 |
| **노면 외란 억제** | 정상편차 `0`, ±2% 회복 $\le 0.50\text{ s}$ | `t = 1.5 s`에 `2.0 N·m` 노면 충격 인가 시 신속 복귀 |
| **주파수 안정성 여유** | `PM ≥ 50°` / `GM ≥ 10 dB` | 차속·노면 마찰계수 변화에 따른 모델 불확실성 대응 |
| **현실 제약 및 강인성** | `±12 V` 제한, `Keq·Beq ±20%` 안정 | 차량 12 V 배터리 포화, 100 Hz 노이즈, 마찰 변동 대응 |

---

## 2. 물리 모델링 · 선형화 및 Simulink 플랜트 검증 (Stage 1)

### 2.1 지배방정식 및 원점 선형화 (`params_eps.m`, `step1_modeling.m`)
DC 보조모터 전기자 회로(KVL)와 조향 출력축 회전 운동방정식에 비선형 쿨롱 마찰 $`T_{\text{fric,nl}}(\dot{\theta}_{\text{out}}) = T_c\tanh(\dot{\theta}_{\text{out}}/\omega_0)`$ 및 타이어 복원 토크 $`T_{\text{sat,nl}}(\theta_{\text{out}}) = T_{\text{sat,max}}\tanh(\theta_{\text{out}}/\theta_0)`$ 를 반영하고, 직진 평형점 근방에서 $`\tanh(x) \approx x`$ 1차 테일러 선형화를 적용해 3차 전압 전달함수 $`G_p(s)`$ 와 노면 외란 전달함수 $`G_d(s)`$ 를 유도했습니다.

$$G_p(s) = \frac{\Theta_{\text{out}}(s)}{V_a(s)} = \frac{0.9075}{1.0823\times 10^{-4}s^3 + 0.02736s^2 + 0.9063s + 1.600} = \frac{8384.92}{(s+214.02)(s+36.93)(s+1.87)}$$

$$G_d(s) = \frac{\Theta_{\text{out}}(s)}{T_{\text{load}}(s)} = \frac{-(0.0008s + 0.20)}{1.0823\times 10^{-4}s^3 + 0.02736s^2 + 0.9063s + 1.600}$$

| 주요 물리량 | 설정값 | 주요 물리량 | 설정값 |
| :--- | :--- | :--- | :--- |
| 전기자 저항 / 인덕턴스 ($R_a / L_a$) | `0.20 Ω` / `0.8 mH` | 감속비 ($N$) / 전압 제한 ($V_{\max}$) | `16.5` / `±12.0 V` |
| 토크·역기전력 상수 ($K_t, K_e$) | `0.055 N·m/A` | 비선형 마찰 ($T_c, \omega_0 \rightarrow B_{nl}$) | `0.06 N·m, 0.30 rad/s → 0.20` |
| 출력축 환산 관성·감쇠·강성 ($J_{eq}, B_{eq}, K_{eq}$) | `0.1353 / 0.3817 / 8.0` (SI) | 타이어 복원토크 ($T_{\text{sat,max}}, \theta_0$) | `4.0 N·m, 0.50 rad → Keq=8.0` |

![Simulink 기본 물리 플랜트 구조](figures/Fig1_0_simulink_eps_plant.png)

| 비선형 마찰·복원토크 원점 선형화 (`Fig1_1`) | 개루프 극점: 3차 원모델 vs 2차 근사 (`Fig1_2`) |
| :---: | :---: |
| ![비선형 선형화](figures/Fig1_1_linearization.png) | ![개루프 극점](figures/Fig1_2_openloop_poles.png) |
| **개루프 Step 응답 및 Bode 선도 (`Fig1_3`)** | **미보상(C=1) Step 오차 63.81% 및 외란 이탈 (`Fig1_4`)** |
| ![개루프 응답](figures/Fig1_3_openloop_step_bode.png) | ![미보상 한계](figures/Fig1_4_uncompensated_baseline.png) |

### 2.2 Simulink 플랜트 정합성 검증 (`build_eps_plant.m`, `eps_plant.slx`)
* 제어기를 제외한 기본 물리 플랜트(`eps_plant.slx`)의 전압 입력($`G_p`$) 및 외란 토크($`G_d`$) 경로 모두 MATLAB 이론 전달함수 응답과 **최대 오차** $`< 10^{-4}\text{ rad}`$ 일치를 검증했습니다.

![Simulink 물리 플랜트 vs 전달함수 일치 검증](figures/Fig1_5_simulink_vs_tf.png)

---

## 3. 근궤적(Root Locus) 기반 PID+Lag 설계 및 강인성 검증 (Stage 2)

* 초기 PI 제어기($s_d = -10 \pm 10j$)의 초과율 `27.01%` 원인을 부분분수 잔여계수로 규명한 뒤, 플랜트의 느린 극점(`-1.8703`, `-36.9335`) 상쇄 + `250 rad/s` 미분 필터 + 4배 Lag 보상기 `(s + 4/3)/(s + 1/3)`을 직렬 결합해 **6차 폐루프 전 극점 LHP 안정** (`Krl = 324.3591`, `-z = -36.3760`)을 달성했습니다 ([`stage2_root_locus/step2_root_locus.m`](stage2_root_locus/step2_root_locus.m)).
* 기구부 강성($K_{eq}$)과 감쇠($B_{eq}$)를 각각 `80% / 100% / 120%`로 동시 변동시킨 **9개 조합 강인성 검증 전원 PASS** (`9/9`, 최악 `%OS = 4.817% ≤ 5%`, `Ts = 0.2555 s ≤ 0.40 s`, `Ramp 오차 = 1.498% ≤ 2%`, [`stage2_root_locus/verification.csv`](stage2_root_locus/verification.csv)).

| P · PI · PID · 최종 PID+Lag 근궤적 (`locus.png`) | Step · Ramp 추종 응답 비교 (`comparison.png`) |
| :---: | :---: |
| ![근궤적](stage2_root_locus/locus.png) | ![Step Ramp 비교](stage2_root_locus/comparison.png) |

![강성·감쇠 ±20% 변동 9조합 강인성 응답](stage2_root_locus/responses.png)

---

## 4. 보드선도(Bode Plot) 기반 PI+Lead 6단계 반복 설계 (Stage 3-1)

* 실제 12 V 차량 배터리 전압 제한과 주파수 여유(`PM ≥ 50°`, `GM ≥ 10 dB`)를 동시 충족하기 위해 **6단계 반복 설계**를 수행했습니다 ([`stage3_bode_simulink/step3_bode_simulink.m`](stage3_bode_simulink/step3_bode_simulink.m)).
* 최종 6차 제어기($`K = 17.4264`$, $`\omega_c = 26\text{ rad/s}`$, $`\omega_i = 2.0`$, $`\omega_z = 15.01`$, $`\omega_p = 45.03\text{ rad/s}`$, Lead 극점/영점비 `3`)로 **PM `77.65°` · GM `19.44 dB` · 최대 요구 전압 `10.46 V`**(12 V 무포화) · **`%OS 0.21%`** 성능을 달성했습니다.

![미보상 vs 최종 6차 PI+Lead 보드선도](figures/Fig2_4_bode_before_after.png)

---

## 5. Simulink 5대 현실 제약 조건 검증 (Stage 3-2)

`eps_plant.slx`에 6차 PI+Lead 제어기를 결합해 차량 전장 환경의 5가지 현실 제약을 개별 검증했습니다.

| 검증 항목 | 스크립트 / 모델 | 핵심 정량 결과 |
| :--- | :--- | :--- |
| **±12 V 전압 포화** | `eps_saturation.m` / `eps_simulink.slx` | `0.20 rad`: `10.46 V` 무포화 / `0.50 rad`: `26.14 V → 12 V` 포화 후에도 안정 수렴(`%OS 1.78%`) |
| **노면 부하 외란 (2.0 N·m)** | `eps_disturbance.m` / `eps_simulink_disturbance.slx` | 최대 이탈 `0.01739 rad`(약 1.0°), `t=3s` 잔여오차 `0.00153 rad` (±2% 회복 `1.023 s`) |
| **미분 필터 노이즈 억제** | `eps_dfltr.m` / `eps_simulink_dfltr.slx` | `100 Hz` 측정 노이즈 인가 시 전압 표준편차 `0.5246 V → 0.0369 V` (**92.97% 억제**) |
| **Anti-windup (`Kaw=2`)** | `eps_antiwindup.m` / `eps_simulink_antiwindup.slx` | `0.50 rad` 포화 구간 오버슈트 `1.775% → 0.198%` (**88.8% 저감**), 정상오차 개선 |
| **반복 다단 목표각 추종** | `eps_multistep.m` | `[0→0.1→0.2→-0.1→-0.2→0] rad` 급반전(`-14.9 V → -12 V`, 8 ms 포화)에서 AW 적용 시 `%OS 0.311%` |

| ±12 V 전압 포화 비교 (`Fig3_1`) | 2.0 N·m 노면 부하 외란 억제 (`Fig3_2`) |
| :---: | :---: |
| ![전압 포화](figures/Fig3_1_saturation.jpg) | ![노면 외란](figures/Fig3_2_disturbance.png) |
| **100 Hz 미분 필터 노이즈 억제 -92.97% (`Fig3_3`)** | **Back-calculation Anti-windup -88.8% (`Fig3_4`)** |
| ![미분 필터](figures/Fig3_3_dfltr.png) | ![Anti-windup](figures/Fig3_4_antiwindup.jpg) |

![반복 다단 목표각 추종 Case 1~3 비교](figures/Fig3_5_multistep.png)

---

## 6. 동일 조건 종합 비교 및 공학적 결론 (Stage 4)

기준 입력: Step `0.20 rad`, Ramp `0.50 rad/s`, 노면 외란 `2.0 N·m @ t = 1.5 s` ([`stage4_compare/step4_compare.m`](stage4_compare/step4_compare.m), [`stage4_compare/comparison_final.csv`](stage4_compare/comparison_final.csv)).

| 성능 지표 | 설계 목표 | 미보상 (`C=1`) | 근궤적 (`PID+Lag`) | 보드선도 (`PI+Lead`) |
| :--- | :---: | :---: | :---: | :---: |
| **상승 시간 ($T_r$)** | $\le 0.15\text{ s}$ | 미도달 | **0.0260 s** | **0.0602 s** |
| **정착 시간 ($T_s$, 2%)** | $\le 0.40\text{ s}$ | 미정착 | **0.0876 s** | **0.2593 s** |
| **최대 오버슈트 (%OS)** | $\le 5.0\%$ | 0.00% | **3.89%** | **0.21%** |
| **Step 정상상태 오차** | `0%` | 63.81% | **0.00%** | **0.00%** |
| **속도 오차 상수 ($K_v$)** | $\ge 125\text{ s}^{-1}$ | 0 | **200.26** | 19.77 |
| **Ramp 오차율 (0.20 rad 기준)** | $\le 2.0\%$ | 발산 | **1.25%** | 12.65% *(기울기 기준 5.06%)* |
| **위상 여유 (PM) / 이득 여유 (GM)** | `≥ 50° / ≥ 10 dB` | `∞ / 47.98 dB` | **65.53° / 19.18 dB** | **77.65° / 19.44 dB** |
| **외란 최대 이탈 / ±2% 회복** | $\le 0.50\text{ s}$ | `-0.1577 rad` | **`-0.0077 rad` / `0.3140 s`** | `-0.0174 rad` / `1.0235 s` |
| **초기 요구 최대 전압** | **$`\le 12.0\text{ V}`$** | 0.20 V | 64.87 V *(12 V 초과)* | **10.46 V** *(무포화)* |

![최종 종합 비교](figures/Fig4_1_final_comparison.png)

* **Trade-off 분석 및 향후 개선 방향**:
  * **PI+Lead+Lag 통합 보상기**: 보드선도 제어기의 `10.46 V` 무포화·노이즈 억제 특성은 유지하면서 저주파 대역에만 Lag 보상기를 직렬 추가해 $K_v$·외란 회복을 동시 개선 가능
  * **2-DOF 피드포워드 & 외란 관측기(DOB)**: 기준 입력 Pre-filter와 외란 관측기를 도입해 추종 응답과 외란 억제를 독립적으로 최적화 가능
  * **비선형 실차 플랜트 및 MCU 이산화**: 웜기어 백래시·`tanh` 비선형 항 직접 반영 및 Tustin 변환 기반 1 ms MCU 이산 제어기 확장 가능

---

## 7. 저장소 구조 및 MATLAB Batch 실행 방법

```text
Automotive-EPS-Control/
├── run_all.m                                  # Stage 1~4 전 단계 통합 Batch 실행 스크립트
├── params_eps.m                               # 전 단계 공통 12V C-EPS 물리 파라미터·전달함수(Gp, Gd)
├── stage1_modeling/                           # Stage 1: 물리 모델링·선형화 및 기본 Simulink 플랜트
│   ├── step1_modeling.m
│   ├── build_eps_plant.m
│   └── eps_plant.slx
├── stage2_root_locus/                         # Stage 2: 근궤적(PID+Lag) 설계 및 ±20% 9조합 강인성 검증
│   ├── step2_root_locus.m
│   ├── private/                               # Stage 2 설계·검증 보조 함수 모음
│   ├── controller.mat
│   ├── comparison.csv / poles.csv / trial.csv / verification.csv
│   └── locus.png / comparison.png / responses.png
├── stage3_bode_simulink/                      # Stage 3: 보드선도(PI+Lead) 및 5대 현실 제약 Simulink 검증
│   ├── step3_bode_simulink.m
│   ├── eps_saturation.m / eps_disturbance.m / eps_dfltr.m / eps_antiwindup.m / eps_multistep.m
│   └── eps_simulink*.slx
├── stage4_compare/                            # Stage 4: 미보상 vs 근궤적 vs 보드선도 동일 조건 종합 비교
│   ├── step4_compare.m
│   └── comparison_final.csv
├── figures/                                   # Stage 1~4 대표 보고서용 그래프 및 Simulink 블록도
└── docs/                                      # 최종 설계 보고서 및 시스템/SIL·PIL 확장 가이드
    ├── 최종설계보고서_Public.docx
    ├── 01_SYSTEM_OVERVIEW.md
    └── 02_LEVEL1_SIL_AND_LEVEL2_PIL_GUIDE.md
```

```matlab
% MATLAB Command Window에서 프로젝트 루트 폴더로 이동 후 실행
run_all   % Stage 1 -> 2 -> 3 -> 4 전 단계 일괄 실행 (특정 단계만 실행 시 RUN_STAGES 수정)
```
