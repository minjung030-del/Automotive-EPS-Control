# 12V Automotive Column-Type EPS Steering Angle Control & Robustness Verification

> **12V 승용차 컬럼형 전동식 조향장치(C-EPS) 동역학 모델링 · Simulink 물리 플랜트 구축 · 제어기(근궤적 vs 보드선도) 비교 검증**  
> **개발 환경**: MATLAB / Simulink (SISO 선형화 · Root Locus · Bode Plot · Nonlinear/Constraint Simulink Verification)  
> **일괄 재현**: [`run_all.m`](run_all.m) 단일 Batch 스크립트로 전 단계(Stage 1–4) 그래프 및 CSV 결과 자동 생성

---

## 1. 프로젝트 개요

차량의 전동화 및 ADAS·Steer-by-Wire 적용이 확대됨에 따라, 전동식 조향장치(EPS)는 목표 조향각을 신속·정확하게 추종하는 동시에 **12 V 배터리 전압 포화(`±12 V`), 노면 요철 충격 외란(`2.0 N·m`), 고주파 센서 노이즈(`100 Hz`), 기구부 강성·마찰 변동(`±20%`)**을 안정적으로 견뎌야 합니다.

본 프로젝트는 12 V 승용차 컬럼형 EPS(정격 ~500 W, 감속비 `N = 16.5`)를 물리 지배방정식에서 출발해 선형화·전달함수 유도 → Simulink 물리 플랜트 검증 → **근궤적(PID+Lag)** 및 **보드선도(PI+Lead)** 두 이론 설계 기법 비교 → 현실 제약 조건 강인성 검증까지 전 과정을 재현 가능한 파이프라인으로 구현했습니다.

* **공식 최종 설계 보고서 (23p, 학번 마스킹 공개본)**: [`docs/최종설계보고서_Public.docx`](docs/최종설계보고서_Public.docx)

---

## 2. 물리 모델링 및 Simulink 플랜트 검증 (Stage 1)

* **비선형 요소 원점 선형화**: DC 보조모터 전기자 회로(KVL)와 조향 컬럼 회전 운동방정식에 비선형 쿨롱 마찰 및 타이어 복원 토크(`tanh`)를 포함하고, 직진 평형점 근방 1차 테일러 전개로 3차 전압 전달함수 $G_p(s)$ 및 노면 외란 전달함수 $G_d(s)$를 유도했습니다 ([`params_eps.m`](params_eps.m), [`step1_modeling.m`](step1_modeling.m)).
* **Simulink 플랜트 정합성 검증**: 제어기를 제외한 기본 물리 플랜트([`eps_plant.slx`](eps_plant.slx), [`build_eps_plant.m`](build_eps_plant.m))를 구축해 MATLAB 이론 전달함수 응답과 **최대 오차 $< 10^{-4}\text{ rad}$** 일치를 확인했습니다.
* **미보상(C=1) 한계 규명**: Step 정상상태 오차 **63.81%**, `2.0 N·m` 노면 외란 이탈 **-0.1577 rad**로 보상기 설계의 필요성을 정량 확인했습니다.

| 비선형 마찰·복원토크 원점 선형화 (`Fig1_1`) | Simulink 물리 플랜트 vs 전달함수 검증 (`Fig1_5`) |
| :---: | :---: |
| ![비선형 선형화](figures/Fig1_1_linearization.png) | ![Simulink vs TF](figures/Fig1_5_simulink_vs_tf.png) |

---

## 3. 제어기 설계 및 동일 조건 종합 비교 (Stage 2–4)

기준 입력: Step `0.20 rad` (약 11.5°), Ramp `0.50 rad/s`, 노면 외란 `t = 1.5 s`에 `2.0 N·m` 계단 토크 ([`step4_compare.m`](step4_compare.m), [`comparison_final.csv`](comparison_final.csv)).

| 성능 지표 | 설계 목표 | 미보상 (`C=1`) | 근궤적 (`PID+Lag`) | 보드선도 (`PI+Lead`) |
| :--- | :---: | :---: | :---: | :---: |
| **상승 시간 ($T_r$)** | $\le 0.15\text{ s}$ | — | **0.026 s** | **0.060 s** |
| **정착 시간 ($T_s$, 2%)** | $\le 0.40\text{ s}$ | — | **0.088 s** | **0.259 s** |
| **최대 오버슈트 (%OS)** | $\le 5.0\%$ | 0% | **3.89%** | **0.21%** |
| **Step 정상상태 오차** | `0%` | 63.81% | **0.036%** | **0.002%** |
| **Ramp 정상상태 오차** | $\le 2.0\%$ | $\infty$ | **1.25%** | 12.65% |
| **위상 여유 (PM)** | $\ge 50^\circ$ | $\infty$ | **65.53°** | **77.65°** |
| **이득 여유 (GM)** | $\ge 10\text{ dB}$ | 47.98 dB | **19.18 dB** | **19.44 dB** |
| **외란 최대 이탈 / 회복** | $\le 0.50\text{ s}$ | `-0.1577 rad` | **`-0.0077 rad` / `0.314 s`** | `-0.0174 rad` / `1.024 s` |
| **선형 최대 인가 전압** | **$\le 12\text{ V}$** | 0.20 V | 64.87 V *(포화)* | **10.46 V *(무포화)*** |

### 핵심 공학적 결론 (Trade-off 및 현실 제약 대응)
* **근궤적 (`PID+Lag`)**: 대역폭이 넓어 빠른 추종($T_s = 0.088\text{ s}$), Ramp 오차 `1.25%`, 외란 회복 `0.314 s` 및 기구부 강성·감쇠 `±20%` 변동 **9개 조합 전원 PASS**([`verification.csv`](verification.csv))를 달성했으나, 급조향 시 선형 요구 전압이 `64.87 V`에 달해 12 V 포화 대책이 필수적입니다.
* **보드선도 (`PI+Lead`)**: `0.20 rad` 기준 최대 전압 **10.46 V 무포화**, 오버슈트 **0.21%**, 위상 여유 **77.65°**로 12 V 배터리 제약과 안정성 여유가 매우 우수하며, 대각도(`1.0 rad`) 포화 구간에서 **Back-calculation Anti-windup(`Kaw=2`)** 적용 시 오버슈트 **88.8% 저감**, **100 Hz 미분 필터** 적용 시 고주파 측정 노이즈 **92.97% 억제** 효과를 확인했습니다.

![최종 종합 비교](figures/Fig4_1_final_comparison.png)

| 근궤적 설계 (`locus.png`) | 강성·감쇠 ±20% 변동 9조합 응답 (`responses.png`) |
| :---: | :---: |
| ![근궤적](locus.png) | ![강인성 응답](responses.png) |

---

## 4. 저장소 구조 및 실행 방법

```text
Automotive-EPS-Control/
├── run_all.m                      # Stage 1~4 전체 통합 Batch 실행 스크립트
├── params_eps.m                   # 12V C-EPS 공통 물리 파라미터 및 선형화 계수
├── step1_modeling.m               # Stage 1: 전달함수 유도 및 개루프/미보상 분석
├── build_eps_plant.m              # Stage 1: Simulink 물리 플랜트 생성 및 오차 검증
├── eps_plant.slx                  # 기본 EPS 물리 플랜트 Simulink 모델
├── step2_root_locus.m             # Stage 2: 근궤적(PID+Lag) 설계 및 ±20% 9조합 검증
├── private/                       # Stage 2 설계·검증 보조 함수 모음
├── step3_bode_simulink.m          # Stage 3: 보드선도(PI+Lead) 설계
├── eps_saturation.m / eps_disturbance.m / eps_dfltr.m / eps_antiwindup.m / eps_multistep.m
├── eps_simulink*.slx              # 현실 제약 조건(포화/외란/필터/Anti-windup) Simulink 모델
├── step4_compare.m                # Stage 4: 미보상 vs 근궤적 vs 보드선도 동일 조건 종합 비교
├── figures/                       # Stage 1~4 자동 생성 결과 그래프
├── *.csv / controller.mat         # 정량 비교 및 파라미터 변동 검증 결과 데이터
└── docs/최종설계보고서_Public.docx  # 최종 설계 보고서 (23p, 학번 마스킹 공개본)
```

### MATLAB 실행 방법
```matlab
% MATLAB Command Window에서 프로젝트 루트 폴더로 이동 후 실행
run_all
```
* 특정 단계만 실행하려면 `run_all.m` 상단의 `RUN_STAGES = [1 2 3 4];` 배열에서 원하는 단계만 선택해 실행할 수 있습니다.
