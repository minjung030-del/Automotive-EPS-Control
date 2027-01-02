% run_all.m
% 2026 제어공학응용 Term Project (23조) 통합 Batch 실행 스크립트
% 과제명: 전동식 조향장치(EPS)의 조향각 추종 제어기 설계 및 외란·강인성 검증
%
% [사용 방법]
% - 전체 단계(1 -> 2 -> 3 -> 4)를 한 번에 실행하려면 Command Window에서 `run_all` 입력
% - 특정 단계만 골라서 실행하려면 아래 RUN_STAGES 배열을 수정 후 실행
%     1: 파트 1 - EPS 모델링·선형화, 개루프 분석 및 기본 Simulink 플랜트 검증
%     2: 파트 2 - 근궤적(Root Locus) 기반 PID+Lag 이론 설계 및 파라미터 변동(9조합) 검증
%     3: 파트 3 - 보드선도(Bode) 기반 PI+Lead 설계 및 Simulink 현실 조건(포화/외란/필터/AW/다단) 검증
%     4: 최종 통합 - 미보상 vs 근궤적(PID+Lag) vs 보드선도(PI+Lead) 동일 조건 종합 비교

%% 실행 설정
clear; clc; close all;
bdclose('all');

RUN_STAGES = [1 2 3 4];  % 실행할 단계 선택 (기본값: 전 단계 일괄 실행)
BATCH_MODE = true;       % 하위 스크립트에서 clear/close all이 Batch 상태를 지우지 않도록 설정

rootDir = fileparts(mfilename('fullpath'));
if isempty(rootDir), rootDir = pwd; end
cd(rootDir);
addpath(rootDir, ...
    fullfile(rootDir, 'stage1_modeling'), ...
    fullfile(rootDir, 'stage2_root_locus'), ...
    fullfile(rootDir, 'stage3_bode_simulink'), ...
    fullfile(rootDir, 'stage4_compare'));

fprintf('=================================================================\n');
fprintf('  2026 제어공학응용 Term Project (23조) Batch 실행 시작\n');
fprintf('  실행 단계: [%s]\n', num2str(RUN_STAGES));
fprintf('=================================================================\n\n');

%% [Stage 1] 파트 1: EPS 모델링, 개루프 분석 및 기본 플랜트 Simulink 검증
if ismember(1, RUN_STAGES)
    fprintf('>>> [Stage 1] 파트 1 실행: 모델링 및 기본 EPS 플랜트 검증\n');
    step1_modeling;
    build_eps_plant;
    bdclose('all');
    fprintf('>>> [Stage 1] 완료\n\n');
end

%% [Stage 2] 파트 2: 근궤적 기반 PID+Lag 설계 및 강성·감쇠 파라미터 변동 검증
if ismember(2, RUN_STAGES)
    fprintf('>>> [Stage 2] 파트 2 실행: 근궤적 제어기 설계 및 9개 조합 검증\n');
    params_eps;
    step2_root_locus;
    fprintf('>>> [Stage 2] 완료 (controller.mat, locus/comparison/responses.png 갱신)\n\n');
end

%% [Stage 3] 파트 3: 보드선도 기반 PI+Lead 설계 및 Simulink 현실 조건 검증
if ismember(3, RUN_STAGES)
    fprintf('>>> [Stage 3] 파트 3 실행: 보드선도 제어기 설계 및 Simulink 검증\n');

    % 3-1. 보드선도 기반 PI+Lead 보상기 설계 및 controller_bode.mat 저장
    fprintf('  [3-1] Bode 기반 PI+Lead 보상기 설계 (step3_bode_simulink.m)\n');
    step3_bode_simulink;

    % 3-2. ±12V 전압 포화 적용 전/후 비교
    fprintf('  [3-2] 전압 포화 비교 (eps_saturation.m)\n');
    eps_saturation;
    bdclose('all');

    % 3-3. 노면 부하 토크 외란(2.0 N*m) 억제 검증
    fprintf('  [3-3] 노면 부하 외란 검증 (eps_disturbance.m)\n');
    eps_disturbance;
    bdclose('all');

    % 3-4. 미분 필터(고주파 노이즈 억제) 검증
    fprintf('  [3-4] 미분 필터 검증 (eps_dfltr.m)\n');
    eps_dfltr;
    bdclose('all');

    % 3-5. Anti-windup(Back-calculation, Kaw=2) 적용 전/후 비교
    fprintf('  [3-5] Anti-windup 검증 (eps_antiwindup.m)\n');
    eps_antiwindup;
    bdclose('all');

    % 3-6. 반복 다단 목표각 추종 시뮬레이션 (Case 1~3 비교)
    fprintf('  [3-6] 반복 다단 목표각 추종 검증 (eps_multistep.m)\n');
    eps_multistep;

    fprintf('>>> [Stage 3] 완료\n\n');
end

%% [Stage 4] 최종 통합 비교: 미보상 vs 근궤적(PID+Lag) vs 보드선도(PI+Lead)
if ismember(4, RUN_STAGES)
    fprintf('>>> [Stage 4] 최종 종합 비교 실행 (step4_compare.m)\n');
    step4_compare;
    fprintf('>>> [Stage 4] 완료\n\n');
end

BATCH_MODE = false;
fprintf('=================================================================\n');
fprintf('  전체 Batch 실행 완료! figures/ 폴더 및 CSV 결과 파일을 확인하세요.\n');
fprintf('=================================================================\n');
