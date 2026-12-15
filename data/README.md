# data

`joint2_baseline_trace.csv` — `Gen3_throw_baseline.slx` 던지기 실행에서 기록한 관절 2 값이다(기본 출력, 89표본, 최대 간격 0.08 s).

열: `Time_s, TorqueBeforeLimit_Nm, TorqueApplied_Nm, ActualVelocity_rad_s, ActualPosition_rad, MechanicalPower_W`

`joint2_baseline_trace_1ms.csv` — 같은 던지기의 1 ms 출력 기록(4,001표본 = 헤더 포함 4,002행, 0–4 s, 간격 0.001 s). 열은 위와 같다. 요구량 수치는 이 기록 기준이 더 정확하다. (2026-12-02 희수 PC에서 다시 만들어 추가)

- 생성: `Gen3_throw_baseline.slx`(저장하지 않음)를 `stage3_robot/baseline_input_decel.mat` 입력으로 실행하면서 출력 시각 설정만 `OutputOption = SpecifiedOutputTimes`, `OutputTimes = 0:0.001:4`로 바꿨다. solver(VariableStepAuto), RelTol 1e-3, MaxStep auto는 모델 그대로다. MATLAB R2026b Update 1. 실행에는 Robotics System Toolbox Robot Library Data 지원 패키지(링크 겉모습 STL)가 필요하다.
- 값: 토크 = `tau_joint(:,2)`(두 토크 열이 같다. CTC 포화 ±100 N·m에 전 관절 피크 29.75 N·m가 닿지 않는다), 속도·위치 = `qd_actual(:,2)`, `q_actual(:,2)`, 출력 = 토크 × 속도.
- 확인: 같은 PC에서 모델 설정 그대로 돌린 기본 실행이 위 89표본 CSV와 4.97e-14 N·m 이내로 같다. 1 ms 기록의 피크 토크 29.748 N·m, 최대 속도 2.7052 rad/s, 최대 출력 68.077 W, 최소 출력 −42.005 W, 4 s RMS 토크 15.643 N·m와 89표본 대비 최대 차이(토크 0.01290 N·m, 속도 0.0006258 rad/s, 위치 0.00005034 rad, 출력 0.03690 W)가 `docs/01`의 값과 같다. `docs/01`은 4,002개 시각이라고 적었는데, 이 기록은 시각 4,001개(헤더 포함 4,002행)다. 헤더를 센 것인지는 확인하지 못했다.

- 생성 스크립트: `data/gen_trace_1ms.m`(희수 원본, 2026-12-15 저장소에 추가, 경로만 저장소 기준으로 바꿈). 다시 실행하면 `joint2_baseline_trace_1ms_rerun.csv`, `joint2_trace_default_rerun.csv`, `trace_1ms_check.csv`를 쓰고 커밋된 기록은 덮어쓰지 않는다.

`joint{2,4,6}_throw_estimate.csv` — 같은 던지기의 관절 2·4·6 토크를 **Python 역동역학으로 계산한 예상치**다(`analysis/joint_demand_throw.py`, 2026-12-12). 열은 위와 같고 1 ms 간격이다. 입력은 명령 궤적(q_cmd, qd_cmd, qdd_cmd)이고, 로봇은 Kinova 공개 URDF에 2.1 s까지 공 0.1 kg을 더한 것이다. 관절 2를 1 ms 기록과 비교하면 약 6 % 크다(피크 31.6 대 29.75 N·m). MATLAB 값은 `stage3_robot/export_throw_trace.m`이 `joint{2,4,6}_throw_trace_1ms.csv`로 만든다. 그 파일이 생기면 그것을 쓴다.

`joint{2,4,6}_throw_trace_1ms.csv` — 같은 던지기의 관절 2·4·6 **MATLAB 1 ms 기록**(2026-12-12 민혁 PC, `stage3_robot/export_throw_trace.m`). 모델은 `Gen3_J2_ctc`(페이로드 CTC, 이상 토크, ctc_Jr = 0), 입력은 `baseline_input_decel.mat`, 출력 시각 0:0.001:4. 열은 위와 같다. 관절 요구량은 이제 이 파일을 쓴다(`analysis/joint_demand_from_traces.py`). 관절 2는 옛 baseline 기록과 피크 29.82 대 29.75 N·m, 시점별 최대 차이 1.55 N·m다(옛 baseline은 CTC가 공을 몰라 자세 오차가 있었다).
