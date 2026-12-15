# 단계 1 실행 결과

`run_stage1` 실행 결과물이다(2026-11-16 민혁 PC, MATLAB R2026b, 모두 PASS).

- `J2_PMSM_Stage1.slx` — 직접 구현한 모터 + FOC 모델
- `J2_PMSM_SimscapeRef.slx` — Simscape PMSM 비교 기준 모델
- `stage1_test_results.csv` — 시험 T1–T5 (Simulink 대 Python 기준, 9개 항목 모두 Pass)
- `stage1_vs_simscape.png` — 직접 구현 대 Simscape 비교 (발표용 그림). iq 최대 차이 3.5e-4 A, 속도 3.2e-5 rad/s

아직 없는 것: `stage1_tests.png`, `stage1_vs_simscape.csv`, `stage1_overcurrent.csv` (다시 실행하면 생긴다)

## 2026-12-02 추가 (희수 PC, R2026b Update 1)

- `stage1_overcurrent.csv`는 `test_stage1_pmsm`이 새로 쓰는 과전류 감시 기록이다(`overcurrent_report.m`, 기록만 하고 판정에 안 씀). 희수 PC 실행 결과: T3만 |iq| > 20.9 A(최대 97.004 A, 7.82 ms, 처음 5.68 ms), 나머지 시험은 0 ms. 이 변경 후에도 `stage1_test_results.csv` 9개 값은 바이트 단위로 같았다.
- `stage1_e4_summary.csv`, `stage1_e4_throw_drive.png` — E4: baseline 던지기 1 ms 기록(`data/joint2_baseline_trace_1ms.csv`)을 `analysis/candidate_sizing_j2.py`와 같은 방식(ηf = ηb = 0.7, 25 °C, 회전자 + WG 관성 항)으로 iq 명령·모터 속도로 바꿔 `J2_PMSM_Stage1`(free_rotor = 0, 속도 강제)에 넣은 결과. 부호는 stage2 규약(iq = s·Tm/Kt, ωm = s·N·q̇, s = −1).
  - 명령 iq 피크 10.04 A, RMS 4.11 A(`docs/03` 4절 10.0 / 4.1 A와 같음). 모델 입력 포트가 Interpolate off라 1 ms 표본은 다음 표본까지 유지된다.
  - 24 V와 18 V 결과가 같다: \|v\| 피크 8.08 V(t = 2.075 s) = 한계의 65 % / 86 %, 전압 제한 시간 0, 과전류 0.
  - iq 추종 오차 최대 2.68 A는 명령이 계단처럼 뛰는 순간(t = 1.474 s, 3.019 s)에만 생긴다. 효율 모델이 구동/회생/정지 경계에서 ÷0.7 ↔ ×0.7로 바뀌어 명령이 약 2배로 뛰기 때문이다. 계단 앞뒤 ±2 ms를 빼면 최대 0.077 A, 전체 RMS 0.0144 A.

## 2026-12-15 E4 스크립트 추가

위 E4 결과를 만든 희수의 원본 스크립트 `e4_motor_drive.m`을 `stage1_motor/run_stage1_e4.m`으로 넣었다. 파일 위치만 바꿨고(모델은 MATLAB 경로나 `results/`, 기록은 `../data`, 출력은 `results/stage1_e4_summary.csv`, `stage1_e4_throw_drive.png`, `stage1_e4_conversion_check.csv`, `stage1_e4_input_1ms.csv`) 계산은 그대로다. 다시 실행하면 커밋된 요약과 같은 값이 나와야 한다. 단계 2–4(손실 없음)와 같은 변환은 `run_stage1_e4([1 1])`이고 `stage1_e4_eta1_1_*`에 따로 쓴다. 1 ms 기록을 만든 `gen_trace_1ms.m`은 `data/`에 있다. 효율은 이제 단계 2–4 모델의 감속기 마찰로 다룬다(`docs/06` 1절).

`*.slxc`와 `slprj/`는 캐시라 올리지 않는다.
