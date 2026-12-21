# main6 시뮬 최적화 (2026-12-21)

- 트랙·로봇 물리: 팀 시뮬레이터 `code/main2/sim/linetracer_sim.html`과 같음 (T1 = 마커 트랙, T2 = 교차로 트랙)
- 펌웨어: `sim.mjs`의 `Main6FW` = `code/main6/main6.ino` 로직을 그대로 옮김 (제어 주기 실제 0.25 ms, 시간 값은 실제 x 8)
- 결과: `code/main7/main7.ino` (값은 `main7_params.json`)

실행
```
python3 extract_tracks.py      # track0.bin, track1.bin 만들기
node final.mjs                 # main6 / main7 비교
node fit.mjs 250 && node refine.mjs   # 다시 최적화
node plot.mjs 0 f0.json && python3 plot.py f0.json f0.png   # 경로 그림 (초록 일반, 주황 예고, 빨강 선 찾기)
```

비교 (로봇 3가지 x 잡음 씨앗 5개 = 15번씩)

| | T1 마커 완주 | T1 시간 | T2 교차로 완주 | T2 시간 | 최대 이탈 (T1/T2) |
|---|---|---|---|---|---|
| main6 | 0/15 | - | 15/15 | 13.27 s | 39.3 / 14.9 mm |
| main7 | 15/15 | 14.56 s | 15/15 | 13.23 s | 11.6 / 5.3 mm |
