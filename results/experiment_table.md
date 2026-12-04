# Experiment table

Trials started since the beginning; 24/24 done.

| Maze | Planner | Trial | Success (Y/N) | Speed (s) | Total Distance (m) | Planning Time (s) | Invalid Plans (%) | Idle time (s) | Trial Done? |
|---|---|---|---|---|---|---|---|---|---|
| Maze 1 | LLM | 1 | Y | 83.9 | 24.1 | 2.96 | 0.0 | 30.6 | TRUE |
| Maze 1 | LLM | 2 | Y | 83.9 | 24.6 | 2.71 | 0.0 | 28.0 | TRUE |
| Maze 1 | LLM | 3 | Y | 81.8 | 24.3 | 2.72 | 0.0 | 25.2 | TRUE |
| Maze 1 | Conventional | 1 | Y | 101.6 | 27.0 | 0.0009 | 0.0 | 60.2 | TRUE |
| Maze 1 | Conventional | 2 | Y | 100.3 | 26.9 | 0.0013 | 0.0 | 60.4 | TRUE |
| Maze 1 | Conventional | 3 | Y | 100.9 | 26.9 | 0.0009 | 0.0 | 61.2 | TRUE |
| Maze 2 | LLM | 1 | Y | 144.4 | 39.6 | 3.39 | 26.9 | 99.7 | TRUE |
| Maze 2 | LLM | 2 | Y | 157.1 | 44.3 | 3.55 | 29.2 | 142.6 | TRUE |
| Maze 2 | LLM | 3 | Y | 123.1 | 39.2 | 3.26 | 28.0 | 80.5 | TRUE |
| Maze 2 | Conventional | 1 | Y | 128.8 | 35.2 | 0.0012 | 0.0 | 80.4 | TRUE |
| Maze 2 | Conventional | 2 | Y | 127.0 | 35.2 | 0.0012 | 0.0 | 79.1 | TRUE |
| Maze 2 | Conventional | 3 | Y | 112.3 | 35.0 | 0.0010 | 0.0 | 71.0 | TRUE |
| Maze 3 | LLM | 1 | Y | 83.1 | 36.3 | 3.00 | 0.0 | 34.5 | TRUE |
| Maze 3 | LLM | 2 | Y | 93.9 | 35.8 | 2.91 | 0.0 | 38.7 | TRUE |
| Maze 3 | LLM | 3 | Y | 108.1 | 38.8 | 3.29 | 19.1 | 47.1 | TRUE |
| Maze 3 | Conventional | 1 | Y | 115.0 | 45.9 | 0.0013 | 0.0 | 36.2 | TRUE |
| Maze 3 | Conventional | 2 | Y | 115.1 | 46.0 | 0.0012 | 0.0 | 35.4 | TRUE |
| Maze 3 | Conventional | 3 | Y | 132.0 | 48.5 | 0.0013 | 0.0 | 36.2 | TRUE |
| Maze 4 | LLM | 1 | Y | 55.5 | 16.3 | 2.76 | 0.0 | 6.6 | TRUE |
| Maze 4 | LLM | 2 | Y | 54.3 | 14.7 | 2.44 | 10.0 | 4.3 | TRUE |
| Maze 4 | LLM | 3 | Y | 53.0 | 14.9 | 2.50 | 0.0 | 4.9 | TRUE |
| Maze 4 | Conventional | 1 | Y | 52.9 | 14.9 | 0.0013 | 0.0 | 10.0 | TRUE |
| Maze 4 | Conventional | 2 | Y | 52.6 | 14.9 | 0.0009 | 0.0 | 9.8 | TRUE |
| Maze 4 | Conventional | 3 | Y | 52.6 | 14.9 | 0.0010 | 0.0 | 10.1 | TRUE |

## Summary (mean over the trials; Speed over successful trials only)

| Maze | Planner | Success | Speed (s) | Distance (m) | Planning time per call (s) | Planning time total (s) | Invalid plans (%) | Idle (robot-s) | API errors |
|---|---|---|---|---|---|---|---|---|---|
| Maze 1 | LLM | 3/3 | 83.20 | 24.32 | 2.79 | 36.17 | 0.00 | 27.91 | 0 |
| Maze 1 | Conventional | 3/3 | 100.96 | 26.94 | 0.0010 | 0.02 | 0.00 | 60.57 | 0 |
| Maze 2 | LLM | 3/3 | 141.52 | 41.02 | 3.40 | 64.55 | 28.03 | 107.60 | 0 |
| Maze 2 | Conventional | 3/3 | 122.70 | 35.14 | 0.0011 | 0.02 | 0.00 | 76.83 | 0 |
| Maze 3 | LLM | 3/3 | 95.02 | 36.98 | 3.07 | 51.25 | 6.35 | 40.12 | 1 |
| Maze 3 | Conventional | 3/3 | 120.69 | 46.83 | 0.0013 | 0.11 | 0.00 | 35.94 | 0 |
| Maze 4 | LLM | 3/3 | 54.25 | 15.31 | 2.57 | 24.01 | 3.33 | 5.27 | 0 |
| Maze 4 | Conventional | 3/3 | 52.68 | 14.91 | 0.0011 | 0.01 | 0.00 | 9.94 | 0 |

## Trial ids (logs in results/trials/<trial id>/)

| Maze | Planner | Trial | Trial id | End | API errors |
|---|---|---|---|---|---|
| Maze 1 | LLM | 1 | 20261201_111306_e1_basic_smart_llm_1 | mission_complete | 0 |
| Maze 1 | LLM | 2 | 20261201_112057_e1_basic_smart_llm_1 | mission_complete | 0 |
| Maze 1 | LLM | 3 | 20261201_112428_e1_basic_smart_llm_1 | mission_complete | 0 |
| Maze 1 | Conventional | 1 | 20261201_150835_e1_basic_conventional_1 | mission_complete | 0 |
| Maze 1 | Conventional | 2 | 20261201_151211_e1_basic_conventional_1 | mission_complete | 0 |
| Maze 1 | Conventional | 3 | 20261201_151442_e1_basic_conventional_1 | mission_complete | 0 |
| Maze 2 | LLM | 1 | 20261201_112752_e2_reallocation_smart_llm_1 | mission_complete | 0 |
| Maze 2 | LLM | 2 | 20261201_113116_e2_reallocation_smart_llm_1 | mission_complete | 0 |
| Maze 2 | LLM | 3 | 20261201_113513_e2_reallocation_smart_llm_1 | mission_complete | 0 |
| Maze 2 | Conventional | 1 | 20261201_151709_e2_reallocation_conventional_1 | mission_complete | 0 |
| Maze 2 | Conventional | 2 | 20261201_152228_e2_reallocation_conventional_1 | mission_complete | 0 |
| Maze 2 | Conventional | 3 | 20261201_152637_e2_reallocation_conventional_1 | mission_complete | 0 |
| Maze 3 | LLM | 1 | 20261201_114031_e3_disruption_smart_llm_1 | mission_complete | 0 |
| Maze 3 | LLM | 2 | 20261201_115304_e3_disruption_smart_llm_1 | mission_complete | 0 |
| Maze 3 | LLM | 3 | 20261201_120236_e3_disruption_smart_llm_1 | mission_complete | 1 |
| Maze 3 | Conventional | 1 | 20261201_154020_e3_disruption_conventional_1 | mission_complete | 0 |
| Maze 3 | Conventional | 2 | 20261201_154404_e3_disruption_conventional_1 | mission_complete | 0 |
| Maze 3 | Conventional | 3 | 20261201_155310_e3_disruption_conventional_1 | mission_complete | 0 |
| Maze 4 | LLM | 1 | 20261201_132921_e4_cooperation_smart_llm_1 | mission_complete | 0 |
| Maze 4 | LLM | 2 | 20261201_133056_e4_cooperation_smart_llm_1 | mission_complete | 0 |
| Maze 4 | LLM | 3 | 20261201_133342_e4_cooperation_smart_llm_1 | mission_complete | 0 |
| Maze 4 | Conventional | 1 | 20261201_160016_e4_cooperation_conventional_1 | mission_complete | 0 |
| Maze 4 | Conventional | 2 | 20261201_160137_e4_cooperation_conventional_1 | mission_complete | 0 |
| Maze 4 | Conventional | 3 | 20261201_160351_e4_cooperation_conventional_1 | mission_complete | 0 |
