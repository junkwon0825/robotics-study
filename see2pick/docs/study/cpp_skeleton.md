# 공부 노트 · 블록 C: C++ 과제 뼈대 (ament_cmake + Eigen + gtest) (2026-12-24)

## 개념
- **시험 먼저(TDD) 과제 구조**: 헤더(약속) → 빈 구현(컴파일 됨) → 실패하는 시험 → 구현해서 통과시킨다.
  시험은 참값을 아는 합성 데이터와 실제 프레임으로 만든다. 실제 프레임 시험은 Python 기준 구현의 중간 결과(ref_*)와 비교한다.
- **라이브러리와 노드 분리**: 계산(`cloud_core`, Eigen만)과 ROS 노드(`cloud_localizer_cpp`)를 나눈다. 계산은 ROS 없이 gtest로 시험한다. see2pick_cpp의 `localizer_core`와 같은 구조다.
- **ament_cmake**
  - `ament_add_gtest(... ENV FRAMES_DIR=...)`: 시험 실행 환경 변수로 데이터 위치를 넘긴다.
  - `ament_export_targets`: 다른 패키지가 `cloud_core`를 링크할 수 있게 한다.

## 핵심 수식
- C1~C4의 수식은 `pointcloud_localizer.md`에 있다. 과제의 복잡도 목표는 다음과 같다.
  - C1 O(W·H)
  - C2 평균 O(N)
  - C3 O(iters·N)
  - C4 평균 O(N·k) (k: 이웃 칸 점 수)

## 코드 위치
- `see2pick_cloud_cpp/include/see2pick_cloud_cpp/cloud.hpp` (약속)
- `see2pick_cloud_cpp/src/cloud_core.cpp`, `src/cloud_localizer_node.cpp` (`// TODO(jun)`)
- `see2pick_cloud_cpp/test/test_cloud_core.cpp`, 프레임 `docs/data/3d_vision/frames/`
- 과제 설명: `docs/study/cpp_exercises.md`

## 이번 수치 예
- `colcon build --packages-select see2pick_cloud_cpp`: 통과(경고 없음, -Wall -Wextra -Wpedantic).
- 새 시험 13개 중 12개는 의도대로 실패했고, 1개는 빈 결과를 요구하는 경계 시험이라 통과했다.
- **시험이 풀릴 수 있는지 확인**: scratchpad에 임시 구현을 써서 13/13 통과를 확인하고 지웠다(저장소에는 넣지 않음). 단순한 구현이라도 통과해야 하는 시험이다.
- **기존 시험** (ci.sh 8개 패키지): 72개, 실패 0, 건너뜀 2.
  - 이전 66개 + 이번 Python 시험 6개다(`test_pointcloud.py`).
- 프레임 4개(받침 0/20/40 mm, 받침 0 + 노이즈 2 mm), 합계 5.0 MB.
  - 깊이 float32 raw, color PNG, meta 텍스트(K, T_wo, 참값, Python 중간 결과).
