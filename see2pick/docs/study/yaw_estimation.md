# D3 · 큐브 yaw 추정 (인식만)

시뮬레이션 측정이다. 집기는 하지 않았다.

## 개념
- 큐브 윗면은 정사각형이다. 그래서 yaw는 90° 주기로만 정해지고, 오차는 90°로 접은 최소 각 차이 [0, 45]°로 잰다.
- **PCA**: 점 공분산의 주축 방향.
  - 정사각형(채운 면)의 2차 모멘트는 모든 방향에서 같다(λ₁ = λ₂ = s²/12).
  - 그래서 이론상 주축이 정해지지 않는다. 노이즈와 가장자리 샘플링이 방향을 정한다.
- **ICP(point-to-point)**: 모델 점과 관측 점의 최근접 대응을 정하고 Kabsch로 R, t를 구하는 것을 반복한다.
  - 지역 최소에 빠지므로 초기값이 중요하다.
  - 채운 정사각형끼리는 안쪽 점이 회전 정보를 거의 주지 않는다. 그래서 모델 → 관측 대응을 더한 대칭 ICP를 썼다.
- **minAreaRect**: 볼록 껍질의 최소 면적 사각형(rotating calipers). 모서리·변 정보만 직접 쓴다.

## 수식
- 접은 오차: e = |((ŷ − y + 45) mod 90) − 45|.
- 2D Kabsch:
  - H = Σ (pᵢ − p̄)(qᵢ − q̄)ᵀ, H = U S Vᵀ.
  - R = V Uᵀ(det < 0이면 V 마지막 열 부호를 뒤집는다), t = q̄ − R p̄.
- 정사각형 [−s/2, s/2]²의 공분산 = (s²/12) I. 회전해도 같다. PCA가 실패하는 이유다.

## 코드 위치
- `see2pick_perception/see2pick_perception/pointcloud.py`
  - `yaw_pca`, `yaw_icp`(대칭, 300회), `yaw_min_rect`, `fold90`.
  - `localize_cubes(..., keep_points=True)`: 윗면 점을 진단으로 돌려준다.
- 시험: `test/test_pointcloud.py::test_yaw_icp_recovers_square_yaw`, `test_fold90`.
- 수집: `tools/rgbd_capture.py --yaw_random 1`. yaw ~ U[0, 90°), rng seed 100000+seed.
- 분석: `tools/analyze_yaw.py`. 데이터 `docs/data/3d_vision/yaw/`(`yaw_errors.csv`, `yaw_summary.txt`).
- 캡처: 노이즈 0은 `docs/data/3d_vision/captures/yaw0/`(12 npz). σ 2 mm 캡처(12 MB)는 저장소에 넣지 않았다.

## 이번 수치
조건:
- seed 7000~7011 × 큐브 3 = N 36. 받침 0, 카메라 0.6 m.
- 윗면 점은 3 mm voxel, top_method=median 띠(±4 mm).
- 깊이 노이즈 σ 2 mm 캡처의 실측 σ는 2.008 mm였다(같은 seed 노이즈 0과 차이, 307,200화소).

yaw 오차(90° 접기):

| 조건 | 방법 | 평균 [95% CI] | p95 | 최대 |
|---|---|---|---|---|
| 노이즈 0 | PCA | 24.37° [20.07, 28.51] | 40.32° | 41.82° |
| 노이즈 0 | ICP(PCA 초기값) | 4.75° [2.51, 7.71] | 17.66° | 41.58° |
| 노이즈 0 | minAreaRect | 0.24° [0.15, 0.33] | 0.80° | 0.89° |
| 노이즈 0 | ICP(minAreaRect 초기값) | 0.40° [0.31, 0.50] | 0.96° | 1.31° |
| σ 2 mm | PCA | 22.51° [18.40, 26.73] | 41.93° | 44.80° |
| σ 2 mm | ICP(PCA 초기값) | 3.14° [1.64, 5.70] | 4.35° | 44.29° |
| σ 2 mm | minAreaRect | 0.44° [0.34, 0.55] | 1.09° | 1.19° |
| σ 2 mm | ICP(minAreaRect 초기값) | 0.50° [0.38, 0.65] | 1.17° | 2.21° |

- 검출 36/36(두 조건 모두).
- PCA 평균 약 23°는 [0, 45] 균등 분포의 기댓값 22.5°와 비슷하다. 위 이론과 맞지만, 사후 해석이다.
- ICP를 PCA에서 시작하면 대부분 맞추지만, 일부가 약 41~44°의 지역 최소에 남는다(최대값).
- 쌍 차이(같은 큐브):
  - ICP(minAreaRect 초기값) − minAreaRect: 노이즈 0에서 +0.16° [0.07, 0.25]. ICP가 오히려 조금 나빴다.
  - σ 2 mm에서는 +0.06° [−0.05, 0.17]. 차이를 확인하지 못했다.
- 시간 중앙값(큐브 1개): PCA 0.08 ms, minAreaRect 0.03 ms. ICP는 PCA 초기값에서 113 ms, minAreaRect 초기값에서 26 ms(노이즈 0).
  - σ 2 mm에서는 윗면 점이 많아 ICP가 각각 352 ms, 68 ms였다.
- 처음 합성 시험에서는 교과서 point-to-point ICP(관측 → 모델만, 30~50회)가 초기값 근처에서 멈췄다. 그래서 대칭 대응과 300회로 바꿨다.

## E4 보강 · yaw 출력과 집기 연결

### 개념
- 4축 OM-X는 손목 roll이 없다. 위에서 내려 잡을 때 그리퍼 손가락 방향은 joint1 각, 즉 atan2(y, x)로 정해진다.
- 그래서 큐브 yaw를 맞춰 돌릴 수 없다. 큐브 면과 그리퍼의 **상대 yaw** = yaw − atan2(y, x)를 90°로 접은 값이 [0, 45]°로 정해진다.
- 상대 yaw가 클수록 손가락이 모서리부터 닿는다. 닫는 동안 큐브가 돌거나 밀리고, 45° 근처에서는 대각선으로 잡힌다.

### 수식
- 큐브 대각선 = s√2 = 42.4 mm(s = 30 mm).
- 그리퍼 열림 간격은 손가락 메시 기준이다(`see2pick_control/tools/gripper_geometry.py`).
  - SRDF 열림 q = 0.019: 55.7~90.2 mm(손가락 길이 방향 위치에 따라).
  - 닫힘 q = −0.010: −2.3~32.2 mm.
  - 열림 간격이 대각선보다 넓으므로, 어느 yaw에서도 손가락이 큐브 위에 걸리지 않는다는 기하 예측을 했다.

### 코드 위치
- `pointcloud.estimate_yaw(top_pts, method)`: 'minrect' 기본 | 'icp' | 'pca'.
- 노드 `pointcloud_localizer`:
  - 파라미터 `yaw_method`(기본 minrect, 'none'이면 끔).
  - 새 토픽 `/cube_estimates_pc_yaw`(Detection3DArray, 자세 쿼터니언에 yaw).
  - 기존 `/cube_estimates_pc`는 그대로다(단위 쿼터니언).
- 시험: `test_estimate_yaw_methods`.
- 집기:
  - `see2pick_manipulation/tools/grasp_test.py --plan CSV`: 회차별 큐브 오프셋·yaw. 기존 인자 동작은 같다.
  - `analyze_grasp_plan.py`.
- 데이터: `docs/data/3d_vision/e4/`(`plan_yaw.csv`, `grasp_yaw.csv`, `grasp_yaw_summary.txt`).

### 이번 수치
**노드 확인**
- 조건: `use_rgbd:=true pointcloud_localizer:=true seed:=7003`, 한 프레임, 큐브 3개.
- `/cube_estimates_pc_yaw`의 yaw − 스폰 yaw: red 0.01°, green 0.26°, blue 0.007°.

**집기 조건**
- `layout:=grasp_test cube_size:=0.03`, 그리퍼 목표 (0.18, 0) m, 접근 방향 atan2 = 0°.
- 큐브 yaw ~ U[0, 90°)(rng seed 0), 36회.
- 큐브 자세는 참값을 썼다(인식 없이 물리만).
- 성공 = 들어 올린 뒤 2 s 유지 끝에 상승 ≥ 45 mm.

| 상대 yaw | 성공 | Wilson 95% | 닫은 뒤 그리퍼 q(전형) | 큐브 xy 밀림 중앙값 |
|---|---|---|---|---|
| [0, 15)° | 13/13 | [0.77, 1.00] | −6.6 mm(면 잡기) | 0.5 mm |
| [15, 30)° | 11/12 | [0.65, 0.99] | −6.8~−1.7 mm(섞임) | 6.5 mm |
| [30, 45]° | 11/11 | [0.74, 1.00] | −6.9~−1.1 mm, 41° 이상은 −1.1 mm | 2.4 mm |

- 구간별 성공률의 CI가 서로 겹친다. **상대 yaw에 따른 성공률 차이를 확인하지 못했다.**
- 하지만 잡는 모양은 달랐다(회차별 값은 `grasp_yaw.csv`).
  - 상대 yaw 0~13°: 모두 q ≈ −6.6 mm(면 사이), 밀림 ≤ 2.4 mm.
  - 15~35°: 닫는 동안 큐브가 돌거나 밀렸다(최대 13.2 mm). 일부는 q −1.7~−3.7 mm(모서리가 걸린 상태라는 가설).
  - 실패 1회(27.9°)는 상승 43.7 mm로, 미끄러짐 판정이었다.
  - 41~43°: 세 번 모두 q ≈ −1.1 mm로 대각선 잡기, 밀림 < 1 mm.
- **제안(구현은 집 PC)**: "집기 가능 여부"는 이번 N에서 yaw로 가를 근거가 없다. 대신 다음을 제안한다.
  1. 상대 yaw 15~35°는 닫는 동안 큐브가 최대 약 13 mm 밀린다. 놓을 위치 정확도가 필요한 작업이면 경고한다.
  2. 41° 이상은 대각선 잡기라 유지 강도가 다를 수 있다. hold 시간·진동 조건에서 따로 시험한다.
