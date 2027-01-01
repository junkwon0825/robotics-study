#!/usr/bin/env bash
# see2pick 실행 환경 변수. 사용법: source scripts/env.sh
#
# 렌더링 (WSLg Mesa):
#   기본: d3d12 — Windows GPU(이름에 NVIDIA가 들어간 어댑터)로 Gazebo·RViz를 렌더링한다.
#         학원 노트북에서 GUI CPU 318 % -> 60 %, RTF 최소 0.8585 -> 0.9927 (docs/data/stage4/rtf.csv).
#   SEE2PICK_RENDER=llvmpipe source scripts/env.sh  -> CPU 렌더링(llvmpipe)으로 되돌린다.
#   SEE2PICK_GPU_NAME 로 어댑터 이름 일부를 바꿀 수 있다(기본 NVIDIA).
# 환경 변수만 바꾼다. Windows·.wslconfig 설정은 건드리지 않는다.

case "${SEE2PICK_RENDER:-d3d12}" in
  d3d12)
    export GALLIUM_DRIVER=d3d12
    export MESA_D3D12_DEFAULT_ADAPTER_NAME="${SEE2PICK_GPU_NAME:-NVIDIA}"
    ;;
  llvmpipe)
    export GALLIUM_DRIVER=llvmpipe
    unset MESA_D3D12_DEFAULT_ADAPTER_NAME
    ;;
  *)
    echo "env.sh: SEE2PICK_RENDER=${SEE2PICK_RENDER} 은 지원하지 않음 (d3d12 | llvmpipe)" >&2
    return 1 2>/dev/null || exit 1
    ;;
esac
echo "see2pick render: GALLIUM_DRIVER=${GALLIUM_DRIVER}${MESA_D3D12_DEFAULT_ADAPTER_NAME:+ adapter=${MESA_D3D12_DEFAULT_ADAPTER_NAME}}"
