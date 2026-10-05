#!/bin/bash
# HDRP 版のプレイヤー unity/MinicarSimHDRP を作る (中身は migrate_pipeline.sh。docs/unity_sim.md「リアルな表示」)。
#   ./unity/migrate_hdrp.sh       STEPS="3" ./unity/migrate_hdrp.sh
exec "$(cd "$(dirname "$0")" && pwd)/migrate_pipeline.sh" hdrp "$@"
