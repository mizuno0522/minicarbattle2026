#!/bin/bash
# URP 版のプレイヤー unity/MinicarSimURP を作る (中身は migrate_pipeline.sh。docs/unity_sim.md「リアルな表示」)。
#   ./unity/migrate_urp.sh        STEPS="3" ./unity/migrate_urp.sh
exec "$(cd "$(dirname "$0")" && pwd)/migrate_pipeline.sh" urp "$@"
