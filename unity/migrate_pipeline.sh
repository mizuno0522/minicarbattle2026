#!/bin/bash
# リアルな表示の版 (URP 版 unity/MinicarSimURP・HDRP 版 unity/MinicarSimHDRP) のプレイヤーを作る (表示・録画用。
# 検証の既定は Built-in の unity/MinicarSim のまま)。unity/MinicarSim からその版のプロジェクトを作り (何度実行してもよい。
# 毎回スクリプトを同期し直す)、パッケージを入れて設定し、プレイヤーをビルドする。元の unity/MinicarSim は変えない。
# jetracer_sim の scripts/migrate_pipeline.sh から移植 (✎ 2026-10-05、docs/unity_sim.md「リアルな表示」)
#
#   ./unity/migrate_pipeline.sh urp            # 同期 → 1 パッケージ → 2 設定 → 3 ビルド (migrate_urp.sh と同じ)
#   ./unity/migrate_pipeline.sh hdrp           # (migrate_hdrp.sh と同じ)
#   STEPS="3" ./unity/migrate_pipeline.sh urp  # スクリプトだけ変えたあと (ただし sync をしたら 1・2 もやり直す)
# 使い方: PLAYER=unity/MinicarSimURP/Build/MinicarSim.x86_64 UNITY_ARGS="-venue room -quality medium" ./unity/race3.sh
#   (URP・HDRP 版の既定の会場は room。HDRP 版はプレイヤーが CPU を 250〜290 % 使うので、検証の計測と同時に動かさない)
# 環境: UNITY (Editor)、URP_PROJ / HDRP_PROJ (プロジェクト)。ノート PC の単体 GPU を使うときは起動側で DRI_PRIME=1
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
UNITY="${UNITY:-$HOME/Unity/Hub/Editor/6000.0.83f1/Editor/Unity}"
SRC="$HERE/MinicarSim"
PIPE="${1:-}"; shift || true
case "$PIPE" in
  hdrp) NAME=HDRP; DST="${HDRP_PROJ:-$HERE/MinicarSimHDRP}"
        PHASE1=Minicar.EditorTools.HdrpMigration.Phase1; PHASE2=Minicar.EditorTools.HdrpSetup.Phase2 ;;
  urp)  NAME=URP; DST="${URP_PROJ:-$HERE/MinicarSimURP}"
        PHASE1=Minicar.EditorTools.UrpMigration.Phase1; PHASE2=Minicar.EditorTools.UrpSetup.Phase2 ;;
  *) echo "使い方: $0 urp|hdrp" >&2; exit 1 ;;
esac
STEPS="${STEPS:-sync 1 2 3}"
[ -x "$UNITY" ] || { echo "★Unity が無い: $UNITY (UNITY=<Editor のパス>)" >&2; exit 1; }
mkdir -p "$DST/Logs"

run_unity() {   # $1 = 段の名前, $2 = メソッド
  local log="$DST/Logs/${PIPE}_$1.log"
  echo "== $1: $2 (ログ $log)"
  if ! nice -n 15 "$UNITY" -batchmode -nographics -projectPath "$DST" -executeMethod "$2" -logFile "$log"; then
    echo "★$1 失敗。エラー:" >&2
    grep -E "error CS|Error|Exception|\[Hdrp|\[Urp|\[MinicarBuild\]" "$log" | grep -v "^UnityEngine\." | head -30 >&2
    return 1
  fi
  grep -E "\[HdrpMigration\]|\[HdrpSetup\]|\[UrpMigration\]|\[UrpSetup\]|\[MinicarBuild\]" "$log" | tail -6 || true
}

for step in $STEPS; do
  case "$step" in
  sync)
    echo "== sync: $SRC → $DST"
    # 管理しているもの (Assets の 3 つ・ProjectSettings・Packages/manifest.json) だけを写す。
    # その版が作ったもの (Assets/MinicarHDRP・Assets/MinicarURP・Global Settings など) と Library は消さない
    for d in Minicar Scenes StreamingAssets; do
      mkdir -p "$DST/Assets/$d"
      rsync -a --delete "$SRC/Assets/$d/" "$DST/Assets/$d/"
      cp "$SRC/Assets/$d.meta" "$DST/Assets/$d.meta"
    done
    mkdir -p "$DST/ProjectSettings" "$DST/Packages"
    rsync -a "$SRC/ProjectSettings/" "$DST/ProjectSettings/"
    cp "$SRC/Packages/manifest.json" "$DST/Packages/manifest.json"
    rm -f "$DST/Packages/packages-lock.json"
    ;;
  1) run_unity phase1 "$PHASE1" ;;          # パッケージ + スクリプト定義 (MINICAR_HDRP / MINICAR_URP)
  2) # sync の直後の 1 回目は、Unity が取り込み中に落ちることがある (HDRP で 2 回、fatal signal 5・crn の semaphore。2 回目で通った)
     run_unity phase2 "$PHASE2" || { echo "== phase2 をやり直す"; run_unity phase2 "$PHASE2"; } ;;
  3) # course.json は Built-in 版と同じもの (build_player.sh と同じ書き出し)
     PYTHONNOUSERSITE=1 python3 "$HERE/../jetson/ros_ws/src/minicar_sim/scripts/export_unity_course.py"
     cp "$SRC/Assets/StreamingAssets/course.json" "$DST/Assets/StreamingAssets/course.json"
     run_unity build Minicar.EditorTools.MinicarBuild.SetupAndBuild
     grep -iE "global settings|(HDRP|URP).*(missing|not found)" "$DST/Logs/${PIPE}_build.log" | head -5 || true
     echo "$NAME 版のプレイヤー: $DST/Build/MinicarSim.x86_64" ;;
  *) echo "知らない段: $step" >&2; exit 1 ;;
  esac
done
