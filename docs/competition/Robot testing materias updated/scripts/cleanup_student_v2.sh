#!/usr/bin/env bash
# Guarded cleanup: preserve student Pixi with --code-only, or delete workspace with --all.
set -Eeuo pipefail
source "$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/student_v2_common.sh"
WS="$STUDENT_WS"
BASE="$BASE_WS"
usage() { echo "Usage: $0 --code-only|--all [--dry-run]"; }
MODE=""
DRY_RUN=0
for arg in "$@"; do
  case "$arg" in
    --code-only|--all) [[ -z "$MODE" ]] || fail "Multiple cleanup modes"; MODE="$arg" ;;
    --dry-run) DRY_RUN=1 ;;
    *) usage; exit 1 ;;
  esac
done
[[ -n "$MODE" ]] || { usage; exit 1; }
[[ "$WS" == "$HOME/student_ws" ]] || fail "Unsafe path"
[[ ! -L "$WS" ]] || fail "Symlinked workspace"
[[ -d "$WS" ]] || fail "Student workspace not found"
[[ "$WS" != "$BASE" ]] || fail "Refusing shared workspace"
# Best-effort /proc check. Does not replace manual handover inspection.
for proc in /proc/[0-9]*; do
  pid="${proc##*/}"
  [[ "$pid" == "$$" || "$pid" == "$PPID" ]] && continue
  for field in cwd exe; do
    path="$(readlink "$proc/$field" 2>/dev/null)" || continue
    if [[ "$path" == "$WS" || "$path" == "$WS/"* ]]; then
      fail "PID $pid uses student workspace ($field: $path)"
    fi
  done
  if [[ -r "$proc/cmdline" ]]; then
    cmd="$(tr '\000' ' ' < "$proc/cmdline" 2>/dev/null)" || continue
    if [[ "$cmd" == *"$WS/"* ]]; then
      fail "PID $pid references student workspace"
    fi
  fi
done
if [[ "$MODE" == --all && "$DRY_RUN" -eq 0 ]]; then
  current="$(pwd -P)"
  [[ "$current" != "$WS" && "$current" != "$WS/"* ]] || fail "Change directory outside student workspace before full cleanup"
fi
TARGETS=("$WS/src" "$WS/install" "$WS/deploy.log" "$WS/package_prefix.txt" "$WS/env.sh")
if [[ "$MODE" == --all ]]; then TARGETS=("$WS"); fi
printf 'Cleanup mode: %s\nDry run: %s\nTargets:\n' "$MODE" "$DRY_RUN"
printf '  %s\n' "${TARGETS[@]}"
if [[ "$DRY_RUN" -eq 1 ]]; then echo 'DRY RUN: Nothing deleted.'; exit 0; fi
if [[ "$MODE" == --all ]]; then
  echo 'Type DELETE to confirm:'
  read -r CONFIRM
  [[ "$CONFIRM" == DELETE ]] || fail 'Cancelled'
fi
for target in "${TARGETS[@]}"; do
  if [[ -e "$target" || -L "$target" ]]; then rm -rf -- "$target"; fi
done
printf 'Cleanup complete.\nOrganizer environments were not targeted.\n'
