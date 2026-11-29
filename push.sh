#!/usr/bin/env bash
# 一键提交并推送到自己的 GitHub 仓库（remote: my）
# 用法：
#   ./push.sh                    用默认提交信息提交并推送
#   ./push.sh "Task_2 完成 PnP"  用自定义提交信息
#   ./push.sh -n                 只看会提交什么，不真提交（dry-run）
set -euo pipefail

cd "$(dirname "$(readlink -f "$0")")"

REMOTE="my"
BRANCH="homework"
DRY_RUN=0

if [ "${1:-}" = "-n" ] || [ "${1:-}" = "--dry-run" ]; then
    DRY_RUN=1
    shift
fi

if [ "${1:-}" = "-h" ] || [ "${1:-}" = "--help" ]; then
    sed -n '2,6p' "$0" | sed 's/^# \{0,1\}//'
    exit 0
fi

CURRENT_BRANCH="$(git rev-parse --abbrev-ref HEAD)"
if [ "$CURRENT_BRANCH" != "$BRANCH" ]; then
    echo "✗ 当前分支是 '$CURRENT_BRANCH'，不是 '$BRANCH'，已停止。" >&2
    echo "  先执行: git checkout $BRANCH" >&2
    exit 1
fi

if ! git remote get-url "$REMOTE" > /dev/null 2>&1; then
    echo "✗ 找不到 remote '$REMOTE'，先执行：" >&2
    echo "  git remote add my git@github.com:Neutron-Sweeping/ultra_vision_tutorial_27.git" >&2
    exit 1
fi

echo "→ 1/4 拉取老师仓库的最新提交 (origin/$BRANCH)"
# 用 merge 而不是 rebase：本地有合并提交时 rebase 会乱，merge 更稳
if ! git pull --no-rebase --no-edit --quiet origin "$BRANCH"; then
    echo "⚠ 拉取失败（可能没网或和老师的改动有冲突），已中止本次拉取，先继续用本地版本提交。" >&2
    echo "  冲突文件需要手动解决后再提交。" >&2
    git merge --abort > /dev/null 2>&1 || true
fi

echo "→ 2/4 检查改动"
git add -A
if git diff --cached --quiet; then
    echo "  没有需要提交的改动。"
    if [ "$(git rev-parse HEAD)" != "$(git rev-parse "$REMOTE/$BRANCH" 2>/dev/null || echo none)" ]; then
        echo "→ 3/4 跳过提交"
        [ "$DRY_RUN" = "1" ] && exit 0
        echo "→ 4/4 推送到 $REMOTE/$BRANCH"
        git push "$REMOTE" "$BRANCH"
    else
        echo "  本地和远端已经一致，什么都不用做。"
    fi
    exit 0
fi

echo "  将要提交的文件："
git diff --cached --stat | sed 's/^/    /'

if [ "$DRY_RUN" = "1" ]; then
    echo "→ dry-run：到此为止，没有提交也没有推送。"
    exit 0
fi

MSG="${*:-更新作业 $(date '+%Y-%m-%d %H:%M')}"
echo "→ 3/4 提交: $MSG"
git commit --quiet -m "$MSG"

echo "→ 4/4 推送到 $REMOTE/$BRANCH"
git push "$REMOTE" "$BRANCH"

echo
echo "✓ 完成  $(git log --oneline -1)"
echo "  https://github.com/Neutron-Sweeping/ultra_vision_tutorial_27"
