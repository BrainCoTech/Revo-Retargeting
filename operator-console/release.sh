#!/usr/bin/env bash
# Maintainer only: prepare a draft after the public distribution rights are confirmed.
set -euo pipefail
cd "$(dirname "$0")"
repo=BrainCoTech/Revo-Retargeting
release=BC_Revo3_T-O_0.1.0
store="$HOME/docker_deploy/extras/operator-console"
file=operator_consolev0.2.7.deb
command -v gh >/dev/null || { echo 'Install GitHub CLI and run gh auth login.' >&2; exit 1; }
gh auth status --hostname github.com
commit=$(git rev-parse HEAD)
[[ $(git ls-remote origin refs/heads/main | cut -f1) == "$commit" ]] || {
    echo 'Run from the published main commit.' >&2; exit 1;
}
git diff --quiet HEAD -- . || { echo 'Commit deployment changes first.' >&2; exit 1; }
bash console.sh prepare "$store/$file"
(cd "$store" && sha256sum -c "$file.sha256")
bash console.sh docker check
gh release create "$release" "$store/$file" "$store/$file.sha256" \
    --repo "$repo" --draft --target "$commit" --title "$release · Revo3 遥操作上位机" \
    --notes "适用 Ubuntu 22.04 amd64、Revo3 和 MANUS。软件包 0.2.7，上位机 v0.0.4，Vector v1.0.0 / v1.1.0，Revo3 SDK v2.3.5。请按[部署指南](https://github.com/$repo/blob/$commit/operator-console/README.md)安装，避免覆盖同名整机软件。"
