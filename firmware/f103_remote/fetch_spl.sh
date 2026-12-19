#!/usr/bin/env bash
# 下载 STM32F10x 标准外设库 v3.5（ST 官方包需要登录，这里用 GitHub 上的镜像并钉死提交）。
# 下载到 firmware/f103_remote/third_party/spl，不提交进仓库（已写入 .gitignore）。
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
dest="$here/third_party/spl"
repo="https://github.com/wajatimur/stm32f10x-stdperiph-lib.git"
commit="afa743577f2784e95be2d5003380fdb84a702519"
if [ ! -d "$dest/Libraries" ]; then
  mkdir -p "$here/third_party"
  git clone --quiet "$repo" "$dest"
  git -C "$dest" checkout --quiet "$commit"
fi
# 这个镜像把 CMSIS V1.30 的 core_cm3.h 改名成了 core_cm3.h.old，复制回原名
core="$dest/Libraries/CMSIS/CM3/CoreSupport"
[ -f "$core/core_cm3.h" ] || cp "$core/core_cm3.h.old" "$core/core_cm3.h"
echo "SPL ready at $dest ($commit)"
