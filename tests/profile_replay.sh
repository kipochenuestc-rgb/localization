#!/usr/bin/env bash
# 在回放容器内以 1 Hz 读取进程累计 CPU 时间和 RSS、PSS。仅参与资源测试。
set -eu
out=$1
hz=$(getconf CLK_TCK)
page_kib=$(($(getconf PAGESIZE) / 1024))
echo 'bag_s,process,user_system_ticks,rss_kib,ticks_per_sec,pss_kib' > "$out/resources.csv"
while true; do
    # WSL 中快照替换与进程退出可能恰好落在采样时刻。跳过该样本，继续后续采集。
    if t=$(cat "$out/clock" 2>/dev/null) && [[ $t =~ ^[0-9]+([.][0-9]+)?$ ]]; then
        awk -v t="$t" -v hz="$hz" -v page="$page_kib" 'BEGIN {
          for (i=1;i<ARGC;++i) {
            path=ARGV[i]
            ok=(getline < path)
            close(path)
            if (ok!=1 || $2 !~ /^\((fusion_node|fastlio_mapping|adapter|localization_fr|ndt_localizer|ekf_node|timeline_node)\)$/) continue
            gsub(/[()]/,"",$2)
            file="/proc/" $1 "/smaps_rollup"
            pss=""
            while ((getline line < file)>0)
                if (line ~ /^Pss:/) { split(line,a," "); pss=a[2]; break }
            close(file)
            print t "," $2 "," $14+$15 "," $24*page "," hz "," pss
          }
          exit
        }' /proc/[0-9]*/stat >> "$out/resources.csv"
    fi
    sleep 1
done &
exec bash /repo/scripts/run_fusion.sh "$@"
