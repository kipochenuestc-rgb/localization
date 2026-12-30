#!/usr/bin/env bash
# 在回放容器内以 1 Hz 读取进程累计 CPU 时间和 RSS、PSS。仅参与资源测试。
set -eu
out=$1
hz=$(getconf CLK_TCK)
page_kib=$(($(getconf PAGESIZE) / 1024))
echo 'bag_s,process,user_system_ticks,rss_kib,ticks_per_sec,pss_kib' > "$out/resources.csv"
while true; do
    if [[ -s "$out/clock" ]]; then
        t=$(<"$out/clock")
        awk -v t="$t" -v hz="$hz" -v page="$page_kib" '$2 ~ /^\((fusion_node|fastlio_mapping|adapter|localization_fr|ndt_localizer|ekf_node|timeline_node)\)$/ {
            gsub(/[()]/,"",$2)
            file="/proc/" $1 "/smaps_rollup"
            pss=""
            while ((getline line < file)>0)
                if (line ~ /^Pss:/) { split(line,a," "); pss=a[2]; break }
            close(file)
            print t "," $2 "," $14+$15 "," $24*page "," hz "," pss
        }' /proc/[0-9]*/stat >> "$out/resources.csv" 2>/dev/null || true
    fi
    sleep 1
done &
exec bash /repo/scripts/run_fusion.sh "$@"
