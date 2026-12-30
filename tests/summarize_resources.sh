#!/usr/bin/env bash
# 从 profile_replay.sh 的采样汇总等效实时核数及七进程同时刻的峰值内存。
set -euo pipefail
awk -F, -v lo="${2:?统计起点（Bag 秒）}" -v hi="${3:?统计终点（Bag 秒）}" '
BEGIN {
    split("timeline_node localization_fr fastlio_mapping adapter ekf_node ndt_localizer fusion_node", names, " ")
    for (i in names) wanted[names[i]]=1
}
NR==1 || $1+0<lo || $1+0>hi || !($2 in wanted) {next}
{
    p=$2
    if ($5+0<=0 || seen[$1,p]++ || (p in end && ($1<=end[p] || $3<ticks[p]))) bad=1
    if (!(p in start)) { start[p]=$1; first[p]=$3; hz[p]=$5 }
    if (hz[p]!=$5) bad=1
    end[p]=$1; ticks[p]=$3
    count[$1]++
    rss[$1]+=$4
    if ($6=="") missing=1
    else pss[$1]+=$6
}
END {
    for (i=1;i<=7;i++) {
        p=names[i]
        if (!(p in start) || end[p]<=start[p] || start[p]-lo>2 || hi-end[p]>2) bad=1
    }
    for (t in count) {
        if (count[t]!=7) { ++skipped; continue }
        ++complete
        if (rss[t]>mr) mr=rss[t]
        if (pss[t]>mp) mp=pss[t]
    }
    if (skipped) printf "跳过 %d 个进程采样不全的内存时刻\n",skipped > "/dev/stderr"
    if (bad || hi<=lo || complete<2) {
        print "进程数据不完整、时间区间异常或进程重启" > "/dev/stderr"
        exit 2
    }
    for (i=1;i<=7;i++) {
        p=names[i]
        cores=(ticks[p]-first[p])/hz[p]/(end[p]-start[p])
        total+=cores
        printf "%-18s %.3f cores\n",p,cores
    }
    printf "total %.3f cores, peak RSS %.1f MiB, peak PSS %s\n",total,mr/1024,missing?"NA":sprintf("%.1f MiB",mp/1024)
}' "${1:?回放目录}/resources.csv"
