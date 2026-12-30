#!/usr/bin/env bash
# 只分析 TEST_ACCURACY=1 与 TEST_OUTAGE 同时启用的单段回放。
set -euo pipefail
cd "${1:?回放目录}"
read -r start duration < <(awk -F '[:,]' '/"start"/ {s=$2} /"duration"/ {d=$2} END {print s+0,d+0}' test_outage.json)
awk -F, -v t="$start" -v d="$duration" '
function abs(x) {return x<0 ? -x : x}
FNR==1 {next}
NR==FNR {
    ++n
    stamps[n]=$1-t
    sig[n]=$6
    if(n>1 && stamps[n]-stamps[n-1]>gap) gap=stamps[n]-stamps[n-1]
    if($2=="laser_fallback" && stamps[n]>=0 && stamps[n]<d) ++local_count
    last=$2
    next
}
{
    ++m
    if (m>n || abs(sig[m]*3-$3)>.00001 || $2 !~ /^[012]$/) mismatch++
    s=stamps[m]
    if(s<0) next
    if(s<d) {
        ++samples
        if(s<=3 && $4+0>short_peak) short_peak=$4+0
        if(s<=10 && $4+0>peak) peak=$4+0
        if(s<=3 && $2>0) short_alerts++
        if(s<=10 && $2==2) early_errors++
        if($2==2 && !errors++) first=s
        if(s<=30) at30=$4
        if(s<=60) at60=$4
    } else {
        if($2==2) post_errors++
        if($2==0 && !ok++) recovered=s-d
    }
    level=$2
}
END {
    if (m!=n || mismatch || !local_count || !samples || !ok || d<=0 || stamps[1]>0 || stamps[n]<d+2) {
        print "数据不完整或精度诊断无法配对" > "/dev/stderr"
        exit 2
    }
    print "start_s,duration_s,frames,local_frames,max_gap_s,peak_first3_m,peak_first10_m,first_error_s,at30_m,at60_m,errors,post_errors,first_ok_after_s"
    printf "%.2f,%.2f,%d,%d,%.4f,%.5f,%.5f,%s,%s,%s,%d,%d,%.3f\n",t,d,samples,local_count,gap,short_peak,peak,(errors?first:"-"),(d>=30?at30:"-"),(d>=60?at60:"-"),errors,post_errors,recovered
    if (short_alerts || early_errors || errors || post_errors || gap>.30 || last!="pose" || level!=0) exit 1
}' received.csv accuracy.csv
if grep -Eq '"state"[[:space:]]*:[[:space:]]*"LOST"' global_states.jsonl; then
    echo "回放出现 LOST，请核对发生时刻" >&2
    exit 1
fi
