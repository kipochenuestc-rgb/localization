#!/usr/bin/env bash
# 独立核对断流来源和地图几何观测，不代替 check_outage.sh 的精度与连续性验收。
set -euo pipefail
export LC_ALL=C
cd -- "${1:?回放目录}"
kind=${2:-geometry}
[[ $kind == geometry || $kind == pure ]] || { echo "模式应为 geometry 或 pure" >&2; exit 2; }
logs=(test_outage.json sources.json quality.jsonl global_states.jsonl received.csv)
if [[ $kind == geometry || -f geometry.csv ]]; then logs+=(geometry.csv); fi
for file in "${logs[@]}"; do
    [[ -s $file ]] || { echo "$file 缺失或为空" >&2; exit 2; }
done
awk -F, -v kind="$kind" '
function fail(msg) {
    print FILENAME ":" FNR " " msg > "/dev/stderr"
    invalid=1
    exit 2
}
# 仅解析本仓库写出的扁平标量字段，避免依赖 JSON 字段顺序或 jq。
function field(key,    value) {
    if (!match($0,"\"" key "\"[[:space:]]*:[[:space:]]*[^,}[:space:]]+")) fail("缺少 " key)
    value=substr($0,RSTART,RLENGTH)
    sub(/^[^:]*:[[:space:]]*/,"",value)
    gsub(/"/,"",value)
    return value
}
function number(value) {
    if (value !~ /^[-+]?([0-9]+([.][0-9]*)?|[.][0-9]+)([eE][-+]?[0-9]+)?$/) fail("数值无效 " value)
    return value+0
}
function peak(a,b) { return a>b ? a : b }
function stat(x,n) { return n ? sprintf("%.6f",x/n) : "NA" }
{ sub(/\r$/,"") }
FILENAME=="test_outage.json" {
    if (/"start"/) { t=number(field("start")); haveStart=1 }
    if (/"duration"/) d=number(field("duration"))
    next
}
FILENAME=="sources.json" {
    if (/"origin_ns"/) { origin=number(field("origin_ns"))*1e-9; haveOrigin=1 }
    next
}
!haveStart || !haveOrigin || d<=0 { fail("缺少断流区间或 Bag 时间原点") }
FILENAME=="quality.jsonl" {
    s=number(field("stamp_s"))-origin-t
    if (s>=0 && s<d) ndt++
    next
}
FILENAME=="global_states.jsonl" {
    if (field("state")=="LOST") lost++
    s=number(field("bag_s"))-t
    # 精度 OK、NDT/EKF 接管和所有传感器正常是三个不同的事件。
    if (s>=d) {
        lastState=field("state")
        lastGnss=field("gnss_ok")
        lastEkf=(field("pose_source")=="ekf" && field("ndt_ok")=="true")
        if (lastEkf && !haveEkf) { firstEkf=s-d; haveEkf=1 }
        if (lastEkf && lastState=="NORMAL" && !haveNormal) { firstNormal=s-d; haveNormal=1 }
    }
    # 前 0.6 秒允许沿用失联前尚未超时的观测，禁止将后续帧计算成正常融合。
    if (s>=0.6 && s<d) {
        states++
        source=field("pose_source")
        mode=field("mode")
        if (field("ndt_ok")!="false" || field("gnss_ok")!="false" ||
            source ~ /^(ekf|ekf_prediction|rejoining)$/ || mode ~ /^(ndt|gnss)$/) leak++
    }
    next
}
FILENAME=="received.csv" {
    if (FNR==1) next
    s=number($1)-t
    if (s<0) before++
    else if (s>=d) after++
    else if (s>=0.6) {
        outputs++
        if ($2=="pose" || $2=="gnss_fallback") absolute++
    }
    next
}
FILENAME=="geometry.csv" {
    if (FNR==1) {
        if ($0!="bag_s,accepted,reason,planes,rmse_m,dx_m,dy_m,dyaw_deg,sigma_m,compute_ms")
            fail("geometry.csv 列名或顺序不匹配")
        next
    }
    if (NF!=10 || $2 !~ /^(0|1|true|false)$/) fail("几何观测记录无效")
    s=number($1)-t
    if (s<0 || s>=d) next
    if (attempts && s<previous) fail("几何观测时间倒退")
    previous=s
    # 计算开销统计所有尝试，几何质量与修正只统计被接纳的帧。
    ms=number($10)
    if (ms<0) fail("几何观测耗时为负")
    attempts++; cpu+=ms; slow=peak(slow,ms)
    if ($2==0 || $2=="false") next
    if (number($4)<=0 || number($9)<=0) fail("接纳的观测缺少平面或有效标准差")
    r=number($5); x=number($6); y=number($7); yaw=number($8)
    if (r<0) fail("残差为负")
    h=sqrt(x*x+y*y)
    if (yaw<0) yaw=-yaw
    accepted++
    gap=peak(gap,s-last); last=s
    rmse+=r; maxR=peak(maxR,r)
    horizontal+=h; maxH=peak(maxH,h)
    angle+=yaw; maxA=peak(maxA,yaw)
}
END {
    if (invalid) exit 2
    if (!before || !after || !states || !outputs) fail("输出未覆盖断流区间")
    # 计入开始到首次接纳、末次接纳到恢复两段，纯推算的最长缺口即断流时长。
    gap=peak(gap,d-last)
    print "mode,ndt_in_outage,unexpected_states,unexpected_outputs,lost,attempts,accepted,max_gap_s,rmse_mean_m,rmse_max_m,xy_mean_m,xy_max_m,yaw_abs_mean_deg,yaw_abs_max_deg,compute_mean_ms,compute_max_ms,ekf_recovery_s,first_normal_s,final_state,final_gnss_ok"
    printf "%s,%d,%d,%d,%d,%d,%d,%.6f,%s,%s,%s,%s,%s,%s,%s,%s",kind,ndt,leak,absolute,lost,attempts,accepted,gap,stat(rmse,accepted),stat(maxR,accepted>0),stat(horizontal,accepted),stat(maxH,accepted>0),stat(angle,accepted),stat(maxA,accepted>0),stat(cpu,attempts),stat(slow,attempts>0)
    printf ",%s,%s,%s,%s\n",stat(firstEkf,haveEkf),stat(firstNormal,haveNormal),lastState,lastGnss
    if (ndt || leak || absolute || lost || !lastEkf || (kind=="pure" ? accepted!=0 : accepted<1)) exit 1
}' "${logs[@]}"
