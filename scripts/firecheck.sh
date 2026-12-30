#!/usr/bin/env bash

source "$(dirname "${BASH_SOURCE[0]}")/env.sh" || exit 2

echo "========================================"
echo " FIRE UAV READY CHECK"
echo "========================================"

LP=$(timeout 4 ros2 topic echo \
    /fmu/out/vehicle_local_position \
    --qos-reliability best_effort \
    --once 2>/dev/null)

if [ -z "$LP" ]; then
    echo "PX4 local position : FAIL (no data)"
    echo "RESULT             : NOT READY"
    exit 1
fi

VS=$(timeout 4 ros2 topic echo \
    /fmu/out/vehicle_status_v1 \
    --qos-reliability best_effort \
    --once 2>/dev/null)

if [ -z "$VS" ]; then
    echo "RESULT: NOT READY (no vehicle_status_v1)"
    exit 1
fi

get_lp()
{
    echo "$LP" | grep -m1 "^$1:" | awk '{print $2}'
}

get_vs()
{
    echo "$VS" | grep -m1 "^$1:" | awk '{print $2}'
}

XY=$(get_lp xy_valid)
Z=$(get_lp z_valid)
VXY=$(get_lp v_xy_valid)
VZ=$(get_lp v_z_valid)
DR=$(get_lp dead_reckoning)
HDG=$(get_lp heading_good_for_control)

X=$(get_lp x)
Y=$(get_lp y)
ZZ=$(get_lp z)

PREFLIGHT=$(get_vs pre_flight_checks_pass)
FAILSAFE=$(get_vs failsafe)

echo "Position NED       : x=$X  y=$Y  z=$ZZ"
echo "xy_valid           : $XY"
echo "z_valid            : $Z"
echo "v_xy_valid         : $VXY"
echo "v_z_valid          : $VZ"
echo "dead_reckoning     : $DR"
echo "heading_good       : $HDG"
echo "preflight          : $PREFLIGHT"
echo "failsafe           : $FAILSAFE"
echo

if \
    [ "$XY" = "true" ] && \
    [ "$Z" = "true" ] && \
    [ "$VXY" = "true" ] && \
    [ "$VZ" = "true" ] && \
    [ "$DR" = "false" ] && \
    [ "$HDG" = "true" ] && \
    [ "$PREFLIGHT" = "true" ] && \
    [ "$FAILSAFE" = "false" ]; then

    echo "RESULT: READY"
    exit 0

else
    echo "RESULT: NOT READY"
    exit 1
fi
