#!/usr/bin/env bash

cd "$HOME/A3/G1_Gazebo_Hall_Lab"
source env.sh

echo "===== 检查重复节点 ====="

nodes=$(ros2 node list 2>/dev/null)

for node in map_server amcl planner_server controller_server bt_navigator
do
    count=$(printf '%s\n' "$nodes" | grep -xc "/$node" || true)

    echo "$node: $count instance(s)"

    if [ "$count" -ne 1 ]; then
        echo "STOP: $node missing or duplicated"
        exit 1
    fi
done

echo "===== 检查时间同步 ====="

/usr/bin/python3 walk_patch/check_sync.py || exit 1

echo "===== 检查生命周期 ====="

for node in map_server amcl planner_server controller_server bt_navigator
do
    ready=0

    for attempt in $(seq 1 12)
    do
        state=$(timeout 5s ros2 lifecycle get "/$node" 2>/dev/null)
        echo "$node: $state"

        if [[ "$state" == "active [3]" ]]; then
            ready=1
            break
        fi

        sleep 2
    done

    if [ "$ready" -ne 1 ]; then
        echo "STOP: $node not active"
        exit 1
    fi
done

echo "===== 检查全局TF ====="

timeout 25s ros2 run tf2_ros tf2_echo map base_link \
    > /tmp/g1_tf_check.log 2>&1 || true

if ! grep -q "Translation:" /tmp/g1_tf_check.log; then
    cat /tmp/g1_tf_check.log
    echo "STOP: TF not ready"
    exit 1
fi

echo "PASS: All navigation checks passed"
echo "===== 开始十点自主巡检 ====="

exec bash walk_patch/run_patrol.sh
