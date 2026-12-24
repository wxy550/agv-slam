#!/usr/bin/env bash
# 紧急停止：杀掉导航节点，让底盘看门狗接管停车
pkill -9 -f "agv_base/nav_node" 2>/dev/null
python3 -c "
import json,time
json.dump({'x':0.0,'z':0.0,'t':time.time()}, open('/tmp/agv_cmd.json','w'))
"
sleep 1
echo "nav_node 已停止，命令文件已写零"
tail -3 /tmp/nav.log | grep -a 定位 || true
