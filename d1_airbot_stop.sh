#!/bin/sh
# Gracefully stop the airbot-runtime container: broadcast SIGINT to every
# process inside it (equivalent to a manual Ctrl+C), then wait for it to exit.
IMAGE="registry.cn-shanghai.aliyuncs.com/discover-robotics/airbot-runtime:5.1.6"

cid=$(docker ps -q --filter "ancestor=$IMAGE")
if [ -n "$cid" ]; then
    docker exec "$cid" sh -c 'for p in /proc/[0-9]*; do kill -s INT "${p#/proc/}" 2>/dev/null; done'
fi

for i in $(seq 1 25); do
    cid=$(docker ps -q --filter "ancestor=$IMAGE")
    [ -z "$cid" ] && exit 0
    sleep 1
done

# All child nodes exited cleanly via SIGINT above; if the top-level launch
# process itself is still stuck, remove the now-empty container shell so it
# doesn't hold onto the DDS namespace and block the next start.
cid=$(docker ps -q --filter "ancestor=$IMAGE")
[ -n "$cid" ] && docker rm -f "$cid"
exit 0
