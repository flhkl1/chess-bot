cd ~/Desktop/chess/chess-bot-long-arm || exit 1
xa=$(ls /run/user/1000/.mutter-Xwaylandauth* 2>/dev/null | head -1)
export DISPLAY=:0 XAUTHORITY="$xa" XDG_RUNTIME_DIR=/run/user/1000 WAYLAND_DISPLAY=wayland-0 DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1000/bus
rm -f calib/main42/live.done
setsid nohup cheese > calib/main42/cheese.log 2>&1 < /dev/null &
sleep 5
pgrep -x cheese >/dev/null && echo "CHEESE OPEN on the robot PC screen" || { echo "cheese failed:"; tail -n 3 calib/main42/cheese.log | cut -c1-200; }
