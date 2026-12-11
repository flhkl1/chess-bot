cd ~/Desktop/chess/chess-bot-long-arm || exit 1
xa=$(ls /run/user/1000/.mutter-Xwaylandauth* 2>/dev/null | head -1)
export DISPLAY=:0 XAUTHORITY="$xa" XDG_RUNTIME_DIR=/run/user/1000 WAYLAND_DISPLAY=wayland-0 DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1000/bus
rm -f calib/main42/corners.csv
gnome-terminal --title="FREE DRIVE: record the corner centres" -- bash -c 'cd ~/Desktop/chess/chess-bot-long-arm; echo; echo "Type FREE DRIVE then Enter: the arm goes LIMP (hold it)."; echo "Then put the closed jaw tip on the CENTRE of a1, press Enter; then h1, h8, a8. Ctrl-C when done."; echo; scripts/long_arm/ik.sh fk --out calib/main42/corners.csv; echo; echo "recorded:"; cat calib/main42/corners.csv; exec bash' &
sleep 4; pgrep -af "[g]nome-terminal" | head -2 | cut -c1-80; pgrep -af "[r]un.py fk" | cut -c1-80
