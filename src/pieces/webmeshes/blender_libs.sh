#!/bin/sh
# The Legion is a server install without the X11 / GL client libraries Blender links against. No root: fetch the Ubuntu packages and unpack them
# into a private folder; run Blender through ~/chess180/tools/blender.sh, which adds that folder to the library path. Nothing in the system changes.
set -e
T="$HOME/chess180/tools"; mkdir -p "$T/debs" "$T/syslibs"; cd "$T/debs"
apt-get download libxrender1 libxxf86vm1 libxfixes3 libxi6 libsm6 libice6 libgl1 libglvnd0 libglx0 2>&1 | tail -3
for d in *.deb; do dpkg -x "$d" "$T/syslibs"; done
cat > "$T/blender.sh" <<'EOS'
#!/bin/sh
T="$HOME/chess180/tools"
LD_LIBRARY_PATH="$T/syslibs/usr/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" exec "$T/blender-4.2.9-linux-x64/blender" "$@"
EOS
chmod +x "$T/blender.sh"
ls "$T/debs" | tr "\n" " "; echo
LD_LIBRARY_PATH="$T/syslibs/usr/lib/x86_64-linux-gnu" ldd "$T/blender-4.2.9-linux-x64/blender" | grep "not found" || echo "all shared libraries found"
"$T/blender.sh" -b --version 2>&1 | head -3
echo LIBS_DONE
