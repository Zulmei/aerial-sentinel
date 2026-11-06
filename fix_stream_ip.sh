#!/bin/bash
# fix_stream_ip.sh -- after the instance gets a new public IP, point the running web viewer and Isaac Sim's stream at it
# without rebuilding or restarting anything (the scene stays open). Run it on the instance (Brev terminal):
#   bash fix_stream_ip.sh              use this machine's current public IP
#   bash fix_stream_ip.sh <NEW_IP>     use a given IP
#   bash fix_stream_ip.sh --check      only show which IPs are in use
# Then hard-refresh the viewer tab in Chrome (Cmd+Shift+R / Ctrl+Shift+R).
# Needs the Isaac Sim Python server on 127.0.0.1:8226 (it starts automatically). The change is lost if the containers
# are recreated; a rebuild with ISAACSIM_HOST=<NEW_IP> (RUNBOOK step 4, Case B2) makes it permanent.
set -euo pipefail

isaac() {   # run Python inside Isaac Sim through its Python server, print the server's JSON reply
  python3 - "$1" <<'EOF'
import socket, sys
with socket.create_connection(("127.0.0.1", 8226), timeout=60) as s:
    s.sendall(sys.argv[1].encode()); s.shutdown(socket.SHUT_WR)
    data = b""
    while chunk := s.recv(65536):
        data += chunk
print(data.decode())
EOF
}

KEY=/exts/omni.kit.livestream.app/primaryStream/publicIp
OLD=$(isaac "import carb; print(carb.settings.get_settings().get('$KEY'))" |
      python3 -c 'import json,sys; print(json.load(sys.stdin)["output"].strip())')
VIEWER=$(docker exec isim-web-viewer-1 sh -c 'grep -ohF "'"$OLD"'" /app/dist/assets/index-*.js | head -1' || true)
PUBLIC=$(curl -s --max-time 10 ifconfig.me || true)
echo "Isaac Sim stream IP : $OLD"
if [ -n "$VIEWER" ]; then echo "web viewer has it   : yes"
else echo "web viewer has it   : NO (it uses a different IP; rebuild with RUNBOOK step 4, Case B2)"; fi
echo "public IP right now : ${PUBLIC:-unknown}"
[ "${1:-}" = "--check" ] && exit 0

NEW=${1:-$PUBLIC}
if ! [[ "$NEW" =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ ]]; then echo "not an IP: '$NEW'"; exit 1; fi
if [ "$NEW" = "$OLD" ]; then echo "already using $NEW, nothing to do"; exit 0; fi
[ -n "$VIEWER" ] || { echo "the viewer does not contain $OLD; rebuild instead (RUNBOOK step 4, Case B2)"; exit 1; }

docker exec -u 0 isim-web-viewer-1 sh -c "sed -i 's/${OLD//./\\.}/$NEW/g' /app/dist/assets/index-*.js"
isaac "
import carb, omni.kit.app
carb.settings.get_settings().set('$KEY', '$NEW')
m = omni.kit.app.get_app().get_extension_manager()
m.set_extension_enabled_immediate('omni.kit.livestream.webrtc', False)
m.set_extension_enabled_immediate('omni.kit.livestream.webrtc', True)
m.set_extension_enabled_immediate('omni.kit.livestream.app', True)   # the disable above also turns this one off
print(carb.settings.get_settings().get('$KEY'))
" >/dev/null
echo "switched $OLD -> $NEW. Hard-refresh the viewer tab: http://$NEW:8210"
