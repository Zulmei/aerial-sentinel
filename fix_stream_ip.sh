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
import os, socket, sys
with socket.create_connection(("127.0.0.1", int(os.environ.get("ISAAC_PORT", "8226"))), timeout=60) as s:
    s.sendall(sys.argv[1].encode()); s.shutdown(socket.SHUT_WR)
    data = b""
    while chunk := s.recv(65536):
        data += chunk
print(data.decode())
EOF
}

KEY=/exts/omni.kit.livestream.app/primaryStream/publicIp
ISAAC_IP=$(isaac "import carb; print(carb.settings.get_settings().get('$KEY'))" |
      python3 -c 'import json,sys; print(json.load(sys.stdin)["output"].strip())')
# The viewer's IP is read from its own build, not assumed to match Isaac Sim's: after an instance restart Isaac Sim
# goes back to the IP in its container settings while the viewer keeps whatever IP this script last wrote into it.
# Any IPv4 address in the bundle counts except loopback, 0.0.0.0 and broadcast-style ones.
VIEWER_IPS=$(docker exec isim-web-viewer-1 sh -c 'cat /app/dist/assets/index-*.js' |
      grep -oE '\b([0-9]{1,3}\.){3}[0-9]{1,3}\b' | grep -vE '^(127\.|0\.0\.0\.0$|255\.)' | sort -u || true)
PUBLIC=$(curl -s --max-time 10 ifconfig.me || true)
echo "Isaac Sim stream IP : $ISAAC_IP"
echo "web viewer IP       : $(echo $VIEWER_IPS)"
echo "public IP right now : ${PUBLIC:-unknown}"
[ "${1:-}" = "--check" ] && exit 0

NEW=${1:-$PUBLIC}
if ! [[ "$NEW" =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ ]]; then echo "not an IP: '$NEW'"; exit 1; fi
COUNT=$(echo "$VIEWER_IPS" | grep -c . || true)
if [ "$COUNT" -eq 0 ]; then echo "found no IP in the web viewer's code; rebuild instead (RUNBOOK step 4, Case B2)"; exit 1; fi
if [ "$COUNT" -gt 1 ]; then
  echo "the web viewer's code contains several IPs ($(echo $VIEWER_IPS)); not sure which to replace."
  echo "rebuild instead (RUNBOOK step 4, Case B2), or replace the right one by hand:"
  echo "  docker exec -u 0 isim-web-viewer-1 sh -c \"sed -i 's/<OLD_IP>/$NEW/g' /app/dist/assets/index-*.js\""
  exit 1
fi
VIEWER_IP=$VIEWER_IPS

if [ "$VIEWER_IP" = "$NEW" ]; then echo "web viewer already uses $NEW"
else
  docker exec -u 0 isim-web-viewer-1 sh -c "sed -i 's/${VIEWER_IP//./\\.}/$NEW/g' /app/dist/assets/index-*.js"
  echo "web viewer: $VIEWER_IP -> $NEW"
fi

if [ "$ISAAC_IP" = "$NEW" ]; then echo "Isaac Sim already uses $NEW"
else
  isaac "
import carb, omni.kit.app
carb.settings.get_settings().set('$KEY', '$NEW')
m = omni.kit.app.get_app().get_extension_manager()
m.set_extension_enabled_immediate('omni.kit.livestream.webrtc', False)
m.set_extension_enabled_immediate('omni.kit.livestream.webrtc', True)
m.set_extension_enabled_immediate('omni.kit.livestream.app', True)   # the disable above also turns this one off
print(carb.settings.get_settings().get('$KEY'))
" >/dev/null
  echo "Isaac Sim : $ISAAC_IP -> $NEW"
fi
echo "done. Hard-refresh the viewer tab: http://$NEW:8210"
