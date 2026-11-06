"""Minimal MCP server that forwards Python code to a running Isaac Sim.

Isaac Sim must have the `isaacsim.code_editor.python_server` extension enabled
(Window > Extensions). It listens on 127.0.0.1:8226 by default.

Run it where that port is reachable. From a laptop, tunnel the port first:
    ssh -L 8226:127.0.0.1:8226 <user>@<host>
  On Brev (after `brev login` and `brev refresh` on the laptop), the gateway entry works:
    ssh -F ~/.brev/ssh_config -o ControlMaster=no -N -L 8226:127.0.0.1:8226 <brev-instance>

Install:  python3 -m pip install "mcp[cli]<2"     (this script uses the mcp v1 API)
Run:      python isaac_mcp.py            (stdio transport, started by the MCP client)

Environment variables (optional):
    ISAAC_HOST  default 127.0.0.1
    ISAAC_PORT  default 8226

WARNING: run_python executes arbitrary code inside Isaac Sim. Keep the port on
localhost, never expose it in the firewall, and save a backup of the scene first.
"""

import json
import os
import socket

from mcp.server.fastmcp import FastMCP

HOST = os.environ.get("ISAAC_HOST", "127.0.0.1")
PORT = int(os.environ.get("ISAAC_PORT", "8226"))
TIMEOUT_S = 120

mcp = FastMCP("isaac-sim")


def _send(code: str) -> dict:
    """Send code to the Isaac Sim Python server and return its JSON reply."""
    with socket.create_connection((HOST, PORT), timeout=TIMEOUT_S) as s:
        s.sendall(code.encode("utf-8"))
        s.shutdown(socket.SHUT_WR)  # required: tells the server the code is complete
        data = b""
        while chunk := s.recv(65536):
            data += chunk
    return json.loads(data.decode("utf-8"))


@mcp.tool()
def run_python(code: str) -> str:
    """Run Python code inside the running Isaac Sim and return the result.

    Variables and imports persist between calls. Top-level await works.
    Returns JSON with status, output (printed text), result (for a final
    expression), and error details if something failed.
    """
    try:
        return json.dumps(_send(code), indent=2)
    except OSError as exc:
        return json.dumps({"status": "error", "evalue": f"Cannot reach Isaac Sim at {HOST}:{PORT}: {exc}"})


@mcp.tool()
def list_prims(root: str = "/World", max_items: int = 200) -> str:
    """List prim paths and types under a root path on the open USD stage."""
    code = (
        "import omni.usd\n"
        "stage = omni.usd.get_context().get_stage()\n"
        f"root = {root!r}\n"
        "items = []\n"
        "for p in stage.Traverse():\n"
        "    path = str(p.GetPath())\n"
        "    if path == root or path.startswith(root.rstrip('/') + '/'):\n"
        f"        if len(items) >= {int(max_items)}: break\n"
        "        items.append(f'{path}  [{p.GetTypeName()}]')\n"
        "print('\\n'.join(items) if items else 'No prims found under ' + root)\n"
    )
    try:
        reply = _send(code)
    except OSError as exc:
        return f"Cannot reach Isaac Sim at {HOST}:{PORT}: {exc}"
    return reply.get("output") or json.dumps(reply)


@mcp.tool()
def save_scene(path: str = "/isaac-sim/drone_project.usd") -> str:
    """Export the current stage to a file inside the Isaac Sim container."""
    code = (
        "import omni.usd\n"
        f"omni.usd.get_context().get_stage().Export({path!r})\n"
        f"print('saved to {path}')\n"
    )
    try:
        return json.dumps(_send(code))
    except OSError as exc:
        return f"Cannot reach Isaac Sim at {HOST}:{PORT}: {exc}"


if __name__ == "__main__":
    mcp.run()
