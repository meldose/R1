#!/usr/bin/env bash
set -euo pipefail
umask 022

# setup_lab_jetson.sh: one-shot, idempotent academy lab setup for the
# Jetson (Ubuntu 22.04, ROS 2 Humble, system python3 + unitree user-site).
#
# What it does:
#   1. Creates teilnehmer1..N (no sudo/adm), sets their password, group
#      "academy", private home directories.
#   2. Mirrors unitree's runtime into /opt/academy (read-only, root-owned):
#      the user-site Python packages, ~/.local/bin tools, Piper (+ voices),
#      CycloneDDS install, TensorRT and the unitree_ros2 message workspace.
#      Paths that point into /home/unitree are rewritten to /opt/academy.
#   3. Shares unitree's OPENAI_API_KEY via /etc/academy/openai.env
#      (root:academy 0640) and replicates the .bashrc environment + aliases.
#   4. Makes each participant's Python user-site a symlink to the shared
#      site-packages, so `python3` behaves exactly like it does for unitree.
#   5. Installs a PAM JupyterHub (systemd service, port 8000) whose
#      single-user servers and kernels get the full academy environment.
#   6. Optionally stages a course via restage_course.sh (COURSE=einsteiger or
#      COURSE=fortgeschrittene; only the last user gets the solved
#      notebooks).
#
# Re-run at any time to re-sync /opt/academy from the unitree account
# (e.g. after `pip install --user ...` as unitree).  Participants' own files
# are never touched; with COURSE set, each old ~/academy is archived to
# ~/.academy_archiv/ before the new course is installed.
#
# Usage:
#   sudo TEILNEHMER_PASSWORD='...' bash setup_lab_jetson.sh
#   sudo COURSE=einsteiger bash setup_lab_jetson.sh   # also stage a course
#   sudo bash setup_lab_jetson.sh                     # only env/runtime/hub

NUM_USERS="${NUM_USERS:-13}"
USER_PREFIX="${USER_PREFIX:-teilnehmer}"
REF_USER="${REF_USER:-unitree}"
LAB_ROOT="${LAB_ROOT:-/opt/academy}"
HUB_ROOT="${HUB_ROOT:-/opt/jupyterhub}"
HUB_PORT="${HUB_PORT:-8000}"
IDLE_TIMEOUT="${IDLE_TIMEOUT:-7200}"   # cull single-user servers idle this long (s)
SKIP_RESTAGE="${SKIP_RESTAGE:-0}"
COURSE="${COURSE:-}"            # einsteiger | fortgeschrittene (empty = leave ~/academy alone)
PASSWORD="${TEILNEHMER_PASSWORD:-}"
NODE_VERSION="20.19.0"
NODE_SHA256="dbe339e55eb393955a213e6b872066880bb9feceaa494f4d44c7aac205ec2ab9"
CHP_VERSION="4.6.3"
PY_VER="3.10"
EXTRA_GROUPS=(academy audio video render plugdev)
PRIV_GROUPS=(sudo adm admin wheel lpadmin docker lxd sambashare)
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

log() { printf '\n==> %s\n' "$*"; }
die() { echo "ERROR: $*" >&2; exit 1; }

[[ "$(id -u)" -eq 0 ]] || die "Run as root: sudo bash $0"
[[ "$NUM_USERS" =~ ^[1-9][0-9]*$ ]] && (( NUM_USERS <= 100 )) || die "NUM_USERS must be 1..100"
[[ "$USER_PREFIX" =~ ^[a-z_][a-z0-9_-]*$ ]] || die "Unsafe USER_PREFIX"
REF_HOME="$(getent passwd "$REF_USER" | cut -d: -f6)"
[[ -n "$REF_HOME" && -d "$REF_HOME" ]] || die "Reference user $REF_USER missing"
REF_SITE="$REF_HOME/.local/lib/python$PY_VER/site-packages"
for p in "$REF_SITE" "$REF_HOME/.local/bin" "$REF_HOME/.local/opt/piper" \
         "$REF_HOME/.local/share/piper/voices" "$REF_HOME/cyclonedds/install/lib/libddsc.so" \
         "$REF_HOME/TensorRT/lib" "$REF_HOME/unitree_ros2/cyclonedds_ws/install/setup.bash" \
         /opt/ros/humble/setup.bash "$REF_HOME/.bashrc"; do
  [[ -e "$p" ]] || die "Missing reference path: $p"
done
[[ -d "$REF_SITE/jupyterhub" && -d "$REF_SITE/openai" ]] || \
  die "Install jupyterhub + openai into the reference env first: sudo -u $REF_USER pip3 install --user jupyterhub openai 'brotli>=1.2'"

if [[ -z "$PASSWORD" ]]; then
  [[ -t 0 ]] || die "Set TEILNEHMER_PASSWORD when running non-interactively"
  read -r -s -p "Password for ${USER_PREFIX}1..${NUM_USERS}: " PASSWORD; echo
fi
[[ -n "$PASSWORD" && "$PASSWORD" != *:* && "$PASSWORD" != *$'\n'* ]] || die "Invalid password"

USERS=()
for ((i = 1; i <= NUM_USERS; i++)); do USERS+=("${USER_PREFIX}${i}"); done

# ---------------------------------------------------------------------------
log "1/7 Participant accounts"
groupadd -f academy
usermod -aG academy "$REF_USER"
for u in "${USERS[@]}"; do
  if ! id "$u" &>/dev/null; then
    useradd --create-home --shell /bin/bash "$u"
    echo "created $u"
  fi
  for g in "${EXTRA_GROUPS[@]}"; do getent group "$g" >/dev/null && usermod -aG "$g" "$u"; done
  for g in "${PRIV_GROUPS[@]}"; do gpasswd -d "$u" "$g" >/dev/null 2>&1 || true; done
  printf '%s:%s\n' "$u" "$PASSWORD" | chpasswd
  chmod 0750 "$(getent passwd "$u" | cut -d: -f6)"   # teilnehmer13 holds solutions
done
unset PASSWORD

# ---------------------------------------------------------------------------
log "2/7 Mirroring $REF_USER runtime into $LAB_ROOT"
install -d -m 0755 "$LAB_ROOT"
# root-owned, world-readable, keep source exec bits (+X), nobody but root may write.
sync_tree() { install -d -m 0755 "$2"; rsync -a --delete --chown=root:root --chmod=a+rX,go-w "${@:3}" "$1" "$2"; }

sync_tree "$REF_SITE/" "$LAB_ROOT/python/site-packages/"
sed -i "s|^library_path = .*|library_path = '$LAB_ROOT/cyclonedds/install/lib/libddsc.so'|" \
  "$LAB_ROOT/python/site-packages/cyclonedds/__library__.py"

sync_tree "$REF_HOME/.local/bin/" "$LAB_ROOT/bin/" --exclude=claude --exclude=codex --exclude=piper --exclude=academy-singleuser --exclude=academy-selftest
cat >"$LAB_ROOT/bin/piper" <<EOF
#!/bin/sh
# Piper TTS launcher (shared academy copy).
DIR="$LAB_ROOT/piper"
export LD_LIBRARY_PATH="\$DIR\${LD_LIBRARY_PATH:+:\$LD_LIBRARY_PATH}"
exec "\$DIR/piper" --espeak_data "\$DIR/espeak-ng-data" "\$@"
EOF
cat >"$LAB_ROOT/bin/academy-singleuser" <<EOF
#!/bin/bash
# JupyterHub single-user launcher: start from a clean PATH (not the Hub venv),
# then load exactly the shell environment participants get in a terminal.
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
source "$LAB_ROOT/academy-env.sh"
cd "\$HOME"
exec /usr/bin/python3 -m jupyterhub.singleuser "\$@"
EOF
cat >"$LAB_ROOT/bin/academy-selftest" <<'EOF'
#!/bin/bash
# Checks that this account has the full academy environment. Run: academy-selftest
source /opt/academy/academy-env.sh
cd "$HOME"
rc=0
check() { if eval "$2" >/dev/null 2>&1; then echo "ok   $1"; else echo "FAIL $1"; rc=1; fi; }
check "python env (sdk, cyclonedds, openai, jupyter, ros msgs)" \
  "python3 -c 'import cyclonedds, unitree_sdk2py, openai, jupyterlab, jupyterhub, numpy, cv2, rclpy, unitree_hg.msg; from cyclonedds.__library__ import library_path; assert library_path.startswith(\"/opt/academy/\")'"
check "jupyterlab enabled (else /lab is 404)" \
  "python3 -c 'import os; from jupyter_core.paths import jupyter_config_path; assert any(os.path.isfile(os.path.join(d, \"jupyter_server_config.d\", \"jupyterlab.json\")) for d in jupyter_config_path())'"
check "jupyterlab app assets (else 'assets not found')" \
  "python3 -c 'import os; from jupyterlab.commands import get_app_dir; assert os.path.isfile(os.path.join(get_app_dir(), \"static\", \"package.json\"))'"
check "OPENAI_API_KEY set" '[ -n "$OPENAI_API_KEY" ]'
check "codex (logged in with lab API key)" 'codex --version && codex login status'
check "claude code installed" 'claude --version'
check "CYCLONEDDS_URI -> eth0" '[[ "$CYCLONEDDS_URI" == *eth0* ]]'
check "piper + en_US voice" 'piper --help && test -f ~/.local/share/piper/voices/en_US-lessac-medium/en_US-lessac-medium.onnx'
check "ollama reachable" 'curl -fsS "$OLLAMA_HOST/api/version"'
check "ros2 unitree_api/hg/go packages" \
  'for p in unitree_api unitree_hg unitree_go; do ros2 pkg prefix $p | grep -q /opt/academy/ || exit 1; done'
check "ros2 unitree message types" \
  'ros2 interface show unitree_hg/msg/LowState && ros2 interface show unitree_go/msg/SportModeState && ros2 interface show unitree_api/msg/Request'
check "sdk_wrapper IK deps (hand_pose_navigation)" \
  "python3 -c 'from hand_pose_navigation.arm_fk import ArmFK; from hand_pose_navigation.arm_ik import ArmIK'"
# Live robot data (only meaningful when the G1 is on and eth0 is connected).
if [[ "${1:-}" == "--robot" ]]; then
  check "robot: ros2 /lowstate" 'timeout 15 ros2 topic echo --once /lowstate unitree_hg/msg/LowState'
  check "robot: ros2 /odommodestate" 'timeout 15 ros2 topic echo --once /odommodestate unitree_go/msg/SportModeState'
  check "robot: SDK rt/lowstate on eth0" "timeout 20 python3 -c '
import time
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
ChannelFactoryInitialize(0, \"eth0\")
s = ChannelSubscriber(\"rt/lowstate\", LowState_); s.Init()
t = time.time()
while time.time() - t < 10:
    if s.Read(1.0) is not None: raise SystemExit(0)
raise SystemExit(1)'"
fi
exit $rc
EOF
chmod 0755 "$LAB_ROOT/bin/piper" "$LAB_ROOT/bin/academy-singleuser" "$LAB_ROOT/bin/academy-selftest"

# Jupyter (pip --user) keeps its server-extension enable files in
# ~/.local/etc/jupyter and the JupyterLab app/assets in ~/.local/share/jupyter.
# Without them the single-user server has no /lab (404 after login).
sync_tree "$REF_HOME/.local/etc/jupyter/" "$LAB_ROOT/jupyter/etc/"
sync_tree "$REF_HOME/.local/share/jupyter/" "$LAB_ROOT/jupyter/share/" --exclude=runtime

# sdk_wrapper.py imports hand_pose_navigation (ArmFK/ArmIK) from two levels
# above itself, i.e. g1/ for unitree but ~/academy for staged participant
# copies. Share the package's Python sources and put them on PYTHONPATH.
g1_dir="$(cd "$SCRIPT_DIR/../.." && pwd)"
[[ -f "$g1_dir/hand_pose_navigation/arm_ik.py" ]] || die "Missing $g1_dir/hand_pose_navigation"
sync_tree "$g1_dir/hand_pose_navigation/" "$LAB_ROOT/lib/hand_pose_navigation/" \
  -m --exclude=__pycache__ --include='*/' --include='*.py' --exclude='*'

# Codex + Claude Code: same versions unitree runs (resolved from its symlinks).
# Only the binaries are shared; unitree's personal logins are NOT copied.
codex_bin_dir="$(dirname "$(readlink -f "$REF_HOME/.local/bin/codex")")"
claude_bin="$(readlink -f "$REF_HOME/.local/bin/claude")"
[[ -x "$codex_bin_dir/codex" && -x "$claude_bin" ]] || die "codex/claude binaries of $REF_USER not found"
sync_tree "$codex_bin_dir/" "$LAB_ROOT/tools/codex/"
install -d -m 0755 "$LAB_ROOT/tools/claude"
install -m 0755 -o root -g root "$claude_bin" "$LAB_ROOT/tools/claude/claude"
ln -sfn "$LAB_ROOT/tools/codex/codex" "$LAB_ROOT/bin/codex"
ln -sfn "$LAB_ROOT/tools/claude/claude" "$LAB_ROOT/bin/claude"

sync_tree "$REF_HOME/.local/opt/piper/" "$LAB_ROOT/piper/"
sync_tree "$REF_HOME/.local/share/piper/voices/" "$LAB_ROOT/piper-voices/"
sync_tree "$REF_HOME/cyclonedds/install/" "$LAB_ROOT/cyclonedds/install/"
sync_tree "$REF_HOME/TensorRT/" "$LAB_ROOT/TensorRT/" --exclude=samples --exclude=data --exclude=doc

ws_src="$REF_HOME/unitree_ros2/cyclonedds_ws/install"
ws_dst="$LAB_ROOT/unitree_ros2/cyclonedds_ws/install"
sync_tree "$ws_src/" "$ws_dst/"
grep -rlIZ "$REF_HOME/unitree_ros2" "$ws_dst" | xargs -0 -r sed -i "s|$REF_HOME/unitree_ros2|$LAB_ROOT/unitree_ros2|g"

# Unitree SDK writes a CycloneDDS trace to a fixed /tmp/cdds.LOG; with
# several accounts the second one cannot open the first one's file.
# CycloneDDS expands ${USER} in its config, so give each account its own.
chan_cfg=/usr/local/lib/python$PY_VER/dist-packages/unitree_sdk2py/core/channel_config.py
[[ -f "$chan_cfg" ]] && sed -i 's|/tmp/cdds\.LOG|/tmp/cdds-${USER}.LOG|' "$chan_cfg"

# ---------------------------------------------------------------------------
log "3/7 Shared environment, aliases and OpenAI key"
install -d -m 0755 /etc/academy
key_line="$(grep -E '^[[:space:]]*export[[:space:]]+OPENAI_API_KEY=' "$REF_HOME/.bashrc" | tail -n1 || true)"
[[ -n "$key_line" ]] || echo "warning: no OPENAI_API_KEY found in $REF_HOME/.bashrc" >&2
printf '# Managed by setup_lab_jetson.sh (copied from %s/.bashrc)\n%s\n' "$REF_HOME" "$key_line" >/etc/academy/openai.env
chown root:academy /etc/academy/openai.env
chmod 0640 /etc/academy/openai.env

cat >"$LAB_ROOT/academy-env.sh" <<EOF
# Managed by setup_lab_jetson.sh: mirrors the environment of $REF_USER's ~/.bashrc.
# Safe for non-interactive use (sourced by the JupyterHub single-user launcher).
export CUDA_HOME=/usr/local/cuda-12.6
export CUDAToolkit_ROOT=\$CUDA_HOME
export TensorRT_ROOT=$LAB_ROOT/TensorRT
export PATH=$LAB_ROOT/bin:\$CUDA_HOME/bin:\$TensorRT_ROOT/bin:\$PATH
export LD_LIBRARY_PATH=\$TensorRT_ROOT/lib:\$CUDA_HOME/lib64\${LD_LIBRARY_PATH:+:\$LD_LIBRARY_PATH}
[ -r /etc/academy/openai.env ] && . /etc/academy/openai.env
# Optional: put "export ANTHROPIC_API_KEY=..." here to log Claude Code in for everyone.
[ -r /etc/academy/anthropic.env ] && . /etc/academy/anthropic.env
# Claude Code lives read-only in $LAB_ROOT/tools; updates come from re-running setup.
export DISABLE_AUTOUPDATER=1
export OLLAMA_HOST=http://127.0.0.1:11434
export G1_PIPER_BIN=$LAB_ROOT/bin/piper
export G1_PIPER_VOICE_DIR=$LAB_ROOT/piper-voices
export CYCLONEDDS_HOME=$LAB_ROOT/cyclonedds/install
source /opt/ros/humble/setup.bash
source $ws_dst/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=0
export PYTHONPATH=$LAB_ROOT/lib\${PYTHONPATH:+:\$PYTHONPATH}
# unitree's user-level Jupyter config + data (JupyterLab enablement, assets, kernels).
export JUPYTER_CONFIG_PATH=$LAB_ROOT/jupyter/etc
export JUPYTER_PATH=$LAB_ROOT/jupyter/share
# JupyterLab is a user install, so it would look for its built app in each
# user's ~/.local/share/jupyter/lab ("application assets not found").
export JUPYTERLAB_DIR=$LAB_ROOT/jupyter/share/lab
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="eth0" priority="default" multicast="default"/></Interfaces></General></Domain></CycloneDDS>'
EOF

{
  echo "# Managed by setup_lab_jetson.sh: aliases from $REF_USER's ~/.bashrc"
  # Skip aliases that need sudo or read unitree-private files.
  grep -E '^[[:space:]]*alias[[:space:]]+' "$REF_HOME/.bashrc" | grep -vE '^[[:space:]]*alias[[:space:]]+(esp|gtk)=' || true
  echo 'alias esp="nano ~/.bashrc"'
} >"$LAB_ROOT/academy-aliases.sh"
chmod 0644 "$LAB_ROOT/academy-env.sh" "$LAB_ROOT/academy-aliases.sh"

# ---------------------------------------------------------------------------
log "4/7 Per-user home configuration"
MARK_BEGIN='# >>> academy environment (managed by setup_lab_jetson.sh) >>>'
MARK_END='# <<< academy environment (managed by setup_lab_jetson.sh) <<<'
for u in "${USERS[@]}"; do
  h="$(getent passwd "$u" | cut -d: -f6)"
  [[ -f "$h/.bashrc" ]] || install -o "$u" -g "$u" -m 0644 /etc/skel/.bashrc "$h/.bashrc"
  sed -i "\\|$MARK_BEGIN|,\\|$MARK_END|d" "$h/.bashrc"
  printf '\n%s\nsource %s/academy-env.sh\nsource %s/academy-aliases.sh\n%s\n' \
    "$MARK_BEGIN" "$LAB_ROOT" "$LAB_ROOT" "$MARK_END" >>"$h/.bashrc"

  # Python user-site -> shared site-packages (same sys.path order as unitree).
  site="$h/.local/lib/python$PY_VER/site-packages"
  runuser -u "$u" -- install -d "$h/.local/lib/python$PY_VER" "$h/.local/share/piper" "$h/.cache"
  if [[ -d "$site" && ! -L "$site" ]]; then
    mv "$site" "$site.bak.$(date +%Y%m%d%H%M%S)"
    echo "moved $u's private site-packages aside"
  fi
  ln -sfn "$LAB_ROOT/python/site-packages" "$site"
  chown -h "$u:$u" "$site"
  voices="$h/.local/share/piper/voices"   # sdk_wrapper.py hardcodes this path
  [[ -e "$voices" && ! -L "$voices" ]] || { ln -sfn "$LAB_ROOT/piper-voices" "$voices"; chown -h "$u:$u" "$voices"; }

  # Codex: unitree's model settings, trusted ~/academy, logged in with the lab
  # OpenAI API key (not unitree's personal ChatGPT login). Existing per-user
  # config/login is left alone.
  if [[ ! -f "$h/.codex/config.toml" ]]; then
    runuser -u "$u" -- install -d -m 0700 "$h/.codex"
    { grep -E '^(model|model_reasoning_effort)[[:space:]]*=' "$REF_HOME/.codex/config.toml" 2>/dev/null || true
      printf '\n[projects."%s/academy"]\ntrust_level = "trusted"\n' "$h"; } >"$h/.codex/config.toml"
    chown "$u:$u" "$h/.codex/config.toml"; chmod 0600 "$h/.codex/config.toml"
  fi
  if [[ ! -f "$h/.codex/auth.json" ]]; then
    runuser -l "$u" -c "source $LAB_ROOT/academy-env.sh; printenv OPENAI_API_KEY | codex login --with-api-key >/dev/null"
  fi
done
if [[ -f /etc/academy/anthropic.env ]]; then
  chown root:academy /etc/academy/anthropic.env; chmod 0640 /etc/academy/anthropic.env
fi

# ---------------------------------------------------------------------------
log "5/7 JupyterHub (PAM, port $HUB_PORT)"
hub_version="$(sed -nE 's/^Version: //p' "$LAB_ROOT"/python/site-packages/jupyterhub-*.dist-info/METADATA | head -n1)"
[[ -n "$hub_version" ]] || die "Cannot determine jupyterhub version in shared env"
if ! dpkg -s "python$PY_VER-venv" >/dev/null 2>&1; then
  DEBIAN_FRONTEND=noninteractive apt-get update
  DEBIAN_FRONTEND=noninteractive apt-get install -y "python$PY_VER-venv" xz-utils
fi
[[ -x "$HUB_ROOT/venv/bin/python" ]] || python3 -m venv "$HUB_ROOT/venv"
"$HUB_ROOT/venv/bin/python" -m pip install -q --upgrade pip
"$HUB_ROOT/venv/bin/python" -m pip install -q "jupyterhub==$hub_version" jupyterhub-idle-culler

node_dir="$HUB_ROOT/node"
if [[ "$("$node_dir/bin/node" --version 2>/dev/null)" != "v$NODE_VERSION" ]]; then
  tmp="$(mktemp --suffix=.tar.xz)"
  curl -fsSL "https://nodejs.org/dist/v$NODE_VERSION/node-v$NODE_VERSION-linux-arm64.tar.xz" -o "$tmp"
  printf '%s  %s\n' "$NODE_SHA256" "$tmp" | sha256sum --check --status || die "Node checksum mismatch"
  rm -rf "$node_dir"; install -d "$node_dir"
  tar -xJf "$tmp" --strip-components=1 -C "$node_dir"; rm -f "$tmp"
fi
[[ -x "$node_dir/bin/configurable-http-proxy" ]] || \
  PATH="$node_dir/bin:$PATH" "$node_dir/bin/npm" --prefix "$node_dir" install -g --silent "configurable-http-proxy@$CHP_VERSION"

install -d -m 0700 /var/lib/jupyterhub
install -d -m 0755 /etc/jupyterhub
allowed="$(printf "'%s', " "${USERS[@]}")"
cat >/etc/jupyterhub/jupyterhub_config.py <<EOF
# Managed by setup_lab_jetson.sh
import sys
c.JupyterHub.bind_url = 'http://:$HUB_PORT'
c.JupyterHub.hub_bind_url = 'http://127.0.0.1:8081'
c.JupyterHub.db_url = 'sqlite:////var/lib/jupyterhub/jupyterhub.sqlite'
c.JupyterHub.cookie_secret_file = '/var/lib/jupyterhub/jupyterhub_cookie_secret'
c.JupyterHub.proxy_cmd = ['$node_dir/bin/configurable-http-proxy']
c.ConfigurableHTTPProxy.pid_file = '/var/lib/jupyterhub/proxy.pid'
c.JupyterHub.authenticator_class = 'jupyterhub.auth.PAMAuthenticator'
c.Authenticator.allowed_users = {${allowed%, }}
c.Authenticator.admin_users = {'$REF_USER'}
c.LocalAuthenticator.create_system_users = False
c.Spawner.cmd = ['$LAB_ROOT/bin/academy-singleuser']
c.Spawner.default_url = '/lab'
c.Spawner.notebook_dir = '~'
c.Spawner.http_timeout = 120
c.Spawner.start_timeout = 180
c.JupyterHub.shutdown_on_logout = False
c.JupyterHub.load_roles = [{
    'name': 'idle-culler',
    'scopes': ['list:users', 'read:users:activity', 'read:servers', 'delete:servers'],
    'services': ['idle-culler'],
}]
c.JupyterHub.services = [{
    'name': 'idle-culler',
    'command': [sys.executable, '-m', 'jupyterhub_idle_culler', '--timeout=$IDLE_TIMEOUT'],
}]
EOF

cat >/etc/systemd/system/jupyterhub.service <<EOF
[Unit]
Description=JupyterHub (PAM academy users)
After=network-online.target

[Service]
User=root
WorkingDirectory=/var/lib/jupyterhub
Environment=PATH=$node_dir/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
ExecStart=$HUB_ROOT/venv/bin/jupyterhub -f /etc/jupyterhub/jupyterhub_config.py
Restart=on-failure
RestartSec=5

[Install]
WantedBy=multi-user.target
EOF
systemctl daemon-reload
systemctl enable jupyterhub.service >/dev/null
systemctl restart jupyterhub.service

# ---------------------------------------------------------------------------
log "6/7 Verifying every participant environment"
fail=0
for u in "${USERS[@]}"; do
  if out="$(runuser -l "$u" -c "$LAB_ROOT/bin/academy-selftest" 2>&1)"; then
    echo "ok   $u"
  else
    echo "FAIL $u"; grep FAIL <<<"$out"; fail=1
  fi
done
for _ in {1..30}; do curl -fsS "http://127.0.0.1:$HUB_PORT/hub/api" >/dev/null 2>&1 && break; sleep 1; done
curl -fsS "http://127.0.0.1:$HUB_PORT/hub/api" >/dev/null && echo "ok   JupyterHub answering on :$HUB_PORT" || { echo "FAIL JupyterHub"; fail=1; }

# ---------------------------------------------------------------------------
if [[ "$SKIP_RESTAGE" != 1 && -n "$COURSE" ]]; then
  log "7/7 Staging course '$COURSE' (restage_course.sh)"
  # restage_course.sh archives each old ~/academy, gives only the last account
  # the solutions and verifies that no other account received one.
  NUM_USERS="$NUM_USERS" USER_PREFIX="$USER_PREFIX" SOLVED_USER="${USER_PREFIX}${NUM_USERS}" \
    bash "$SCRIPT_DIR/restage_course.sh" "$COURSE" || fail=1
else
  log "7/7 Course material not restaged (set COURSE=einsteiger|fortgeschrittene to stage one)"
fi

(( fail == 0 )) || die "Some checks failed, see above"
log "Done. JupyterHub: http://$(hostname -I | awk '{print $1}'):$HUB_PORT/  (users ${USERS[0]}..${USERS[-1]})"
