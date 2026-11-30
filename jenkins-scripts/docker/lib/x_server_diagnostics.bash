# Diagnostics for the X server that GPU builds share with the agent.
#
# GPU builds use the X server started by lightdm on the agent (display :0)
# through /tmp/.X11-unix. gz-gui tests sometimes lose that server in the
# middle of a run, see
# https://github.com/gazebo-tooling/release-tools/issues/1572
#
# x_server_diagnostics_before records the server before the build and
# x_server_diagnostics_after compares it at the end. When the server changed,
# or X_SERVER_FULL_DIAGNOSTICS is true, the lightdm, X and kernel logs are
# printed too.
#
# Console logs are public. Only print filtered, known content: never the
# full process list, the environment or the unfiltered journal, which can
# hold the credentials of the Jenkins agent.

X_SERVER_FULL_DIAGNOSTICS=${X_SERVER_FULL_DIAGNOSTICS:-true}

_x_server_pid()
{
  pgrep -o -x Xorg 2>/dev/null || true
}

# PID plus start time, so a new server that reuses the PID is detected
_x_server_id()
{
  local pid
  pid=$(_x_server_pid)
  if [[ -n ${pid} ]]; then
    echo "${pid} started $(ps -o lstart= -p "${pid}" 2>/dev/null | sed 's/^ *//')"
  fi
}

# Processes connected to the X sockets. ss lists the server end of each
# connection with the inode of the client end as peer; the client end is
# the line whose local port is that inode. Only names and PIDs are printed.
_x_server_clients()
{
  sudo ss -xpn 2>/dev/null | awk '
    NR > 1 && NF >= 9 { proc[$6] = $9 }
    $5 ~ /X11-unix\/X[0-9]+$/ { peer[$8] = 1 }
    END {
      n = 0
      for (p in peer) {
        n++
        print "  " ((p in proc) ? proc[p] : "inode " p ", no process found")
      }
      if (n == 0) print "  none"
    }' || true
}

_x_server_summary()
{
  local pid
  pid=$(_x_server_pid)
  echo "Xorg process:"
  if [[ -n ${pid} ]]; then
    ps -o pid=,lstart=,etime=,args= -p "${pid}" 2>/dev/null | cut -c1-300 || true
  else
    echo "  none"
  fi
  echo "lightdm and greeter processes:"
  ps -eo pid,ppid,user,lstart,args 2>/dev/null | grep -E '[l]ightdm|[g]reeter' | cut -c1-200 || true
  echo "Clients connected to the X server:"
  _x_server_clients
  echo "X sockets:"
  ls -l --time-style=full-iso /tmp/.X11-unix/ 2>/dev/null || true
  echo "lightdm service:"
  systemctl show lightdm -p ActiveState -p NRestarts -p MainPID -p ActiveEnterTimestamp 2>/dev/null || true
}

_x_server_logs()
{
  local f

  # Only the keys about the X server and the greeter: other lightdm keys can
  # hold secrets, like the XDMCP key.
  echo "--- lightdm configuration (X server and greeter keys)"
  sudo grep -r -H -E '^[[:space:]]*(\[|(type|xserver-command|xserver-allow-tcp|xserver-share|greeter-session|user-session|display-setup-script|display-stopped-script|minimum-display-number)[[:space:]]*=)' \
    /etc/lightdm/lightdm.conf /etc/lightdm/lightdm.conf.d /usr/share/lightdm/lightdm.conf.d 2>/dev/null || true

  for f in /var/log/lightdm/lightdm.log.old /var/log/lightdm/lightdm.log; do
    sudo test -f "${f}" || continue
    echo "--- ${f}: X server, seat, greeter and session events"
    sudo ls -l --time-style=full-iso "${f}" || true
    sudo grep -a -E 'Starting Light Display Manager|XServer|Seat seat0|Launching process|Process [0-9]+ (exited|terminated)|Got signal|[Gg]reeter|Session pid=[0-9]+: (Started|Exited|Session stopped)|Stopping|Terminated' "${f}" 2>/dev/null | cut -c1-300 | tail -n 200 || true
  done

  for f in /var/log/lightdm/x-0.log.old /var/log/lightdm/x-0.log /var/log/Xorg.0.log.old /var/log/Xorg.0.log; do
    sudo test -f "${f}" || continue
    echo "--- ${f}: start, errors and exit"
    sudo ls -l --time-style=full-iso "${f}" || true
    sudo grep -a -E 'X.Org X Server [0-9]|Log file:|\(EE\)|Fatal server error|Backtrace|Segmentation|Caught signal|Server terminated|terminating|Xid' "${f}" 2>/dev/null | cut -c1-300 | tail -n 100 || true
  done

  # NVIDIA Xid errors are logged as "NVRM: Xid ...". Case-sensitive on
  # purpose: other drivers log hardware addresses next to "XID".
  echo "--- kernel: crashes, OOM kills and NVIDIA errors since boot"
  sudo journalctl -k -b --no-pager -o short-iso-precise 2>/dev/null | grep -a -E 'segfault|NVRM|traps:|general protection|Out of memory|oom-kill|Killed process' | cut -c1-300 | tail -n 60 || true

  echo "--- core dumps of Xorg"
  coredumpctl list --no-pager 2>/dev/null | grep -i xorg | tail -n 20 || true
}

# The jobs run with bash -x, which would trace every grep and awk program of
# these functions. Silence it inside them and restore it at the end.
x_server_diagnostics_before()
{
  local xtrace=${-//[^x]/}
  { set +x; } 2>/dev/null
  X_SERVER_ID_BEFORE=$(_x_server_id)
  echo '# BEGIN SECTION: X server state before the build'
  _x_server_summary
  echo '# END SECTION'
  if [[ -n ${xtrace} ]]; then set -x; fi
}

x_server_diagnostics_after()
{
  local xtrace=${-//[^x]/}
  { set +x; } 2>/dev/null
  local id_after
  id_after=$(_x_server_id)
  echo '# BEGIN SECTION: X server state after the build'
  _x_server_summary
  if [[ ${id_after} != "${X_SERVER_ID_BEFORE}" ]]; then
    echo "WARNING: the X server changed during the build"
    echo "  before: ${X_SERVER_ID_BEFORE:-no server}"
    echo "  after:  ${id_after:-no server}"
    echo "  See https://github.com/gazebo-tooling/release-tools/issues/1572"
    _x_server_logs
  elif ${X_SERVER_FULL_DIAGNOSTICS}; then
    _x_server_logs
  fi
  echo '# END SECTION'
  if [[ -n ${xtrace} ]]; then set -x; fi
}
