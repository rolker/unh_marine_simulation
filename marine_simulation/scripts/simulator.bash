#!/usr/bin/env bash
# Start the ben standalone sim on rmw_cyclonedds_cpp.
#
#   ros2 run marine_simulation simulator.bash [launch arguments]
#
# Run it from a shell with the Rolling chain sourced. It:
#   1. checks that rmw_cyclonedds_cpp and marine_simulation are installed
#      (exit 2);
#   2. exports RMW_IMPLEMENTATION=rmw_cyclonedds_cpp,
#      CYCLONEDDS_URI=$SIM_CYCLONEDDS_URI (below) and
#      ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET, and unsets ROS_STATIC_PEERS,
#      naming each inherited value it replaces or drops;
#   3. prints the domain and the line other shells source to join;
#   4. runs `ros2 launch marine_simulation simulator_launch.py "$@"` in the
#      background, forwards INT and TERM to it, and HUP as TERM (launch has
#      no SIGHUP handler), and exits with its status. A signal that arrives
#      before the launch starts ends the script (130, 143, 129); one that
#      arrives while the job is being started ends the job before it runs
#      launch, through a marker file: 130 for INT, or 143 when the TERM
#      it is forwarded as ends the job first; 143 for TERM and HUP.
#
# Stopgap: this script is a crutch until the sim runs reliably on every
# middleware, if that is practical; remove it then (and simulator_env.bash
# with it). It works around:
# - Fast DDS (the default): Nav2 bringup stalls with separate processes,
#   0 of 10 bringups (ben_project11#35); a plain `ros2 launch` on 2026-12-07
#   hit it, the BT navigator aborting on activation
#   (rolker/unh_marine_navigation#131), leaving the boat uncommandable.
# - rmw_zenoh 0.14.2 defaults: the chart grids (87 to 251 MB) are lost when
#   the machine is loaded, and the costmaps never become current
#   (ben_project11#36, rolker/s57_tools#70).
# - Cyclone, loopback only, works: 30 of 30 bringups (ben_project11#35),
#   10 of 10 line runs, every grid arriving (ben_project11#36).
# Making it unnecessary is separate work (rolker/unh_marine_simulation#133).
#
# The configuration (SIM_CYCLONEDDS_URI):
# - <NetworkInterface name="lo" multicast="true"/>: the sim is local to
#   this machine. Cyclone uses only the loopback interface, so nothing,
#   the chart grids included, goes out on the LAN, and no other host sees
#   the sim (owner's decision, ben_project11#36). Linux delivers multicast
#   on lo, but lo has no MULTICAST flag, so Cyclone must be told to use it;
#   discovery then works by multicast between this machine's processes.
#   CAMP, rviz and the ros2 CLI must run on this machine too.
# - <ParticipantIndex>none</ParticipantIndex>: the configuration
#   rmw_cyclonedds_cpp generates (ParticipantIndex auto,
#   MaxAutoParticipantIndex 32) caps a host at 32 participants per domain;
#   the sim starts 32 processes, and a joining CAMP or ros2 CLI passes the
#   cap ("Failed to find a free participant index"). none lifts it
#   (rmw_cyclonedds#458).
# Two sims on one ROS_DOMAIN_ID on this machine see each other.
#
# Discovery range: rmw_cyclonedds_cpp turns ROS_AUTOMATIC_DISCOVERY_RANGE and
# ROS_STATIC_PEERS into configuration it applies before CYCLONEDDS_URI. An
# inherited OFF gives every process its own discovery tag, so no node finds
# another; LOCALHOST turns multicast off, and with ParticipantIndex none
# unicast discovery finds nothing; static peers add unicast peers. So the
# script sets SUBNET, which the acceptance ran with (the default when unset),
# and drops static peers. SUBNET does not reach the LAN here: the URI
# limits Cyclone to lo.
#
# Running `ros2 launch marine_simulation simulator_launch.py` directly is the
# opt-out: whatever RMW the shell has (Fast DDS by default, where Nav2
# bringup stalls).
#
# Other shells (a separately started CAMP, ros2 CLI, rviz) join the sim with
#   source "$(ros2 pkg prefix marine_simulation)/lib/marine_simulation/simulator_env.bash"
# and the same ROS_DOMAIN_ID. A shell left on Fast DDS sees nothing.
#
# Known limits:
# - tmux kill-session (or closing the terminal) hangs up the pty: the kernel
#   sends SIGHUP to the whole foreground process group, so launch and its
#   nodes die at once, without launch's orderly shutdown, before the TERM this
#   script forwards arrives.
# - The launch runs as a background job, so its stdin is /dev/null. Nothing
#   in the sim reads stdin.
# - Ctrl-C reaches launch twice: the terminal sends INT to the whole
#   foreground process group, launch included, and this script forwards its
#   own. Launch logs "user interrupted with ctrl-c (SIGINT) again, ignoring..."
#   and shuts down once. Harmless; bash cannot tell a terminal INT from a
#   kill -INT, and moving launch out of the terminal's process group would
#   change how a hangup reaches it.
# - Cyclone logs "system rmem_max (...) is lower than the recommended
#   minimum" once per process when net.core.rmem_max is under 8 MiB. The
#   grids arrived with 4 MiB; raising it is the host owner's choice.

set -u

ME=simulator
RMW=rmw_cyclonedds_cpp
# Keep in step with simulator_env.bash.
SIM_CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo" multicast="true"/></Interfaces></General><Discovery><ParticipantIndex>none</ParticipantIndex></Discovery></Domain></CycloneDDS>'

say() { echo "$ME: $*"; }
err() { echo "$ME: $*" >&2; }

# Signals: before the launch starts, end the script. Once the job is
# being started, record the signal in a marker file, then forward it (or,
# before the job's pid is known, hold it and forward it then). Until its exec,
# the job is a bash that can lose a signal:
# - before it has reset the traps it inherited from this script, bash takes
#   a TERM with this script's handler and drops it at the reset, and INT is
#   still ignored there (bash starts `&` jobs with INT and QUIT ignored);
# - after `trap - INT`, bash catches INT itself and can drop it at the exec.
# So the job checks the marker after the reset and exits (130 for INT, 143
# for TERM) instead of running launch, and forward() sends INT as TERM while
# the job is still this script's bash (TERM has its default disposition
# there after the reset). A signal that reaches the job after the check is
# forwarded after the marker was written too late for it: TERM finds the
# default disposition or launch; INT, sent as TERM to the bash or as INT once
# the job is launch, the same. The marker lives in a private directory that
# end() removes on every exit; there is no EXIT trap, because with one bash
# also catches TERM in the job (to run that trap) and drops it at the exec.
# The traps are installed before the first command, so a signal during the
# checks below ends the script with these statuses too, and no signal finds
# the default disposition.
launch_pid=""
launching=""
pending=""
signal_dir=""
end() {   # $1: the exit status
  [ -n "$signal_dir" ] && rm -rf "$signal_dir"
  exit "$1"
}
job_is_this_script() {   # true while the job has not yet exec'ed launch
  local mine job
  mapfile -d '' -t mine 2>/dev/null < "/proc/$$/cmdline" || return 1
  mapfile -d '' -t job 2>/dev/null < "/proc/$launch_pid/cmdline" || return 1
  [ "${#job[@]}" -gt 0 ] && [ "${mine[*]}" = "${job[*]}" ]
}
forward() {   # $1: INT or TERM
  local sig=$1
  if [ "$sig" = INT ] && job_is_this_script; then
    sig=TERM
  fi
  kill "-$sig" "$launch_pid" 2>/dev/null
}
on_signal() {   # $1: the signal to forward (INT or TERM); $2: the exit status before the launch
  if [ -z "$launching" ]; then
    end "$2"
  fi
  echo "$1" > "$signal_dir/signal"
  if [ -n "$launch_pid" ]; then
    forward "$1"
  else
    pending=$1
  fi
}
trap 'on_signal INT 130' INT
trap 'on_signal TERM 143' TERM
trap 'on_signal TERM 129' HUP
signal_dir=$(mktemp -d "${TMPDIR:-/tmp}/simulator.XXXXXX") || {
  err "cannot create a temporary directory"
  exit 2
}

# 1. Required packages
for package in "$RMW" marine_simulation; do
  if ! ros2 pkg prefix "$package" >/dev/null 2>&1; then
    err "package $package not found: source the Rolling chain (and install ros-\$ROS_DISTRO-rmw-cyclonedds-cpp)"
    end 2
  fi
done

# 2. RMW and Cyclone configuration
previous_rmw=${RMW_IMPLEMENTATION:-}
export RMW_IMPLEMENTATION=$RMW
if [ -n "$previous_rmw" ] && [ "$previous_rmw" != "$RMW" ]; then
  say "RMW_IMPLEMENTATION=$RMW (was $previous_rmw)"
else
  say "RMW_IMPLEMENTATION=$RMW"
fi
if [ -n "${CYCLONEDDS_URI+x}" ] && [ "$CYCLONEDDS_URI" != "$SIM_CYCLONEDDS_URI" ]; then
  err "replacing inherited CYCLONEDDS_URI=$CYCLONEDDS_URI"
fi
export CYCLONEDDS_URI="$SIM_CYCLONEDDS_URI"
# Discovery range and static peers (see the header). Keep in step with
# simulator_env.bash.
if [ -n "${ROS_AUTOMATIC_DISCOVERY_RANGE:-}" ] && [ "$ROS_AUTOMATIC_DISCOVERY_RANGE" != SUBNET ]; then
  err "replacing inherited ROS_AUTOMATIC_DISCOVERY_RANGE=$ROS_AUTOMATIC_DISCOVERY_RANGE"
fi
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
if [ -n "${ROS_STATIC_PEERS:-}" ]; then
  err "unsetting inherited ROS_STATIC_PEERS=$ROS_STATIC_PEERS"
fi
unset ROS_STATIC_PEERS

# 3. Domain, and how other shells join
say "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0 (unset)}"
say "other shells join with: source \"$(ros2 pkg prefix marine_simulation)/lib/marine_simulation/simulator_env.bash\""

# 4. The sim, in the background, with signals forwarded (see on_signal).
# A non-interactive bash starts `&` jobs with INT and QUIT ignored, and an
# ignored signal stays ignored across exec: `trap -` restores them, so the
# launch's nodes inherit them and rclpy nodes get their KeyboardInterrupt on
# shutdown. TERM and HUP are reset with them, so the job holds none of this
# script's traps when it reads the marker. A signal recorded there before
# the read ends the job; the last line forwards a signal held while the job
# was being started (see on_signal).
launching=1
(
  trap - INT QUIT TERM HUP
  signal_seen=""
  read -r signal_seen 2>/dev/null < "$signal_dir/signal"
  case "$signal_seen" in
    INT) exit 130 ;;
    TERM) exit 143 ;;
  esac
  exec ros2 launch marine_simulation simulator_launch.py "$@"
) &
launch_pid=$!
[ -n "$pending" ] && forward "$pending"

status=0
while :; do
  wait "$launch_pid"
  status=$?
  # A trapped signal makes wait return early (status above 128).
  if [ "$status" -gt 128 ] && kill -0 "$launch_pid" 2>/dev/null; then
    continue
  fi
  if [ "$status" -gt 128 ]; then
    # It exited around the signal: collect its own status if not yet collected.
    wait "$launch_pid" 2>/dev/null
    second=$?
    [ "$second" -ne 127 ] && status=$second
  fi
  break
done
end "$status"
